"""scripts/deploy.py plus a complete record of every real flight (onboard log, firmware, track, code version).

fly.sh runs this instead of scripts/deploy.py (FLY_CFLOG=0 -> plain deploy.py). No official file is changed:
the Crazyflie wrapper and the real race env are patched at runtime. Recording can never stop or change a
flight: every error only prints a warning and the flight goes on without that part.

Files per flight (<stamp> = FLY_STAMP from fly.sh, otherwise the current time; <drone> = cf1, cf2, ...):

flight_logs/<stamp>_<drone>_cf.npz   onboard log, streamed from connect until close (whole flight + landing)
    b<i>_wall, b<i>_fw_ms    host time.time() at arrival (same clock as 'wall' in the controller npz) and
                             firmware time [ms] of log block i;  <variable> one array per variable (see 'blocks')
    blocks (JSON: [{"vars": [...], "period_ms": p}]), missing (variables not in this firmware),
    firmware (version, device, protocol, uri, drone), params (JSON: every firmware parameter and its value
    at connect), log_toc (JSON: every log variable of the firmware and its type)
    Fast (FLY_CFLOG_MS, default 20 ms = 50 Hz): battery (pm.*), supervisor, thrust command, motor PWM
    (after / before battery compensation), IMU (acc, gyro), attitude estimate + setpoint (stabilizer, ctrltarget),
    Mellinger controller internals (ctrlMel), onboard state estimate.
    Slow (FLY_CFLOG_SLOW_MS, default 100 ms): system flags, radio link, accelerations of the estimate.
    FLY_CFLOG=min -> only battery + motors (less radio traffic).
flight_logs/<stamp>_meta.json        code version (git commit, dirty files, policy/config sha256), all
    ADR_*/FLY_* variables, command line, config file text, host, battery (FLY_BAT), drone, and at reset the track:
    measured (mocap) gate/obstacle poses, the nominal poses given to the controller, start pose, seed.
flight_logs/<stamp>_git.diff         uncommitted code changes (only if there are any)

Before take-off the resting voltage is printed (warning below FLY_VBAT_WARN, default 3.8 V; never blocks),
after the flight a summary (voltage rest / min / end, motor saturation, samples received per block).
"""

from __future__ import annotations

import asyncio
import atexit
import hashlib
import json
import logging
import os
import platform
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
LOG_DIR = ROOT / "flight_logs"
STAMP = os.environ.get("FLY_STAMP") or time.strftime("%Y%m%d_%H%M%S")
MODE = os.environ.get("FLY_CFLOG", "1")
FAST_MS = int(os.environ.get("FLY_CFLOG_MS", "20"))
SLOW_MS = int(os.environ.get("FLY_CFLOG_SLOW_MS", "100"))
VBAT_WARN = float(os.environ.get("FLY_VBAT_WARN", "3.8"))
PWM_SAT = 65000
BLOCK_BYTES = 26  # payload limit of one log block (CRTP packet)

_m = ("m1", "m2", "m3", "m4")
GROUPS_MIN = [  # (period, variables); variables missing in the firmware are skipped
    ("fast", ["pm.vbat", "pm.vbatMV", "pm.batteryLevel", "pm.state", "supervisor.info", "stabilizer.thrust"]),
    ("fast", [f"motor.{m}" for m in _m] + [f"motor.{m}req" for m in _m]),
]
GROUPS_ALL = GROUPS_MIN + [
    ("fast", [f"pwm.{m}_pwm" for m in _m]),
    ("fast", ["acc.x", "acc.y", "acc.z", "gyro.x", "gyro.y", "gyro.z"]),
    ("fast", ["stabilizer.roll", "stabilizer.pitch", "stabilizer.yaw",
              "ctrltarget.roll", "ctrltarget.pitch", "ctrltarget.yaw"]),
    ("fast", ["ctrlMel.cmd_thrust", "ctrlMel.cmd_roll", "ctrlMel.cmd_pitch", "ctrlMel.cmd_yaw",
              "ctrlMel.r_roll", "ctrlMel.r_pitch", "ctrlMel.r_yaw", "ctrlMel.accelz"]),
    ("fast", ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
              "stateEstimate.vx", "stateEstimate.vy", "stateEstimate.vz"]),
    ("slow", ["stateEstimate.ax", "stateEstimate.ay", "stateEstimate.az", "sys.canfly", "sys.isFlying",
              "sys.isTumbled", "radio.rssi", "radio.isConnected", "pm.chargeCurrent", "pm.extVbat"]),
]


def _say(msg):
    print(f"[cflog] {msg}", flush=True)


def _size(t):
    t = str(t).lower()
    return 1 if "8" in t else 2 if "16" in t else 4


def _jsonable(x):
    if isinstance(x, np.ndarray):
        return x.round(6).tolist()
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    return x


# ---- meta: code version, settings, track --------------------------------------------------------------
META = {"stamp": STAMP}
META_PATH = LOG_DIR / f"{STAMP}_meta.json"


def _write_meta():
    try:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        META_PATH.write_text(json.dumps(META, indent=1, default=_jsonable), encoding="utf-8")
    except Exception as exc:
        _say(f"WARNING: writing {META_PATH.name} failed: {exc!r}")


def _sha(path):
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except Exception:
        return None


def _git(*args):
    try:
        return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, timeout=10).stdout
    except Exception as exc:
        return f"<{exc!r}>"


def collect_meta(argv):
    META.update(argv=argv, host=socket.gethostname(), python=platform.python_version(),
                start_unix_time=time.time(), battery=os.environ.get("FLY_BAT", "unknown"),
                env={k: v for k, v in os.environ.items() if k.startswith(("ADR_", "FLY_", "PIXI_ENV"))})
    META["git"] = dict(commit=_git("rev-parse", "HEAD").strip(), branch=_git("rev-parse", "--abbrev-ref",
                       "HEAD").strip(), status=_git("status", "--porcelain", "--untracked-files=no").splitlines())
    diff = _git("diff", "HEAD")
    if diff.strip():
        try:
            (LOG_DIR / f"{STAMP}_git.diff").write_text(diff, encoding="utf-8")
        except Exception as exc:
            _say(f"WARNING: writing the git diff failed: {exc!r}")
    config = "level2.toml"
    for i, a in enumerate(argv):
        if a.startswith("--config="):
            config = a.split("=", 1)[1]
        elif a == "--config" and i + 1 < len(argv):
            config = argv[i + 1]
    cfg_path = ROOT / "config" / config
    META["config_file"] = str(cfg_path)
    try:
        META["config_text"] = cfg_path.read_text(encoding="utf-8")
    except Exception:
        META["config_text"] = None
    files = {"config": cfg_path}
    policy = os.environ.get("ADR_RL_POLICY")
    if policy:
        p = Path(policy)
        files["policy"] = p if p.is_absolute() else ROOT / p
    META["sha256"] = {k: _sha(v) for k, v in files.items()}
    _write_meta()


def patch_env(cls):
    reset = cls._reset

    def reset_logged(self, *args, **kwargs):
        out = reset(self, *args, **kwargs)
        try:
            g, o, d = self.gates, self.obstacles, self.drones
            META["drone"] = self.drone_name
            META["drones"] = list(self.drone_names)
            META["track"] = dict(
                seed=kwargs.get("seed"), randomize=bool(self.randomize_track),
                sensor_range=float(self.sensor_range), reset_unix_time=time.time(),
                gates_pos=np.asarray(g.pos), gates_quat=np.asarray(g.quat),
                nominal_gates_pos=np.asarray(g.nominal_pos), nominal_gates_quat=np.asarray(g.nominal_quat),
                obstacles_pos=np.asarray(o.pos), nominal_obstacles_pos=np.asarray(o.nominal_pos),
                drones_pos=np.asarray(d.pos))
            _write_meta()
        except Exception as exc:
            _say(f"WARNING: recording the track failed: {exc!r}")
        return out

    cls._reset = reset_logged


# ---- onboard log ----------------------------------------------------------------------------------------
class CfLog:
    """Streams firmware log variables of one connected Crazyflie wrapper into memory."""

    def __init__(self, drone):
        self.drone = drone
        name = getattr(drone, "drone_name", None) or "cf"
        self.path = LOG_DIR / f"{STAMP}_{name}_cf.npz"
        self.blocks = []  # [{"vars": [...], "period_ms": p}]
        self.missing = []
        self.rows = []  # (block, wall, fw_ms, values)
        self.info = dict(uri=getattr(drone, "uri", None), drone=name)
        self.params = {}
        self.toc = {}
        self.future = None
        self.saved = False

    async def _snapshot(self, cf):
        for key, fn in (("firmware", "get_firmware_version"), ("device", "get_device_type_name"),
                        ("protocol", "get_protocol_version")):
            try:
                self.info[key] = await asyncio.wait_for(getattr(cf.platform(), fn)(), 2.0)
            except Exception as exc:
                self.info[key] = f"<{exc!r}>"
        param = cf.param()
        t_end = time.time() + 5.0
        for n in param.names():
            if time.time() > t_end:
                self.params["<truncated>"] = True
                break
            try:
                self.params[n] = await asyncio.wait_for(param.get(n), 0.5)
            except Exception as exc:
                self.params[n] = f"<{exc!r}>"
        log = cf.log()
        for n in log.names():
            try:
                self.toc[n] = log.get_type(n)
            except Exception:
                self.toc[n] = "?"

    async def _run(self):
        cf = self.drone.cf
        await self._snapshot(cf)
        log = cf.log()
        groups = GROUPS_MIN if MODE == "min" else GROUPS_ALL
        streams = []
        for speed in ("fast", "slow"):  # all variables of one rate packed together (fewest blocks)
            wanted = [v for sp, vs in groups if sp == speed for v in vs]
            period = FAST_MS if speed == "fast" else SLOW_MS
            have = [v for v in wanted if v in self.toc]
            self.missing += [v for v in wanted if v not in self.toc]
            have.sort(key=lambda v: -_size(self.toc[v]))  # first fit decreasing
            chunks, used = [], []
            for v in have:
                s = _size(self.toc[v])
                i = next((i for i, u in enumerate(used) if u + s <= BLOCK_BYTES), None)
                if i is None:
                    chunks.append([v])
                    used.append(s)
                else:
                    chunks[i].append(v)
                    used[i] += s
            for chunk in chunks:
                try:
                    block = await log.create_block()
                    added = []
                    for v in chunk:
                        try:
                            await block.add_variable(v)
                            added.append(v)
                        except Exception as exc:
                            self.missing.append(v)
                            _say(f"could not log {v}: {exc!r}")
                    if not added:
                        continue
                    streams.append(await block.start(period))
                    self.blocks.append(dict(vars=added, period_ms=period))
                except Exception as exc:
                    self.missing += chunk
                    _say(f"WARNING: log block {chunk} failed: {exc!r}")
        if self.missing:
            _say(f"not logged (not in this firmware): {', '.join(self.missing)}")
        await asyncio.gather(*(self._read(i, s) for i, s in enumerate(streams)))

    async def _read(self, i, stream):
        while True:
            d = await stream.next()
            self.rows.append((i, time.time(), int(d.timestamp), dict(d.data)))

    def start(self):
        self.future = asyncio.run_coroutine_threadsafe(self._run(), self.drone._loop)
        t_end = time.time() + 8.0  # snapshot + block setup + resting voltage, before take-off
        while time.time() < t_end and len(self._series("pm.vbat")) < 10:
            if self.future.done():
                self.future.result()  # raises the logging error
            time.sleep(0.05)
        v = self._series("pm.vbat")
        _say(f"{self.info.get('drone')} {self.info.get('uri')} firmware {self.info.get('firmware')}, "
             f"{len(self.params)} params, {len(self.blocks)} log blocks")
        if len(v):
            vr = float(np.median(v))
            _say(f"battery at rest: {vr:.2f} V" + ("" if vr >= VBAT_WARN else
                 f"   *** LOW (< {VBAT_WARN:.2f} V) -> swap the battery before flying ***"))
        else:
            _say("no battery voltage received yet (logging continues in the background)")

    def _series(self, var):
        bi = next((i for i, b in enumerate(self.blocks) if var in b["vars"]), None)
        return np.array([r[3][var] for r in list(self.rows) if r[0] == bi], float)

    def finish(self):
        if self.saved:
            return
        self.saved = True
        if self.future is not None and not self.future.done():
            try:
                self.drone._loop.call_soon_threadsafe(self.future.cancel)
            except RuntimeError:
                pass
        rows = list(self.rows)
        out = dict(blocks=json.dumps(self.blocks), missing=json.dumps(self.missing),
                   firmware=json.dumps(self.info, default=str), params=json.dumps(self.params, default=str),
                   log_toc=json.dumps(self.toc))
        for i, b in enumerate(self.blocks):
            rb = [r for r in rows if r[0] == i]
            out[f"b{i}_wall"] = np.array([r[1] for r in rb])
            out[f"b{i}_fw_ms"] = np.array([r[2] for r in rb], np.int64)
            for v in b["vars"]:
                out[v] = np.array([r[3].get(v, np.nan) for r in rb], float)
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(self.path, **out)
        msg = f"saved {self.path.name}: {len(rows)} samples"
        if "pm.vbat" in out and len(out["pm.vbat"]):
            v = out["pm.vbat"]
            msg += f"; vbat start {v[:10].mean():.2f} V, min {v.min():.2f} V, end {v[-10:].mean():.2f} V"
        motors = [out[f"motor.{m}"] for m in _m if f"motor.{m}" in out]
        if motors and len(motors[0]):
            msg += f"; a motor saturated in {100 * (np.max(motors, axis=0) >= PWM_SAT).mean():.1f} % of samples"
        _say(msg)
        rates = []
        for i, b in enumerate(self.blocks):
            fw = out[f"b{i}_fw_ms"]
            if len(fw) > 1:
                expected = (fw[-1] - fw[0]) / b["period_ms"] + 1
                rates.append(f"b{i} {len(fw)}/{expected:.0f}")
        if rates:
            _say("samples received/expected per block: " + ", ".join(rates))
        META.setdefault("onboard_logs", []).append(self.path.name)
        META["firmware"] = self.info
        _write_meta()


def patch_drone(cls):
    connect, close = cls.connect, cls.close

    def connect_logged(self, *args, **kwargs):
        connect(self, *args, **kwargs)
        if getattr(self, "_cflog", None) is not None:
            return
        try:
            self._cflog = CfLog(self)
            atexit.register(self._cflog.finish)
            self._cflog.start()
        except Exception as exc:  # never stop a flight because of logging
            _say(f"WARNING: onboard logging failed, flying without it: {exc!r}")

    def close_logged(self, *args, **kwargs):
        try:
            if getattr(self, "_cflog", None) is not None:
                self._cflog.finish()
        except Exception as exc:
            _say(f"WARNING: saving the onboard log failed: {exc!r}")
        return close(self, *args, **kwargs)

    cls.connect, cls.close = connect_logged, close_logged


def _end_meta():
    META["end_unix_time"] = time.time()
    _write_meta()


if __name__ == "__main__":
    import fire

    try:
        collect_meta(sys.argv[1:])
        atexit.register(_end_meta)
    except Exception as exc:
        _say(f"WARNING: recording the code version failed: {exc!r}")
    from lsy_drone_racing.utils import crazyflie

    patch_drone(crazyflie.Crazyflie)
    try:
        from lsy_drone_racing.envs import real_race_env

        patch_env(real_race_env.RealRaceCoreEnv)
    except Exception as exc:
        _say(f"WARNING: track recording disabled: {exc!r}")
    import deploy  # scripts/deploy.py, unchanged

    logging.basicConfig(level=logging.WARNING)
    logging.getLogger("jax").setLevel(logging.ERROR)
    deploy.logger.setLevel(logging.INFO)
    logging.getLogger("lsy_drone_racing").setLevel(logging.INFO)
    fire.Fire(deploy.main)
