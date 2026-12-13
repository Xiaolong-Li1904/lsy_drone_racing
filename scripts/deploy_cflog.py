"""scripts/deploy.py plus onboard Crazyflie logging (battery voltage, thrust, motor PWM) for the whole flight.

fly.sh runs this instead of scripts/deploy.py (FLY_CFLOG=0 -> plain deploy.py). No official file is changed:
the Crazyflie wrapper (lsy_drone_racing/utils/crazyflie.py) is patched at runtime, after connect() a log
stream is started on the wrapper's own event loop. Logging can never stop or change a flight: every error
only prints a warning and the flight goes on without it.

Output flight_logs/<FLY_STAMP>_cf.npz (FLY_STAMP is set by fly.sh, otherwise the current time):
    b<i>_wall    host time.time() when the sample arrived (same clock as 'wall' in the controller npz)
    b<i>_fw_ms   firmware timestamp [ms]
    <variable>   one array per log variable, aligned with b<i>_* of its block (see 'blocks')
    blocks       JSON: list of variable lists, one per block;  period_ms, missing (variables not in the TOC)
Variables: pm.vbat [V], pm.batteryLevel [%], pm.state, stabilizer.thrust (commanded, 0-65535),
           motor.m1..m4 (motor PWM after firmware battery compensation, 0-65535 = saturated).

Before take-off the resting voltage is printed (warning below FLY_VBAT_WARN, default 3.8 V; it never blocks),
after the flight a one-line summary (rest / min / end voltage, motor saturation share).
Env: FLY_CFLOG_MS (log period, default 20 ms = 50 Hz), FLY_VBAT_WARN.
"""

from __future__ import annotations

import asyncio
import atexit
import json
import logging
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

BLOCKS = (("pm.vbat", "pm.batteryLevel", "pm.state", "stabilizer.thrust"),
          ("motor.m1", "motor.m2", "motor.m3", "motor.m4"))
PERIOD_MS = int(os.environ.get("FLY_CFLOG_MS", "20"))
VBAT_WARN = float(os.environ.get("FLY_VBAT_WARN", "3.8"))
PWM_SAT = 65000


def _say(msg):
    print(f"[cflog] {msg}", flush=True)


class CfLog:
    """Streams the BLOCKS variables of one connected Crazyflie wrapper into memory."""

    def __init__(self, drone):
        self.drone = drone
        self.blocks = []  # variable names per started block
        self.missing = []
        self.rows = []  # (block, wall, fw_ms, values)
        self.future = None
        self.saved = False
        stamp = os.environ.get("FLY_STAMP") or time.strftime("%Y%m%d_%H%M%S")
        self.path = ROOT / "flight_logs" / f"{stamp}_cf.npz"

    async def _run(self):
        log = self.drone.cf.log()
        names = set(log.names())
        streams = []
        for wanted in BLOCKS:
            have = [v for v in wanted if v in names]
            self.missing += [v for v in wanted if v not in names]
            if not have:
                continue
            block = await log.create_block()
            for v in have:
                await block.add_variable(v)
            streams.append(await block.start(PERIOD_MS))
            self.blocks.append(have)
        if self.missing:
            _say(f"not in firmware log TOC (skipped): {', '.join(self.missing)}")
        await asyncio.gather(*(self._read(i, s) for i, s in enumerate(streams)))

    async def _read(self, i, stream):
        while True:
            d = await stream.next()
            self.rows.append((i, time.time(), int(d.timestamp), dict(d.data)))

    def start(self):
        self.future = asyncio.run_coroutine_threadsafe(self._run(), self.drone._loop)
        t_end = time.time() + 2.0  # resting voltage before take-off
        while time.time() < t_end and len(self._series("pm.vbat")[1]) < 10:
            if self.future.done():
                self.future.result()  # raises the logging error
            time.sleep(0.05)
        v = self._series("pm.vbat")[1]
        if len(v):
            vr = float(np.median(v))
            self.v_rest = vr
            _say(f"battery at rest: {vr:.2f} V" + ("" if vr >= VBAT_WARN else
                 f"   *** LOW (< {VBAT_WARN:.2f} V) -> swap the battery before flying ***"))
        else:
            _say("no battery voltage received yet (logging continues in the background)")

    def _series(self, var):
        bi = next((i for i, b in enumerate(self.blocks) if var in b), None)
        rows = [r for r in list(self.rows) if r[0] == bi]
        return (np.array([r[1] for r in rows]), np.array([r[3][var] for r in rows], float))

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
        if not rows:
            _say("no onboard log data")
            return
        out = dict(blocks=json.dumps(self.blocks), missing=json.dumps(self.missing),
                   period_ms=PERIOD_MS)
        for i, names in enumerate(self.blocks):
            rb = [r for r in rows if r[0] == i]
            out[f"b{i}_wall"] = np.array([r[1] for r in rb])
            out[f"b{i}_fw_ms"] = np.array([r[2] for r in rb], np.int64)
            for v in names:
                out[v] = np.array([r[3].get(v, np.nan) for r in rb], float)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(self.path, **out)
        msg = f"saved {self.path.name}: {len(rows)} samples"
        if "pm.vbat" in out:
            v = out["pm.vbat"]
            msg += f"; vbat start {v[:10].mean():.2f} V, min {v.min():.2f} V, end {v[-10:].mean():.2f} V"
        motors = [out[m] for m in ("motor.m1", "motor.m2", "motor.m3", "motor.m4") if m in out]
        if motors:
            sat = (np.max(motors, axis=0) >= PWM_SAT).mean()
            msg += f"; a motor saturated in {100 * sat:.1f} % of samples"
        _say(msg)


def patch(cls):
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


if __name__ == "__main__":
    import fire

    from lsy_drone_racing.utils import crazyflie

    patch(crazyflie.Crazyflie)
    import deploy  # scripts/deploy.py, unchanged

    logging.basicConfig(level=logging.WARNING)
    logging.getLogger("jax").setLevel(logging.ERROR)
    deploy.logger.setLevel(logging.INFO)
    logging.getLogger("lsy_drone_racing").setLevel(logging.INFO)
    fire.Fire(deploy.main)
