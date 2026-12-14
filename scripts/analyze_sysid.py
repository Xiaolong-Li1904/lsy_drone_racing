"""Analyse a system-identification flight of sysid_controller.py (real or simulated).

    python scripts/analyze_sysid.py flight_logs/<stamp>_sysid.npz
    python scripts/analyze_sysid.py flight_logs/<stamp>_sysid.npz --sim flight_logs/sim_sysid_t1.00_d0_sysid.npz

The onboard log of the same flight (flight_logs/<stamp>_<drone>_cf.npz, written by deploy_cflog.py) is found
automatically and adds battery voltage, motor PWM and RPM, aligned on the host wall clock.

Everything is relative to the official model (crazyflow first_principles, model mass): the effective thrust
F = m_model * (a + g) . z_body from mocap is what the simulator would need to reproduce the flight, so
"gain" = F / commanded thrust is directly the sim-to-real thrust factor (1.0 = sim is right).

Output per phase: commanded thrust, effective thrust, gain, voltage (mean / min), largest motor PWM share,
mean RPM; per module the response numbers (motor rise / fall time, drop + brake distance, attitude response,
delay). With --sim the same numbers of the simulated flight are shown next to them. --json writes them.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

G = 9.81


def load(path):
    z = np.load(path)
    d = {k: z[k] for k in z.files if k != "meta"}
    d["meta"] = json.loads(str(z["meta"]))
    d["names"] = [d["meta"]["phases"][i] for i in d["phase"]]
    freq = d["meta"]["freq"]
    v = d["vel"].astype(float)
    acc = np.gradient(v, 1.0 / freq, axis=0)
    k = np.ones(3) / 3  # light smoothing (mocap velocity at 50 Hz)
    acc = np.stack([np.convolve(acc[:, i], k, mode="same") for i in range(3)], axis=1)
    zb = R.from_quat(d["quat"]).as_matrix()[:, :, 2]
    d["F"] = d["meta"]["mass"] * np.einsum("ij,ij->i", acc + [0, 0, G], zb)
    d["eul"] = R.from_quat(d["quat"]).as_euler("xyz")
    d["onboard"] = onboard(path, d)
    return d


def onboard(path, d):
    """Battery / motor data of the same flight interpolated to the controller steps (None if not found)."""
    p = Path(path)
    stamp = p.name.removesuffix("_sysid.npz")
    cands = sorted(p.parent.glob(f"{stamp}_*_cf.npz"))
    if not cands:
        return None
    z = np.load(cands[0])
    blocks = json.loads(str(z["blocks"]))
    out = {}
    for i, b in enumerate(blocks):
        wall = z[f"b{i}_wall"]
        if len(wall) < 2:
            continue
        for var in b["vars"]:
            out[var] = np.interp(d["wall"], wall, z[var], left=np.nan, right=np.nan)
    out["_file"] = cands[0].name
    return out


def delay_steps(d):
    """Lag (steps) between commanded and measured roll in the I pulses (cross-correlation, sub-step)."""
    m = np.array([n.startswith("I pulse") for n in d["names"]])
    if m.sum() < 5:
        return None
    idx = np.flatnonzero(m)
    lo, hi = max(idx[0] - 10, 0), min(idx[-1] + 25, len(m))
    yaw = d["meta"]["yaw0"]
    cmd = d["action"][lo:hi, 0] - np.mean(d["action"][lo:hi, 0])
    meas = d["eul"][lo:hi, 0] - np.mean(d["eul"][lo:hi, 0])
    lags = np.arange(0, 12)
    c = np.array([np.dot(cmd[: len(cmd) - L], meas[L:]) for L in lags])
    j = int(np.argmax(c))
    if 0 < j < len(c) - 1:  # parabolic refinement
        den = c[j - 1] - 2 * c[j] + c[j + 1]
        return float(j + (0.5 * (c[j - 1] - c[j + 1]) / den if den else 0.0))
    return float(j)


def segments(d):
    """Contiguous runs of the same phase name: (name, start, end)."""
    out, s = [], 0
    for i in range(1, len(d["names"]) + 1):
        if i == len(d["names"]) or d["names"][i] != d["names"][s]:
            out.append((d["names"][s], s, i))
            s = i
    return out


def phase_table(d, lag):
    ob = d["onboard"] or {}
    rows = []
    for name, s, e in segments(d):
        if not any(name.startswith(p) for p in ("A hover", "A2 hover", "B thrust", "C full", "D bang", "E cut",
                                                 "F drop", "F brake", "G tilt")):
            continue
        k = int(round(lag or 1)) + 3  # skip delay + motor rise before averaging
        a, b = min(s + k, e - 1), e
        cmd = d["action"][max(a - int(round(lag or 1)), 0): b - int(round(lag or 1)), 3]
        F = d["F"][a:b]
        row = dict(phase=name, steps=e - s, T_cmd=float(np.mean(cmd)), F=float(np.mean(F)),
                   gain=float(np.mean(F) / max(np.mean(cmd), 1e-6)))
        for key, var, fn in (("vbat", "pm.vbat", np.nanmean), ("vbat_min", "pm.vbat", np.nanmin)):
            if var in ob:
                row[key] = float(fn(ob[var][s:e + 10]))
        motors = [ob[f"motor.m{i}"][s:e] for i in range(1, 5) if f"motor.m{i}" in ob]
        if motors:
            row["pwm_max"] = float(np.nanmax(motors) / 65535)
        rpm = [ob[f"motor.m{i}_rpm"][a:b] for i in range(1, 5) if f"motor.m{i}_rpm" in ob]
        if rpm:
            row["rpm"] = float(np.nanmean(rpm))
        rows.append(row)
    return rows


def time_const(t, y, t0):
    """Time from t0 until y covers 63 % of its change (first-order rise / fall time)."""
    m = t >= t0
    if m.sum() < 4:
        return None
    y0, y1 = y[m][0], np.median(y[m][-3:])
    if abs(y1 - y0) < 1e-6:
        return None
    frac = (y[m] - y0) / (y1 - y0)
    hit = np.flatnonzero(frac >= 0.632)
    return float(t[m][hit[0]] - t0) if len(hit) else None


def responses(d, lag):
    t, out = d["t"], {}
    segs = segments(d)
    for name, s, e in segs:
        if name.startswith("C full"):  # thrust rise after the step (incl. delay)
            tc = time_const(t[s:e + 3], d["F"][s:e + 3], t[s])
            out[f"{name} rise63 s"] = tc
            ob = d["onboard"] or {}
            if "pm.vbat" in ob:
                pre = np.nanmean(ob["pm.vbat"][max(s - 25, 0):s])
                out[f"{name} vbat sag V"] = float(pre - np.nanmin(ob["pm.vbat"][s:e + 10]))
        if name.startswith("E cut"):
            out[f"{name} fall63 s"] = time_const(t[s:e + 3], d["F"][s:e + 3], t[s])
    for i, (name, s, e) in enumerate(segs):
        if name.startswith("F drop") and i + 1 < len(segs) and segs[i + 1][0].startswith("F brake"):
            _, bs, be = segs[i + 1]
            z = d["pos"][:, 2]
            rec = segs[i + 2][2] if i + 2 < len(segs) else be
            zmin_i = s + int(np.argmin(z[s:rec]))
            out[f"{name} drop m"] = float(z[s] - z[bs])
            out[f"{name} total drop m"] = float(z[s] - z[zmin_i])
            out[f"{name} brake m"] = float(z[bs] - z[zmin_i])
            out[f"{name} v at brake m/s"] = float(d["vel"][bs, 2])
    for name, s, e in segs:  # attitude steps: time to 63 % of the commanded tilt
        if name.startswith("H ") and ("+" in name) and ("roll" in name or "pitch" in name):
            tilt_cmd = np.arccos(np.clip(np.cos(d["action"][s:e, 0]) * np.cos(d["action"][s:e, 1]), -1, 1))
            zb = R.from_quat(d["quat"][s:e + 5]).as_matrix()[:, 2, 2]
            tilt = np.arccos(np.clip(zb, -1, 1))
            tgt = float(np.median(tilt_cmd))
            hit = np.flatnonzero(tilt >= 0.632 * tgt)
            out[f"{name} t63 s"] = float(hit[0] / d["meta"]["freq"]) if len(hit) else None
            out[f"{name} max tilt deg"] = float(np.degrees(tilt.max()))
    out["delay steps (roll pulses)"] = lag
    return out


def fmt(x, n=3):
    return "-" if x is None or (isinstance(x, float) and np.isnan(x)) else f"{x:.{n}f}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", type=Path)
    ap.add_argument("--sim", type=Path, help="simulated sysid flight for comparison")
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()
    runs = {"real": load(args.log)}
    if args.sim:
        runs["sim"] = load(args.sim)
    res = {}
    for key, d in runs.items():
        lag = delay_steps(d)
        res[key] = dict(phases=phase_table(d, lag), responses=responses(d, lag), meta={
            k: d["meta"].get(k) for k in ("aborted", "t_hover", "mass", "lateral_dir", "test_xy", "end")},
            onboard=(d["onboard"] or {}).get("_file"))
    r = res["real"]
    print(f"{args.log.name}: aborted {r['meta']['aborted']}, hover thrust {fmt(r['meta']['t_hover'])} N "
          f"(model m*g {r['meta']['mass'] * G:.3f}), onboard log {r['onboard']}")
    sim = {p["phase"]: p for p in res.get("sim", {}).get("phases", [])}
    print(f"\n{'phase':18s}{'T_cmd':>7s}{'F':>7s}{'gain':>7s}{'sim':>7s}{'vbat':>7s}{'vmin':>7s}{'pwm':>6s}{'rpm':>8s}")
    for p in r["phases"]:
        s = sim.get(p["phase"], {})
        print(f"{p['phase']:18s}{fmt(p['T_cmd']):>7s}{fmt(p['F']):>7s}{fmt(p['gain'], 2):>7s}"
              f"{fmt(s.get('gain'), 2):>7s}{fmt(p.get('vbat'), 2):>7s}{fmt(p.get('vbat_min'), 2):>7s}"
              f"{fmt(p.get('pwm_max'), 2):>6s}{fmt(p.get('rpm'), 0):>8s}")
    print("\nresponses" + ("   (real | sim)" if "sim" in res else ""))
    sr = res.get("sim", {}).get("responses", {})
    for k, v in r["responses"].items():
        print(f"  {k:32s} {fmt(v)}" + (f" | {fmt(sr.get(k))}" if "sim" in res else ""))
    if args.json:
        args.json.write_text(json.dumps(res, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
