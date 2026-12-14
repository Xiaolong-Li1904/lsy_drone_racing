"""Fly lsy_drone_racing/control/sysid_controller.py in the simulator (no rendering): safety check + sim reference.

    python scripts/sysid_sim.py                                   # nominal sim -> flight_logs/sim_sysid.npz
    python scripts/sysid_sim.py --thrust-scale 0.86 --delay 1     # weaker motors + one extra step of delay

Prints per module level the lowest / highest altitude and the largest distance from the test point, and
whether the flight was aborted. --thrust-scale multiplies the collective thrust actually applied (the real
drone delivered ~0.86 of the commanded thrust near the maximum on 2026-12-09), --delay holds every action
back by that many control steps. Same env settings as deployment (config file, attitude mode).
"""

from __future__ import annotations

import os

os.environ.setdefault("SCIPY_ARRAY_API", "1")

import argparse
import collections
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="level2.toml")
    ap.add_argument("--thrust-scale", type=float, default=1.0)
    ap.add_argument("--delay", type=int, default=0, help="extra control steps of action delay")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-time", type=float, default=200.0)
    ap.add_argument("--out", type=Path, default=None, help="npz path (default flight_logs/sim_sysid_*.npz)")
    args = ap.parse_args()

    sys.path.insert(0, str(ROOT))
    from gymnasium.wrappers.jax_to_numpy import JaxToNumpy

    from lsy_drone_racing.utils import load_config, load_controller

    cfg = load_config(ROOT / "config" / args.config)
    cfg.sim.render = False
    cfg.env.control_mode = "attitude"
    from lsy_drone_racing.envs.drone_race import DroneRaceEnv  # direct: gymnasium.make eats max_episode_steps

    env = JaxToNumpy(DroneRaceEnv(
        freq=cfg.env.freq, sim_config=cfg.sim, sensor_range=cfg.env.sensor_range,
        control_mode="attitude", track=cfg.env.track, disturbances=cfg.env.get("disturbances"),
        randomizations=cfg.env.get("randomizations"), seed=args.seed,
        max_episode_steps=int(args.max_time * cfg.env.freq) + 10))  # sim default is 30 s
    out = args.out or ROOT / "flight_logs" / f"sim_sysid_t{args.thrust_scale:.2f}_d{args.delay}.npz"
    os.environ["ADR_LOG_DIR"] = str(out.parent)
    os.environ["FLY_STAMP"] = out.stem.removesuffix("_sysid")
    ctrl_cls = load_controller(ROOT / "lsy_drone_racing/control/sysid_controller.py")
    obs, info = env.reset(seed=args.seed)
    ctrl = ctrl_cls(obs, info, cfg)
    queue = collections.deque()
    end = "time limit"
    for _ in range(int(args.max_time * cfg.env.freq)):
        action = ctrl.compute_control(obs, info)
        queue.append(np.asarray(action, np.float32).copy())
        applied = queue.popleft() if len(queue) > args.delay else queue[0]
        applied = applied.copy()
        applied[3] *= args.thrust_scale
        obs, reward, terminated, truncated, info = env.step(applied)
        done = ctrl.step_callback(action, obs, reward, terminated, truncated, info)
        if terminated or truncated:
            end = "TERMINATED by the env (crash / safety limits)"
            break
        if done:
            end = "finished"
            break
    ctrl._save()
    env.close()
    saved = Path(ctrl._log_path)
    z = np.load(saved)
    meta = json.loads(str(z["meta"]))
    print(f"\n{end}; aborted: {meta['aborted']}; {len(z['t']) / cfg.env.freq:.1f} s; log {saved}")
    print(f"hover thrust {meta['t_hover']:.3f} N (mass*g {meta['mass'] * 9.81:.3f} N); lateral {meta['lateral_dir']}")
    print(f"{'module':8s}{'level':>6s}{'z min':>8s}{'z max':>8s}{'dist max':>10s}")
    for lv in meta["levels"]:
        print(f"{lv['module']:8s}{lv['level']:6d}{lv['zmin']:8.2f}{lv['zmax']:8.2f}{lv['dmax']:10.2f}")


if __name__ == "__main__":
    main()
