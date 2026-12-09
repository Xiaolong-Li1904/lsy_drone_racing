# CLAUDE.md — context for Claude sessions in this repo

The user writes in Chinese; answer in Chinese. They fly a real Crazyflie in the lab with RL policies and
prefer step-by-step commands they run themselves. The full operator manual is `LAB_DEPLOY.md` (Chinese) —
read it first; this file is background for you.

## What this repo is

- Official `learnsyslab/lsy_drone_racing` main (769cc13 + aaf24df, checked 2026-12-09 = official main), byte-identical except:
  - `config/level2.toml`: `controller.file = "level2_rl_kappa_controller.py"`, `env.control_mode = "attitude"`,
    `[[deploy.drones]] id = 2, channel = 80, drone = "cf21B_500"` (the drone is **cf2**).
  - Added: `lsy_drone_racing/control/level2_rl_controller.py`, `level2_rl_kappa_controller.py`,
    `lsy_drone_racing/rl/{__init__,actions,features,policy_np}.py`, `artifacts/race_init/*.npz + README.txt`,
    `fly.sh`, `note.sh`, `bag.sh`, `scripts/analyze_flight_log.py`, `kappa.txt`, `LAB_DEPLOY.md`, `TODAY.md`, this file.
- Do **not** modify other official files, and never the estimator (`drone-estimators` package in `.pixi/`).
  Choosing `--estimator_type` / `--drone_name` on the command line is allowed (official docs).
- **Deployment uses the UKF estimator**: `pixi run -e deploy estimator --drone_name cf2 --estimator_type ukf`
  (the default `diff` must not be used). Always give this exact command.
- Branches: `adr_project` repo branch `real-flight` (code) and the fork `Xiaolong-Li1904/lsy_drone_racing`
  `main` hold the same code — **always push both**; the user pulls from the **fork** on the lab PC (usually
  `~/lsy_drone_racing`; LAB_DEPLOY's `~/adr_project` means whichever clone is used). Flight logs go to
  `adr_project` branch `flight-logs` only (fixed in `fly.sh`, regardless of the clone).
- Files must stay LF (`.sh` break on Linux with CRLF); `tools/*.sh`, `fly.sh`, `note.sh`, `bag.sh` are mode 755.

## Controller and policies

- `Level2RLKappaController`: numpy MLP inference (feature_version 3, n_hist 2, n_vhist 1, 4 gates, 4 pillars),
  outputs [roll, pitch, yaw, collective thrust] in attitude mode at 50 Hz.
- Policy: env `ADR_RL_POLICY` (path) overrides `default_policy` = `artifacts/race_init/l3_kd1_tilt1.15.npz` (was general_tilt1.0 until 2026-12-09).
- kappa (0 safest .. 1 fastest): `ADR_KAPPA_FILE` (re-read each run) > `ADR_KAPPA` > 0. For kappa policies the
  roll/pitch limit widens from 1.0 rad to `kappa_tilt_hi` with kappa (as in training).
- Policies added 2026-12-09 (from the training session; level2 track, random delay 0.45–0.75 step, mean time):
  - `l3_kd1_tilt1.15` (= KD1_level3_kappa_policy_3000, md5 73aa9f1e…): **most recommended**. Level-3 generalist
    kappa policy (random tracks). `kappa_k0 = 0.5`: tilt 1.0 rad for kappa ≤ 0.5, widening to 1.15 above.
    level2: k0 97 %/5.40 s, k0.5 96 %/5.23 s. L3 3000 tracks 98.9 %/5.75 s (f10 98.6 %/5.87); delay 1.5 97.6 % (f10 95.8 %).
    Not related to the older `l2_delay1` (kD1_level2), despite the similar name.
  - `l3_kg6bbb_tilt1.15` (= KG6bbb_level3_kappa_policy_3000, md5 a3492ab3…): backup, most reliable on L2-style tracks;
    same kappa/tilt rule.
  - f10 baseline on the same test: 97 %/5.62 s.
- Older policies (level2 track, seeds 1–100, training-side numbers):
  - `l2_robust_tilt1.15` (= kFclr_4500): delay 0–2 trained. k1: ideal 97 %/3.94 s, d1 98 %/4.07, d2 90 %/4.29.
  - `l2_delay1_tilt1.15` (= kD1_6000): delay fixed 1 step. d1: k0 100 %/4.11 .. k1 99 %/3.88. At delay 0
    k1 only 62 % (it anticipates the delay) — do not judge it at delay 0. Delay 2 not evaluated.
  - `l2_kp1_tilt1.15` (= kP1_12000, newest): fractional delay 0.4-0.8 step (real equivalent delay measured ~0.6),
    thrust 0.9-1.1. Delay 0.6: k0 98 %/3.84 .. k1 93 %/3.64; held-out 101-200 k1 93 %/3.68. Fall back to l2_robust
    if thrust is far off. Sim check needs a fractional-delay wrapper ((1-f) u[t-k] + f u[t-k-1]).
  - `general_tilt1.0` (= f10_1500): generalist, no kappa, ~5.5 s.
  - `l2_risky_tilt1.4` (= kDdrk_3000): tilt up to 1.4 rad > ~1.15 rad hover limit; may lose altitude.
- Plan 2026-12-09 (decided by the user): every policy 2 flights at kappa 0, in the order general, l3_kd1, l3_kg6bbb,
  l2_robust, l2_kp1, l2_delay1, l2_risky; fly all regardless of result (crash / not completed), record and upload
  everything; stop only for hardware damage or safety. TODAY.md / LAB_DEPLOY §4 have the commands.
- The training PC's local repo also has a `--loop` / `--max_laps` mode (edits official `deploy.py` and
  `real_race_env.py`; gate sequence 0,1,2,3,1, then loops 1→2→3). It is **not** in this repo — do not add it
  without the user's decision (it breaks the "official files unchanged" rule).

## Flight flow (official, unchanged)

`deploy.py`: reset (track/start-position checks → connect → arm) → control loop starts immediately (no
confirmation, takes off directly) → ends when all 5 gate passages are done (`gate_order = [1,2,3,4,2]`),
then return-to-start and stop. Ctrl+C = immediate emergency stop (no return). `Track time` = first command
to last gate.

**Never start a flight yourself.** Do not run `./fly.sh` (except `./fly.sh upload`), `scripts/deploy.py`, or anything
that connects to / arms the drone, and do not use `FLY_DEPLOY_CMD` to get around it. Only the user starts a flight
by typing `./fly.sh` in terminal 3 and pressing Enter at its confirmation prompt (added 2026-12-09: the prompt reads
from /dev/tty; without a terminal fly.sh refuses with "REFUSED"; `FLY_DEPLOY_CMD` test runs skip the prompt).

## Flight logs and delay

- The controller records every step and saves `flight_logs/<stamp>_<policy>_k<kappa>.npz` at the end / on
  Ctrl+C (atexit). Keys: t, wall, x (policy input), raw, u, action, obs_* (all observation keys), meta (json).
  meta also gets `end` (terminated/truncated; absent = Ctrl+C), `end_n_gates_passed`, `finished_track` (2026-12-09).
- `fly.sh` runs deploy (output shown and tee'd to `flight_logs/<stamp>_console.txt`, PYTHONUNBUFFERED, `tee -i` so
  Ctrl+C still reaches deploy and the end is captured), appends a row to `flight_logs/flights.csv`
  (fly_start, policy, kappa, estimator [FLY_ESTIMATOR, default ukf], exit_code, result = Track time / Task not
  completed, npz, console), then commits everything in `flight_logs/` to local branch `flight-logs` with a separate
  index (code branch untouched) and pushes in the background to adr_project. `./fly.sh upload` = upload only.
  Tested 2026-12-09 in a temp clone (sim run, fake Track time, Ctrl+C mid-flight, upload to a local bare remote).
- `note.sh <text>` appends a timestamped line to `flight_logs/notes.txt` (battery, what happened); uploaded with
  the next `./fly.sh`. Ask the user for a note after each flight and offer the short command.
- Per-flight rosbag in `fly.sh` (default on, `FLY_BAG=0` off): `ros2 bag record -a -o flight_logs/bags/<stamp>
  -s mcap --storage-preset-profile zstd_fast -b 50000000` (falls back to plain `record -a -b 50000000`), started
  1.5 s before deploy in its own process group (`set -m`, so terminal Ctrl+C does not hit it), stopped with
  INT→TERM→KILL after deploy ends; output in `flight_logs/bags/<stamp>_record.txt`. Uploaded with the logs after
  every flight; files > 95 MB stay local. Needs `ros2` on PATH (inside `pixi shell -e deploy`), otherwise warns and
  flies without a bag. Tested on Windows only with a fake `ros2` (normal, fallback, Ctrl+C, no ros2, size cap) —
  the real recording must be checked after the first lab flight (`ls flight_logs/bags/`, `*_record.txt`).
- `bag.sh` (optional terminal 4, whole session, local only in `bags/`, never uploaded).
- Uploads go ONLY to `adr_project` branch `flight-logs`; code goes to both repos (fork main + real-flight).
- `scripts/analyze_flight_log.py`: fits measured roll/pitch to commanded roll/pitch shifted by d steps;
  `equiv_delay_steps = raw lag - 1.33` (sim baseline). Sim check: added delay 0/1/2 → 0.00/1.02/1.90.
  ~0.4-0.8 → l2_kp1; ~1 → l2_delay1; ~0 or ≥1.5 → l2_robust. Estimator is ukf (required); it affects the delay estimate.

## Status

- 2026-12-09: real test session. Added `l3_kd1` / `l3_kg6bbb`; plan as above. Added console/flights.csv/notes
  logging to `fly.sh`, `note.sh`, `bag.sh` (rosbag), end-of-episode info in the controller meta. Still no `flight-logs` branch on
  GitHub, i.e. no real-flight log has been uploaded yet — check `flight_logs/` and upload.

### 2026-11-25

- First lab session: 2 flights were made with the official `python scripts/deploy.py` command; no logs reached
  GitHub (unknown whether they were flown from `~/adr_project`). If `~/adr_project/flight_logs/` has files on
  the lab PC, upload them with `./fly.sh upload`.
- The training session reports a measured real equivalent delay of ~0.6 step (2026-11-25); kP1 was trained for it.
  Confirm with our own logs (`scripts/analyze_flight_log.py`).
