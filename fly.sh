#!/usr/bin/env bash
# Fly one flight and upload its log to GitHub (branch flight-logs), see LAB_DEPLOY.md.
#
#   ./fly.sh                     # = python scripts/deploy.py --config level2.toml
#   ./fly.sh --render True       # extra arguments are passed to deploy.py
#   ./fly.sh upload              # do not fly, only upload flight_logs/ (= FLY_DEPLOY_CMD=true ./fly.sh)
#
# Per flight (also after Ctrl+C):
#   - the controller writes flight_logs/<stamp>_<policy>_k<kappa>.npz (every control step),
#   - the terminal output of deploy.py is saved to flight_logs/<stamp>_console.txt,
#   - scripts/deploy_cflog.py (= deploy.py + recording; FLY_CFLOG=0 -> plain deploy.py, FLY_CFLOG=min -> less):
#     flight_logs/<stamp>_<drone>_cf.npz onboard log (battery, motors, IMU, attitude, controller, estimate,
#     firmware + all params), <stamp>_meta.json (git commit, settings, measured + nominal track, drone, battery),
#     <stamp>_git.diff (uncommitted code changes),
#   - battery number: export FLY_BAT=3 once after every battery swap (written to flights.csv and meta.json),
#   - one row is appended to flight_logs/flights.csv (policy, kappa, estimator, exit code, Track time, files),
#   - a rosbag of all ROS topics is recorded to flight_logs/bags/<stamp>/ (from 1.5 s before take-off until
#     deploy.py ends; needs ros2 on PATH = inside 'pixi shell -e deploy'; FLY_BAG=0 disables it).
# Then everything in flight_logs/ (npz, console, flights.csv, bags, notes.txt from ./note.sh) is committed to the
# local branch flight-logs (without touching the checked-out code branch) and pushed to adr_project in the
# background -- after every flight. Files > 95 MB (GitHub limit) stay local; bags are split at 50 MB.
# Env: FLY_REMOTE (default: adr_project on GitHub, no matter which repo was cloned),
#      FLY_CONFIG (default level2.toml), FLY_NO_PUSH=1 (commit only),
#      FLY_ESTIMATOR (written to flights.csv, default ukf = the estimator required for deployment),
#      FLY_DEPLOY_CMD (replace the deploy command, e.g. a sim for testing; "true" = upload only).
set -u
cd "$(dirname "$0")"
REMOTE=${FLY_REMOTE:-https://github.com/Xiaolong-Li1904/adr_project.git}   # logs always go to adr_project
BRANCH=flight-logs
CONFIG=${FLY_CONFIG:-level2.toml}
GITDIR=$(git rev-parse --git-dir)
PUSHLOG="$GITDIR/flight-logs-push.log"
if [ "${1:-}" = "upload" ]; then FLY_DEPLOY_CMD=true; shift; fi

# Keep flight_logs/ out of the code branch (local exclude, no change to .gitignore).
grep -qx "flight_logs/" "$GITDIR/info/exclude" 2>/dev/null || echo "flight_logs/" >> "$GITDIR/info/exclude"
mkdir -p flight_logs

# Result of the previous background upload.
if [ -f "$PUSHLOG" ] && grep -qiE "error|fatal|rejected" "$PUSHLOG"; then
    echo "[fly] WARNING: last upload failed (will retry now): $(tail -1 "$PUSHLOG")"
fi

# ---- fly -------------------------------------------------------------------------------------------
DEPLOY=scripts/deploy_cflog.py   # deploy.py + onboard battery/motor log
[ "${FLY_CFLOG:-1}" = "0" ] && DEPLOY=scripts/deploy.py
if [ -n "${FLY_DEPLOY_CMD:-}" ]; then
    CMD=($FLY_DEPLOY_CMD)
elif [ "${PIXI_ENVIRONMENT_NAME:-}" = "deploy" ]; then
    CMD=(python $DEPLOY --config "$CONFIG" "$@")
else
    CMD=(pixi run -e deploy python $DEPLOY --config "$CONFIG" "$@")
fi
shopt -s nullglob

# ---- per-flight rosbag (all topics, mcap + zstd, split into 50 MB files so every file can be uploaded) -----
# Runs in its own process group (set -m): Ctrl+C in the terminal stops the drone, not the recording; the
# recording is stopped cleanly (SIGINT) after deploy.py has ended. Any failure here only prints a warning.
BAGPID=""
BAGDIR=""
bag_start() {
    [ "${FLY_BAG:-1}" = "0" ] && return 0
    local ros2=${FLY_ROS2:-ros2}
    if ! command -v "$ros2" >/dev/null 2>&1; then
        echo "[fly] WARNING: ros2 not found (run inside 'pixi shell -e deploy') -> no rosbag for this flight"
        return 0
    fi
    mkdir -p flight_logs/bags
    BAGDIR=flight_logs/bags/${STAMP}
    local out=flight_logs/bags/${STAMP}_record.txt
    local try
    for try in compressed plain; do
        rm -rf "$BAGDIR"
        set -m
        if [ $try = compressed ]; then
            "$ros2" bag record -a -o "$BAGDIR" -s mcap --storage-preset-profile zstd_fast -b 50000000 >> "$out" 2>&1 < /dev/null &
        else
            "$ros2" bag record -a -o "$BAGDIR" -b 50000000 >> "$out" 2>&1 < /dev/null &
        fi
        BAGPID=$!
        set +m
        sleep 1.5   # topic discovery before take-off
        kill -0 "$BAGPID" 2>/dev/null && { echo "[fly] rosbag recording ($try) -> $BAGDIR"; return 0; }
    done
    echo "[fly] WARNING: rosbag did not start (see $out) -- flying without it"
    BAGPID=""
}
bag_stop() {
    [ -z "$BAGPID" ] && return 0
    local i sig
    for sig in INT TERM KILL; do
        kill -$sig "$BAGPID" 2>/dev/null || break
        for i in $(seq 40); do kill -0 "$BAGPID" 2>/dev/null || break; sleep 0.25; done
        kill -0 "$BAGPID" 2>/dev/null || break
        echo "[fly] rosbag did not stop on SIG$sig"
    done
    wait "$BAGPID" 2>/dev/null
    echo "[fly] rosbag saved: $BAGDIR ($(du -sh "$BAGDIR" 2>/dev/null | cut -f1))"
    BAGPID=""
}

if [ "${FLY_DEPLOY_CMD:-}" = "true" ]; then
    echo "[fly] upload only (no flight)"
else
    POLICY=${ADR_RL_POLICY:-l3_kd1_tilt1.15.npz}
    POLICY=$(basename "$POLICY")
    KAPPA=$(cat "${ADR_KAPPA_FILE:-/nonexistent}" 2>/dev/null || echo "${ADR_KAPPA:-0}")
    KAPPA=$(echo $KAPPA)   # strip whitespace / newline
    ESTIMATOR=${FLY_ESTIMATOR:-ukf}
    BAT=${FLY_BAT:-unknown}
    echo "[fly] policy=$POLICY  kappa=$KAPPA  estimator=$ESTIMATOR  battery=$BAT"
    [ "$BAT" = unknown ] && echo "[fly] tip: after a battery swap type  export FLY_BAT=<battery number>"
    STAMP=$(date +%Y%m%d_%H%M%S)
    export FLY_STAMP=$STAMP   # name of the onboard log flight_logs/<stamp>_cf.npz
    CONSOLE=flight_logs/${STAMP}_console.txt
    before=$(printf '%s\n' flight_logs/*.npz | sort)
    bag_start
    trap 'echo "[fly] Ctrl+C -> saving log"' INT   # a handler (not ignore), so deploy.py still gets Ctrl+C
    # Terminal output is shown as usual and also saved (tee -i ignores Ctrl+C, so the end is still captured).
    PYTHONUNBUFFERED=1 "${CMD[@]}" 2>&1 | tee -i "$CONSOLE"
    rc=${PIPESTATUS[0]}
    trap - INT
    bag_stop
    result=$(grep -oE "Track time: [0-9.]+ ?s|Task not completed" "$CONSOLE" | tail -1)
    [ -z "$result" ] && result="no result (Ctrl+C or error)"
    newnpz=$(comm -13 <(echo "$before") <(printf '%s\n' flight_logs/*.npz | sort) | xargs -r -n1 basename | tr '\n' ' ')
    [ -f flight_logs/flights.csv ] || echo "fly_start,policy,kappa,estimator,exit_code,result,npz,console,drone,battery" > flight_logs/flights.csv
    head -1 flight_logs/flights.csv | grep -q ",drone,battery" || sed -i '1s/$/,drone,battery/' flight_logs/flights.csv
    DRONE=$(grep -o '"drone": "[^"]*"' "flight_logs/${STAMP}_meta.json" 2>/dev/null | head -1 | cut -d'"' -f4)
    echo "$STAMP,$POLICY,$KAPPA,$ESTIMATOR,$rc,$result,${newnpz% },$(basename "$CONSOLE"),${DRONE:-unknown},$BAT" >> flight_logs/flights.csv
    echo "[fly] result: $result  (exit code $rc)"
fi

# ---- commit flight_logs/ to branch flight-logs (separate index, code branch untouched) --------------
logs=(flight_logs/*)
[ ${#logs[@]} -eq 0 ] && { echo "[fly] no flight log"; exit 0; }

export GIT_INDEX_FILE="$GITDIR/flight-logs.index"
if ! git rev-parse -q --verify "refs/heads/$BRANCH" >/dev/null; then
    git fetch -q "$REMOTE" "$BRANCH:$BRANCH" 2>/dev/null || true   # continue the remote branch if it exists
fi
parent=$(git rev-parse -q --verify "refs/heads/$BRANCH" || true)
if [ -n "$parent" ]; then git read-tree "$parent"; else git read-tree --empty; fi
# Everything below the GitHub file limit is uploaded; larger files (should not happen, bags are split) stay local.
MAXKB=$(( ${FLY_MAX_FILE_MB:-95} * 1024 ))
big=$(find flight_logs -type f -size +${MAXKB}k)
[ -n "$big" ] && echo "[fly] WARNING: too large for GitHub, kept locally only: $big"
find flight_logs -type f -size -${MAXKB}k -print0 | xargs -0 -r git add -f --
tree=$(git write-tree)
if [ -n "$parent" ] && [ "$tree" = "$(git rev-parse "$parent^{tree}")" ]; then
    echo "[fly] no new log"
else
    new=$(git diff --cached --name-only ${parent:+"$parent"} 2>/dev/null | xargs -n1 basename 2>/dev/null | tr '\n' ' ')
    [ -z "$parent" ] && new=$(git ls-files | xargs -n1 basename | tr '\n' ' ')
    # Works even if this PC has no git identity configured.
    git config user.email >/dev/null 2>&1 || export GIT_AUTHOR_NAME=Xiaolong-Li1904 GIT_COMMITTER_NAME=Xiaolong-Li1904 \
        GIT_AUTHOR_EMAIL=Xiaolong-Li1904@users.noreply.github.com GIT_COMMITTER_EMAIL=Xiaolong-Li1904@users.noreply.github.com
    if commit=$(git commit-tree "$tree" ${parent:+-p "$parent"} -m "flight $(date +%Y-%m-%d_%H:%M:%S): $new") \
            && git update-ref "refs/heads/$BRANCH" "$commit"; then
        echo "[fly] committed to $BRANCH: $new"
    else
        echo "[fly] WARNING: commit to $BRANCH failed -- the logs are still in flight_logs/, run ./fly.sh upload later"
    fi
fi
unset GIT_INDEX_FILE

# ---- quick result of the newest log -------------------------------------------------------------------
newest=$(ls -t flight_logs/*.npz 2>/dev/null | head -1)
if [ -n "$newest" ]; then
    if [ -n "${FLY_DEPLOY_CMD:-}" ] || [ "${PIXI_ENVIRONMENT_NAME:-}" = "deploy" ]; then PY=(python); else PY=(pixi run -e deploy python); fi
    "${PY[@]}" -W ignore scripts/analyze_flight_log.py "$newest" 2>/dev/null | head -1 || true
fi

# ---- upload in the background --------------------------------------------------------------------------
if [ "${FLY_NO_PUSH:-0}" != "1" ]; then
    ( git push -q "$REMOTE" "$BRANCH:$BRANCH" > "$PUSHLOG" 2>&1 && echo "ok $(date +%T)" >> "$PUSHLOG" ) &
    echo "[fly] uploading to adr_project/$BRANCH in the background (status: $PUSHLOG)"
fi
