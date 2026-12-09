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
#   - one row is appended to flight_logs/flights.csv (policy, kappa, estimator, exit code, Track time, files).
# Then everything in flight_logs/ (npz, console, flights.csv, notes.txt from ./note.sh) is committed to the local
# branch flight-logs (without touching the checked-out code branch) and pushed to adr_project in the background.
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
if [ -n "${FLY_DEPLOY_CMD:-}" ]; then
    CMD=($FLY_DEPLOY_CMD)
elif [ "${PIXI_ENVIRONMENT_NAME:-}" = "deploy" ]; then
    CMD=(python scripts/deploy.py --config "$CONFIG" "$@")
else
    CMD=(pixi run -e deploy python scripts/deploy.py --config "$CONFIG" "$@")
fi
shopt -s nullglob
if [ "${FLY_DEPLOY_CMD:-}" = "true" ]; then
    echo "[fly] upload only (no flight)"
else
    STAMP=$(date +%Y%m%d_%H%M%S)
    POLICY=${ADR_RL_POLICY:-general_tilt1.0.npz}
    POLICY=$(basename "$POLICY")
    KAPPA=$(cat "${ADR_KAPPA_FILE:-/nonexistent}" 2>/dev/null || echo "${ADR_KAPPA:-0}")
    KAPPA=$(echo $KAPPA)   # strip whitespace / newline
    ESTIMATOR=${FLY_ESTIMATOR:-ukf}
    CONSOLE=flight_logs/${STAMP}_console.txt
    before=$(printf '%s\n' flight_logs/*.npz | sort)
    echo "[fly] policy=$POLICY  kappa=$KAPPA  estimator=$ESTIMATOR"
    trap 'echo "[fly] Ctrl+C -> saving log"' INT   # a handler (not ignore), so deploy.py still gets Ctrl+C
    # Terminal output is shown as usual and also saved (tee -i ignores Ctrl+C, so the end is still captured).
    PYTHONUNBUFFERED=1 "${CMD[@]}" 2>&1 | tee -i "$CONSOLE"
    rc=${PIPESTATUS[0]}
    trap - INT
    result=$(grep -oE "Track time: [0-9.]+ ?s|Task not completed" "$CONSOLE" | tail -1)
    [ -z "$result" ] && result="no result (Ctrl+C or error)"
    newnpz=$(comm -13 <(echo "$before") <(printf '%s\n' flight_logs/*.npz | sort) | xargs -r -n1 basename | tr '\n' ' ')
    [ -f flight_logs/flights.csv ] || echo "fly_start,policy,kappa,estimator,exit_code,result,npz,console" > flight_logs/flights.csv
    echo "$STAMP,$POLICY,$KAPPA,$ESTIMATOR,$rc,$result,${newnpz% },$(basename "$CONSOLE")" >> flight_logs/flights.csv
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
git add -f flight_logs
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
