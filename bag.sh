#!/usr/bin/env bash
# Record ALL ROS 2 topics (Vicon, estimator, commands, tf, ...) for the whole session into bags/.
# Run it in its own terminal (terminal 4) after mocap + estimator are up, before the first flight;
# leave it running and stop it with Ctrl+C after the last flight. Ctrl+C here only stops the recording,
# it does not affect the drone. Bags stay on this PC (too large for git): copy bags/ by USB afterwards.
#
#   ./bag.sh              # = ros2 bag record -a -o bags/<date>_<time>
#   ./bag.sh --topics     # only list the current topics
set -u
cd "$(dirname "$0")"
GITDIR=$(git rev-parse --git-dir)
grep -qx "bags/" "$GITDIR/info/exclude" 2>/dev/null || echo "bags/" >> "$GITDIR/info/exclude"   # never upload
mkdir -p bags

if [ "${PIXI_ENVIRONMENT_NAME:-}" = "deploy" ]; then ROS2=(ros2); else ROS2=(pixi run -e deploy ros2); fi
if [ "${1:-}" = "--topics" ]; then exec "${ROS2[@]}" topic list; fi

free_kb=$(df -Pk . | awk 'NR==2 {print $4}')
echo "[bag] free disk space: $((free_kb / 1024)) MB"
if [ "$free_kb" -lt 2097152 ]; then
    echo "[bag] WARNING: less than 2 GB free -- delete old bags/ first or the disk may fill up"
fi
name=bags/$(date +%Y%m%d_%H%M%S)
echo "[bag] recording all topics to $name  (Ctrl+C = stop recording only)"
exec "${ROS2[@]}" bag record -a -o "$name" "$@"
