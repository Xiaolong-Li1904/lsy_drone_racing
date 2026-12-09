#!/usr/bin/env bash
# Add a note to the flight logs, e.g. battery state or what happened (uploaded with the next ./fly.sh).
#
#   ./note.sh 电池红闪 第3圈擦到2号门     # appends "<date time> <text>" to flight_logs/notes.txt
#   ./note.sh                             # shows all notes
set -u
cd "$(dirname "$0")"
mkdir -p flight_logs
if [ $# -eq 0 ]; then
    cat flight_logs/notes.txt 2>/dev/null || echo "[note] no notes yet"
    exit 0
fi
echo "$(date '+%Y-%m-%d %H:%M:%S') $*" >> flight_logs/notes.txt
echo "[note] saved: $*   (uploaded with the next ./fly.sh, or now with ./fly.sh upload)"
