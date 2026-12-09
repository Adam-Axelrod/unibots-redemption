#!/bin/bash
# Copy every finished run from the robot to this laptop's ws/bags/.
#
# The robot records each test run itself (run_recorder, started by
# robot.launch.py). This fetches the ones that have finished. Safe to run any
# time: a run is copied once, and a run still being recorded is left alone.
#
#   scripts/sync_runs.sh                 once, by hand
#   scripts/install_run_sync.sh          every minute, in the background (macOS)
#
# Then replay one in the sim container: see ws/src/robot_bringup/launch/replay.launch.py
#
# ROBOT_HOST overrides the ssh name (default rpi5, see docs/remote-access.md).
# UNIBOTS_REPO overrides where the repo is (the background job sets it).
set -uo pipefail

REPO="${UNIBOTS_REPO:-$(cd "$(dirname "$0")/.." && pwd)}"
DEST="$REPO/ws/bags"
HOST="${ROBOT_HOST:-rpi5}"
REMOTE="Projects/unibots-redemption/ws/bags"
mkdir -p "$DEST"

# A background job has no terminal to type the key's passphrase into. On a Mac,
# load it from the keychain, where ssh keeps it after you first type it.
if [ "$(uname)" = Darwin ]; then
    ssh-add --apple-load-keychain -q >/dev/null 2>&1 || true
fi

# Finished runs only: a run still recording has a .recording file in it.
runs=$(ssh -o BatchMode=yes -o ConnectTimeout=5 "$HOST" \
    "cd $REMOTE 2>/dev/null || exit 0
     for d in run_*/; do
         [ -d \"\$d\" ] && [ ! -e \"\${d}.recording\" ] && echo \"\${d%/}\"
     done
     exit 0" 2>/dev/null)                # ssh's own failure is 255: unreachable
reached=$?

# Log only when the robot comes and goes, not every minute it is switched off.
STATE="$DEST/.robot_reachable"
if [ $reached -ne 0 ]; then
    [ -e "$STATE" ] && echo "$(date '+%F %T') robot not reachable"
    rm -f "$STATE"
    exit 0
fi
[ -e "$STATE" ] || { echo "$(date '+%F %T') robot reachable"; touch "$STATE"; }

new=()
for run in $runs; do
    [ -e "$DEST/$run/.synced" ] && continue       # already have it
    if rsync -a "$HOST:$REMOTE/$run/" "$DEST/$run/"; then
        touch "$DEST/$run/.synced"
        new+=("$run")
    else
        echo "$(date '+%F %T') failed to copy $run; will retry"
    fi
done

if [ ${#new[@]} -gt 0 ]; then
    echo "$(date '+%F %T') copied ${#new[@]} run(s): ${new[*]}"
    if [ "$(uname)" = Darwin ]; then
        osascript -e "display notification \"${new[*]}\" with title \"Robot run saved\"" \
            >/dev/null 2>&1 || true
    fi
fi
