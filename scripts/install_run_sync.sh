#!/bin/bash
# macOS: copy finished robot runs to this laptop every minute, in the background.
#
#   scripts/install_run_sync.sh              install, or update after changes
#   scripts/install_run_sync.sh --uninstall  remove it
#
# It installs a launchd agent that runs scripts/sync_runs.sh every 60 s while
# you are logged in. Runs land in this repo's ws/bags/ (ignored by git), and a
# notification says when one arrives. Log: ~/Library/Logs/unibots-sync-runs.log
#
# The script is copied out of the repo first, so switching branches cannot
# make the background job vanish from under launchd.
set -euo pipefail

LABEL=uk.unibots.sync-runs
PLIST="$HOME/Library/LaunchAgents/$LABEL.plist"
HOME_DIR="$HOME/Library/Application Support/unibots-redemption"
LOG="$HOME/Library/Logs/unibots-sync-runs.log"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="${UNIBOTS_REPO:-$(cd "$HERE/.." && pwd)}"      # where runs are copied to

if [ "$(uname)" != Darwin ]; then
    echo "This is for macOS. Elsewhere, run scripts/sync_runs.sh from cron." >&2
    exit 1
fi

launchctl bootout "gui/$(id -u)/$LABEL" 2>/dev/null || true

if [ "${1:-}" = "--uninstall" ]; then
    rm -f "$PLIST" "$HOME_DIR/sync_runs.sh"
    echo "Removed. Runs already copied stay in $REPO/ws/bags."
    exit 0
fi

mkdir -p "$HOME_DIR" "$(dirname "$PLIST")" "$(dirname "$LOG")"
cp "$HERE/sync_runs.sh" "$HOME_DIR/sync_runs.sh"
chmod +x "$HOME_DIR/sync_runs.sh"

cat > "$PLIST" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>Label</key><string>$LABEL</string>
    <key>ProgramArguments</key>
    <array>
        <string>/bin/bash</string>
        <string>$HOME_DIR/sync_runs.sh</string>
    </array>
    <key>EnvironmentVariables</key>
    <dict>
        <key>UNIBOTS_REPO</key><string>$REPO</string>
    </dict>
    <key>StartInterval</key><integer>60</integer>
    <key>RunAtLoad</key><true/>
    <key>StandardOutPath</key><string>$LOG</string>
    <key>StandardErrorPath</key><string>$LOG</string>
</dict>
</plist>
EOF

launchctl bootstrap "gui/$(id -u)" "$PLIST"
echo "Installed. Every minute, finished runs are copied from the robot to:"
echo "    $REPO/ws/bags"
echo "Log: $LOG"
