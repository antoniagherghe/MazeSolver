#!/usr/bin/env bash
# Show the car's course map automatically every time it is plugged in (USB-C on J17).
# Installs a macOS LaunchAgent that runs `tools/course_show.py --watch` in the background
# from login on. Each new recording is saved in tools/runs/ and the map opens in the browser.
#   tools/course_autoshow.sh install     # start now and at every login
#   tools/course_autoshow.sh uninstall   # stop and remove
#   tools/course_autoshow.sh status      # is it running? last log lines
set -euo pipefail
LABEL="com.mazesolver.courseshow"
PLIST="$HOME/Library/LaunchAgents/$LABEL.plist"
LOG="$HOME/Library/Logs/courseshow.log"
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="$(command -v python3)"

case "${1:-}" in
  install)
    mkdir -p "$(dirname "$PLIST")" "$(dirname "$LOG")"
    cat > "$PLIST" <<PLISTEOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
  <key>Label</key><string>$LABEL</string>
  <key>ProgramArguments</key><array>
    <string>$PY</string><string>-u</string><string>$HERE/course_show.py</string><string>--watch</string>
  </array>
  <key>RunAtLoad</key><true/>
  <key>KeepAlive</key><true/>
  <key>StandardOutPath</key><string>$LOG</string>
  <key>StandardErrorPath</key><string>$LOG</string>
</dict></plist>
PLISTEOF
    launchctl bootout "gui/$(id -u)/$LABEL" 2>/dev/null || true
    launchctl bootstrap "gui/$(id -u)" "$PLIST"
    echo "installed: the map opens whenever the car is plugged in (log: $LOG)"
    ;;
  uninstall)
    launchctl bootout "gui/$(id -u)/$LABEL" 2>/dev/null || true
    rm -f "$PLIST"
    echo "removed"
    ;;
  status)
    launchctl print "gui/$(id -u)/$LABEL" 2>/dev/null | grep -E "state|pid" || echo "not running"
    tail -n 5 "$LOG" 2>/dev/null || true
    ;;
  *)
    echo "usage: $0 install|uninstall|status" >&2; exit 2 ;;
esac
