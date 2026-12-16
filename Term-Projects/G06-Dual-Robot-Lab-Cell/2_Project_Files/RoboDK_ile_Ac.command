#!/bin/zsh
# Opens MECE574_Lab_Cell.rdk in RoboDK (double-clicking the .rdk while RoboDK is closed opens an empty station on macOS).
cd "$(dirname "$0")"
APP="$HOME/Desktop/RoboDK.app"; [ -d "$APP" ] || APP="$HOME/RoboDK/RoboDK.app"
if pgrep -f "RoboDK.app/Contents/MacOS/RoboDK" >/dev/null; then open -a "$APP" "$PWD/MECE574_Lab_Cell.rdk"
else nohup "$APP/Contents/MacOS/RoboDK" "$PWD/MECE574_Lab_Cell.rdk" >/dev/null 2>&1 &; fi
sleep 1; osascript -e 'tell application "Terminal" to close (every window whose name contains "RoboDK_ile_Ac")' >/dev/null 2>&1 &
