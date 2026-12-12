#!/bin/bash
# Double-click this file: it serves keyboard_gui.html on this Mac only and opens it in Google Chrome.
# (Chrome talks to the ESP32 directly over USB with Web Serial. Nothing to install.)
# Close this Terminal window when you are done.
cd "$(dirname "$0")" || exit 1
PORT=8765
URL="http://localhost:$PORT/keyboard_gui.html"
if ! lsof -i "tcp:$PORT" >/dev/null 2>&1; then
  python3 -m http.server "$PORT" --bind 127.0.0.1 >/dev/null 2>&1 &
  SERVER=$!
  trap 'kill $SERVER 2>/dev/null' EXIT
  sleep 0.6
fi
open -a "Google Chrome" "$URL" || open "$URL"
echo "Trash Cart keyboard GUI: $URL"
echo "Leave this window open while you use the GUI. Ctrl+C or close it to stop."
[ -n "$SERVER" ] && wait "$SERVER"
