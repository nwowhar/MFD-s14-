#!/bin/bash
# start.sh — Launch S14 MFD on Pi
BASE="$(cd "$(dirname "$0")" && pwd)"
python3 "$BASE/server.py" &
SERVER_PID=$!
sleep 1
chromium --kiosk --app="file://$BASE/index.html" --no-sandbox \
  --touch-events=enabled --disable-extensions --disable-sync \
  --no-first-run --disable-features=TranslateUI,VizDisplayCompositor \
  --force-device-scale-factor=1 --disable-pinch \
  --window-size=800,480 --window-position=0,0 --hide-scrollbars
kill $SERVER_PID
