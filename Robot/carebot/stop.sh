#!/bin/sh
# Stop the CareBot app and make sure the wheels are stopped.
cd "$(dirname "$0")"
if [ -f carebot.pid ]; then
  kill "$(cat carebot.pid)" 2>/dev/null
  rm -f carebot.pid
  sleep 1
fi
PY=/opt/miniconda3/bin/python3
[ -x "$PY" ] || PY=python3
"$PY" -c "import easygopigo3 as e; g = e.EasyGoPiGo3(); g.stop(); g.close_eyes()" 2>/dev/null
echo "stopped"
