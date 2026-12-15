#!/bin/sh
# Start the CareBot app in the background. Dashboard: http://10.10.10.10:8000
# (robot's GoPiGo Wi-Fi) or http://<cable-ip>:8000. Motors stay OFF until
# switched on in the dashboard.
#   ./start.sh                normal
#   DETECTOR=off ./start.sh   without the neural-net detector (low CPU / power)
# Also run at power-on by the jupyter user's crontab:
#   @reboot sleep 40 && /home/jupyter/carebot/start.sh
cd "$(dirname "$0")"
if [ -f carebot.pid ]; then
  pid=$(cat carebot.pid)
  # after a reboot the old pid may belong to another process: check it is us
  if kill -0 "$pid" 2>/dev/null && grep -q "app.py" "/proc/$pid/cmdline" 2>/dev/null; then
    echo "already running (pid $pid)"
    exit 0
  fi
  rm -f carebot.pid
fi
mkdir -p logs
PY=/opt/miniconda3/bin/python3
[ -x "$PY" ] || PY=python3
DETECTOR="${DETECTOR:-on}" setsid nohup "$PY" app.py > logs/app.log 2>&1 < /dev/null &
echo $! > carebot.pid
echo "started (pid $!) - dashboard on port 8000"
