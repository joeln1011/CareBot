#!/bin/sh
# Install CareBot-MDS on the CareBot GoPiGo (Raspbian for Robots, user pi, Python 3.7).
#   cd ~/carebot && sh install_gopigo.sh
# Needs internet once (the robot is on the home Wi-Fi).  Takes 5-15 minutes.
set -e
cd "$(dirname "$0")"
echo "== system packages"
sudo apt-get update
sudo apt-get install -y python3-flask python3-opencv python3-numpy python3-picamera \
    python3-serial espeak ffmpeg alsa-utils
echo "== person detector (TFLite)"
pip3 install --user --extra-index-url https://google-coral.github.io/py-repo/ tflite_runtime \
  || echo "   (no TFLite: the robot uses the slower OpenCV detector, or run with DETECTOR=off)"
pip3 install --user rplidar-roboticia >/dev/null 2>&1 || true
echo "== the camera and port 8000 belong to CareBot now: stop the old live camera"
sudo systemctl disable --now live_cam 2>/dev/null || true
echo "== start CareBot at every power-on"
sed "s#/home/pi/carebot#$(pwd)#g" carebot.service | sudo tee /etc/systemd/system/carebot-mds.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable carebot-mds
mkdir -p logs
echo
echo "Done.  Start it now with:   sudo systemctl start carebot-mds"
echo "Dashboard:                  http://dex.local:8000"
echo "Its log:                    tail -f $(pwd)/logs/app.log"
