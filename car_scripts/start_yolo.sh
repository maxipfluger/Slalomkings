#!/bin/bash
# YOLO on the OAK-D camera chip instead of the OpenCV detector (tested 29.11.: 5 yellow + pink, ~11 Hz).
# Order:  bash car_scripts/start_all.sh   ->   bash car_scripts/start_yolo.sh   ->   bash car_scripts/run_driver.sh
# Back to OpenCV: bash car_scripts/stop_all.sh, then start_all.sh only.
source /opt/ros/$ROS_DISTRO/setup.bash
for f in $(find /home/projects -name setup.bash -path "*install*" -not -path "*/ros2_ws/*"); do source "$f"; done
source /home/projects/ros2_ws/install/setup.bash
mkdir -p /home/projects/logs
FUSION_EXTRA=()
if [ -n "${1:-}" ]; then
  if [ ! -r "$1" ]; then
    echo "Cannot read fusion parameter file: $1" >&2
    exit 1
  fi
  FUSION_EXTRA=(--params-file "$1")
fi

# The OAK-D can only be opened by one program -> stop the course camera node first.
# oak_ai also publishes /camera/color/image_raw, so the OpenCV detector keeps running (its output is not used).
pkill -f multi_cam
pkill -f lib/slalom/fusion
sleep 2
nohup ros2 run slalom oak_ai > /home/projects/logs/oak_ai.log 2>&1 &
sleep 8

# Same fusion settings as start_all.sh, but the camera cones come from YOLO (/cones/ai).
TRACK_RANGE=${TRACK_RANGE:-2.0}
nohup ros2 run slalom fusion --ros-args -p opencv_topic:=/cones/ai -p lidar_track:=true -p track_yaw_deg:=-1.0 \
  -p track_max_range:=$TRACK_RANGE -p yaw_offset_deg:=5.0 "${FUSION_EXTRA[@]}" > /home/projects/logs/fusion.log 2>&1 &
sleep 3

grep -q "auf der Kamera laeuft" /home/projects/logs/oak_ai.log && echo "YOLO OK" \
  || echo "ACHTUNG: YOLO laeuft nicht -> /home/projects/logs/oak_ai.log"
N=$(pgrep -fc "lib/slalom/fusion")
[ "$N" = "1" ] && grep -q "/cones/ai" /home/projects/logs/fusion.log && echo "Fusion OK (/cones/ai)" \
  || echo "ACHTUNG: $N fusion(s) running or not on /cones/ai -> /home/projects/logs/fusion.log"
echo "Pi power: run 'vcgencmd get_throttled' OUTSIDE the container, it must say throttled=0x0"
