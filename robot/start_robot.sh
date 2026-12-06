#!/bin/bash
# Starts the sensor service (obstacle, battery, live map) and the patrol program together.
source ~/robot-env/bin/activate
export LIBCAMERA_RPI_CONFIG_FILE=$HOME/room-audit-robot/robot/camera.yaml
cd ~/room-audit-robot/robot
pkill -f sensors_service.py 2>/dev/null
SENSORS_OFF=${SENSORS_OFF-ultrasonic} python sensors_service.py &
SENS=$!
trap "kill $SENS 2>/dev/null" EXIT
python patrol_web.py
