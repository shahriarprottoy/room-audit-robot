# Room Audit Robot

**An autonomous robot that drives around a room, stops at each checkpoint, spots objects with AI and tells your phone what is missing or out of place.**

IoT Project 1 · Degree Programme in Internet of Things · Savonia University of Applied Sciences · December 2026
Author: MD Shahriar Fardin Protya (Group 11)

---

## What it does

The robot follows a taped line around a room. Wide strips of tape across the line mark **zones**. At every zone the robot stops, turns its camera left, centre and right, and recognises objects with **YOLO11n**, running on the Raspberry Pi itself. It compares what it found with an **expected layout** that you set on your phone, and reports every object as:

| Result | Meaning |
|---|---|
| ✅ **In place** | Expected in this zone and found here |
| ❌ **Missing** | Expected in this zone, not found in any zone |
| ⚠️ **Misplaced** | Expected in this zone, found in another zone |
| ➕ **Unexpected** | Found here, but not on the list for this zone |

The results, alerts and a lap report are sent over **MQTT** to a phone dashboard in real time.

**Possible uses:** libraries (books and laptops back on the right shelf), hospitals (equipment in the right room), warehouses (stock in its zone) and construction sites (tools accounted for at the end of the day).

## Features

- **Line following** with a 3-channel IR sensor and a **PD controller**, tuned live with sliders
- **Mecanum-wheel kinematics** (forward, sideways, rotation)
- **Zone detection** from tape markers, with flicker tolerance and a cooldown
- **On-device AI**: YOLO11n (80 COCO classes; 6 used in the demo), size filter and a second look if something is missing
- **Layout check** and **lap report** (in place / missing / misplaced / unexpected)
- **Patrol web page** (Flask, port 8080): live video, controls, tuning, layout editor, scan history
- **Phone dashboard** over MQTT/WebSocket: status, alerts with sound and vibration, lap history, layout editor
- **Battery monitor** with a low-battery alert
- **Live map** of the robot's estimated position on the loop
- **Self-healing camera**: the camera is reopened automatically if it stops sending frames

## Hardware

| Part | Use |
|---|---|
| Freenove 4WD Smart Car Kit for Raspberry Pi (mecanum) | Chassis, 4 motors, connection board (V1, PCB v2) |
| Raspberry Pi 4 Model B | Runs everything: control, AI, web server, MQTT broker |
| PCA9685 (on the board) | 12-bit PWM for the motors and servos |
| OV5647 camera on a pan-tilt head | Pictures for object detection, live video |
| 3-channel IR line sensor (GPIO 14, 15, 23) | Follows the black tape (**Load Switch must be ON**) |
| ADC (ADS7830, I²C) | Battery voltage |
| 2 × 18650 Li-ion cells | Power |
| Ultrasonic sensor (GPIO 27/22) | Tested for obstacle stop, **disabled**: it disturbed the camera |

## System architecture

```
 ┌───────────────────────────┐        ┌──────────────────┐        ┌────────────────────────┐
 │ Robot (Raspberry Pi 4)    │  data  │  MQTT broker     │  data  │  Phone dashboard       │
 │  patrol_web.py            │ ─────▶ │  Mosquitto       │ ─────▶ │  static/dashboard.html │
 │  sensors_service.py       │ ◀───── │  :1883 / ws:9001 │ ◀───── │  (MQTT.js)             │
 │  Flask patrol page :8080  │  cmds  └──────────────────┘  cmds  └────────────────────────┘
 └───────────────────────────┘
```

- `patrol_web.py`: main program (motors, line following, zones, camera, YOLO, layout check, Flask, MQTT)
- `sensors_service.py`: separate process for the battery monitor and the live-map position
- Mosquitto runs on the robot; the phone connects over WebSocket on port 9001

## Repository structure

```
room-audit-robot/
└── robot/
    ├── patrol_web.py        # main program
    ├── sensors_service.py   # battery monitor + live map (separate process)
    ├── start_robot.sh       # starts both programs
    ├── camera.yaml          # libcamera settings (more buffers, longer timeout)
    ├── layout.json          # expected layout (which object belongs in which zone)
    ├── static/
    │   ├── dashboard.html   # phone dashboard
    │   ├── extras.js        # battery, obstacle and live-map cards for the dashboard
    │   └── mqtt.min.js      # MQTT.js client
    ├── line_follow.py       # stand-alone line-following test
    ├── detect_once.py       # single-picture YOLO test
    ├── drive_detect.py      # manual driving + live detection
    ├── stop.py              # emergency: stop all motors
    └── experiments/         # earlier versions and obstacle-stop experiments
```

Scan pictures (`robot/scans/`) and model files (`*.pt`) are not in the repository (`.gitignore`).

## Installation

Tested on Raspberry Pi OS 64-bit (Debian Trixie), Python 3.13.

1. **Freenove library.** Clone the [Freenove kit repository](https://github.com/Freenove/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi) to `~/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi`, enable I²C and the camera, and run its setup.

2. **Python environment**
   ```bash
   python3 -m venv --system-site-packages ~/robot-env
   source ~/robot-env/bin/activate
   mkdir -p ~/pip-tmp
   # /tmp is in RAM on the Pi, so give pip a folder on the SD card
   TMPDIR=~/pip-tmp pip install --no-cache-dir torch==2.6.0 torchvision==0.21.0 --index-url https://download.pytorch.org/whl/cpu
   TMPDIR=~/pip-tmp pip install --no-cache-dir ultralytics flask paho-mqtt
   ```
   > Newer PyTorch versions crash on the Pi 4 with `Illegal instruction`; use 2.6.0.

3. **MQTT broker**
   ```bash
   sudo apt install mosquitto mosquitto-clients
   sudo tee /etc/mosquitto/conf.d/robot.conf <<'EOF'
   listener 1883
   listener 9001
   protocol websockets
   allow_anonymous true
   EOF
   sudo systemctl restart mosquitto
   ```

4. **Get the code**
   ```bash
   git clone https://github.com/shahriarprottoy/room-audit-robot.git ~/room-audit-robot
   chmod +x ~/room-audit-robot/robot/start_robot.sh
   ```

## Running

```bash
tmux new -s robot
cd ~/room-audit-robot/robot && ./start_robot.sh
```

Then open:

- **Patrol page:** `http://<robot-ip>:8080`
- **Phone dashboard:** `http://<robot-ip>:8080/dashboard` (add it to the home screen)

Place the robot on the line before Zone A, set the expected layout and press **Start**.

| Action | How |
|---|---|
| Pause / resume | Button or `P` |
| Emergency stop | Button or `Esc`; physically: Load Switch off |
| Manual scan | Button or `Space` |
| Reconnect after a dropped connection | `tmux attach -t robot` |
| Quit | `Ctrl+C` |

## MQTT topics

| Topic | Direction | Content |
|---|---|---|
| `robot/status` | robot → phone | state, lap, next zone, message (retained) |
| `robot/scan` | robot → phone | objects found in a zone, pictures, check |
| `robot/lap` | robot → phone | full lap report |
| `robot/alert` | robot → phone | missing / misplaced object |
| `robot/layout` | robot → phone | current expected layout (retained) |
| `robot/battery` | robot → phone | voltage, percent, low flag (retained) |
| `robot/position` | robot → phone | live-map state and progress |
| `robot/online` | broker → phone | `true` / `false` (last will) |
| `robot/cmd` | phone → robot | `start`, `pause`, `stop`, `scan`, `reset` |
| `robot/layout/set` | phone → robot | new expected layout |

## Main settings (top of `patrol_web.py`)

| Setting | Value | Meaning |
|---|---|---|
| `BASE_DUTY`, `KP_DUTY`, `KD_DUTY` | 13, 4.75, 0.9 | Speed and PD gains (tunable live) |
| `DIRECTION` | -1 | Motors are wired reversed |
| `ZONES` | ZONE-A, ZONE-B | Zones in driving order |
| `CP_MIN_BLACK` / `CP_GAP` / `CP_COOLDOWN` | 0.1 s / 0.15 s / 3 s | Marker detection rules |
| `PAN_ANGLES` | 65, 90, 115 | Camera angles in a scan |
| `CONF` / `MIN_BOX_H` | 0.4 / 0.15 | YOLO confidence, minimum object height (15 % of the picture) |
| `OBJECTS` | bottle, cup, sports ball, book, vase, teddy bear | Detected classes (any of the 80 COCO classes can be added) |

## Troubleshooting

| Problem | Fix |
|---|---|
| `ModuleNotFoundError: cv2` | Activate the environment: `source ~/robot-env/bin/activate` (or use `start_robot.sh`) |
| Line sensor always `000` | Turn the **Load Switch** on |
| Robot drives backwards | `DIRECTION = -1` |
| Camera freezes ("frontend has timed out") | The program reopens the camera automatically; check the camera ribbon cable |
| Page not reachable | Check the robot's IP on the hotspot; the program must be running |

## Known limitations and lessons learned

- **Obstacle stop:** the ultrasonic sensor (and, later, camera-based obstacle detection) made the camera stop sending frames. This was found by switching parts off one at a time; the feature is disabled. The code is kept in `experiments/`.
- The live-map position is estimated from driving time, not measured.
- The camera occasionally drops out; the automatic reopen keeps the patrol running.

## References

- Taheri, H., Qiao, B. & Ghaeminezhad, N. (2015). *Kinematic Model of a Four Mecanum Wheeled Mobile Robot.* IJCA 113(3). https://doi.org/10.5120/19804-1586
- NXP Semiconductors (2015). *PCA9685 datasheet*, rev. 4
- Freenove: [4WD Smart Car Kit for Raspberry Pi](https://github.com/Freenove/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi)
- Ultralytics: [YOLO11](https://docs.ultralytics.com/models/yolo11/) · [Eclipse Mosquitto](https://mosquitto.org/) · [MQTT.js](https://github.com/mqttjs/MQTT.js) · [Flask](https://flask.palletsprojects.com/)

---

*Student project for Savonia University of Applied Sciences. Teachers: Janne and Teemu.*
