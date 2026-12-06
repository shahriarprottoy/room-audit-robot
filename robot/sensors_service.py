"""Sensor service for the Room Audit Robot (runs as its own process).
Reads the ultrasonic sensor and the battery, and publishes over MQTT:
  robot/obstacle  {"blocked": bool, "distance": cm}   ~5 times a second
  robot/battery   {"voltage": V, "percent": %, "low": bool}   every 15 s (retained)
  robot/position  live-map position, worked out from robot/status   2 times a second
Obstacle stop without touching patrol_web.py: when something is in front while the
robot patrols, this sends the normal "pause" command; when the path is clear it sends
"pause" again, which resumes. Run it next to patrol_web.py (see start_robot.sh)."""
import json, os, sys, time, threading
import paho.mqtt.client as mqtt

sys.path.append("/home/shahriar/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi/Code/Server")

STOP_CM, CLEAR_CM = 20.0, 30.0     # stop below 20 cm, clear again above 30 cm
MIN_VALID_CM = 4.0                 # readings below this are sensor errors
NEED_CLOSE = 3                     # close readings in a row before stopping
SETTLE_AFTER_SCAN = 1.5            # head needs this long to come back level (s)
BATT_FULL, BATT_EMPTY, BATT_LOW = 8.4, 6.4, 6.9
SEGMENT_GUESS = 8.0                # live map: seconds between zones before it has learned
TOPIC = "robot"

# what the robot is doing, worked out from robot/status (published by patrol_web.py)
robot_state = {"state": "idle", "changed": time.time()}   # idle | driving | blocked | scanning
pos = {"zones": ["ZONE-A", "ZONE-B"], "next": "ZONE-A", "zone": None,
       "drive_start": None, "driven": 0.0, "learned": {}}
obstacle_now = {"blocked": False, "we_paused": False}
raw = {"state": "idle", "lap": 1}

def set_state(st):
    if st != robot_state["state"]:
        robot_state["state"], robot_state["changed"] = st, time.time()

def driven_now():
    d = pos["driven"]
    if pos["drive_start"] is not None:
        d += time.time() - pos["drive_start"]
    return d

def on_status(d):
    st, nz, msg = d.get("state", "idle"), d.get("next_zone", pos["next"]), d.get("message", "")
    raw["state"], raw["lap"] = st, d.get("lap", raw["lap"])
    if st == "scanning":
        if robot_state["state"] != "scanning":                    # just arrived
            if pos["drive_start"] is not None:
                pos["driven"] += time.time() - pos["drive_start"]; pos["drive_start"] = None
            if msg.startswith("Scanning " + nz):                   # a zone (not manual) scan
                if pos["driven"] > 1.0:
                    pos["learned"][nz] = pos["driven"]
                pos["zone"] = nz
            else:
                pos["zone"] = None
        set_state("scanning")
    elif st == "running":
        if robot_state["state"] == "scanning" and pos["zone"]:     # left a zone
            pos["driven"], pos["zone"] = 0.0, None
        if pos["drive_start"] is None:
            pos["drive_start"] = time.time()
        set_state("driving")
    else:
        if pos["drive_start"] is not None:
            pos["driven"] += time.time() - pos["drive_start"]; pos["drive_start"] = None
        set_state("idle")
    pos["next"] = nz

def on_connect(c, u, f, rc, p=None):
    c.subscribe(f"{TOPIC}/status")
    c.subscribe(f"{TOPIC}/layout")
    pub("obstacle", {"blocked": False, "distance": None}, True)   # clear old retained alert

def on_message(c, u, msg):
    try:
        d = json.loads(msg.payload)
    except Exception:
        return
    if msg.topic.endswith("/layout") and d.get("zones"):
        pos["zones"] = d["zones"]
    elif msg.topic.endswith("/status"):
        on_status(d)

def position_loop():
    while True:
        z, nz = pos["zones"], pos["next"]
        i = z.index(nz) if nz in z else 0
        st = robot_state["state"]
        if obstacle_now["we_paused"] or (st == "driving" and obstacle_now["blocked"]):
            st = "blocked"
        prog = min(0.95, driven_now() / pos["learned"].get(nz, SEGMENT_GUESS))
        pub("position", {"zones": z, "state": st, "from": z[i - 1], "to": nz,
                         "zone": pos["zone"] if st == "scanning" else None, "progress": round(prog, 3)})
        time.sleep(0.5)

cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="robot-sensors")
cli.on_connect, cli.on_message = on_connect, on_message
cli.will_set(f"{TOPIC}/obstacle", json.dumps({"blocked": False, "distance": None}), retain=True)
cli.connect("localhost", 1883, keepalive=30)
cli.loop_start()

def pub(sub, data, retain=False):
    cli.publish(f"{TOPIC}/{sub}", json.dumps(data), retain=retain)

def watching():
    """Only look for obstacles while the robot is driving with the head straight."""
    if obstacle_now["we_paused"]:
        return True
    return robot_state["state"] == "driving" and time.time() - robot_state["changed"] > SETTLE_AFTER_SCAN

def now_str():
    return time.strftime("%Y-%m-%d %H:%M:%S")

def obstacle_changed(blocked, dist):
    if blocked and raw["state"] == "running":
        cli.publish(f"{TOPIC}/cmd", "pause")                       # same as the Pause button
        obstacle_now["we_paused"] = True
        text = f"Obstacle on the line ({dist:.0f} cm) - robot waiting"
        pub("alert", {"time": now_str(), "lap": raw["lap"], "text": text})
    elif not blocked and obstacle_now["we_paused"]:
        obstacle_now["we_paused"] = False
        if raw["state"] == "paused":                                # still our pause: resume
            cli.publish(f"{TOPIC}/cmd", "pause")

class SimpleSonar:
    """One ping at a time with lgpio (no background thread, pins released when closed)."""
    TRIG, ECHO = 27, 22
    def __init__(self):
        import lgpio
        self.lg = lgpio
        self.h = lgpio.gpiochip_open(0)
        lgpio.gpio_claim_output(self.h, self.TRIG, 0)
        lgpio.gpio_claim_input(self.h, self.ECHO)
    def get_distance(self):
        lg, h = self.lg, self.h
        lg.gpio_write(h, self.TRIG, 1); time.sleep(0.00001); lg.gpio_write(h, self.TRIG, 0)
        t0 = time.perf_counter()
        while lg.gpio_read(h, self.ECHO) == 0:
            if time.perf_counter() - t0 > 0.02: return None
        start = time.perf_counter()
        while lg.gpio_read(h, self.ECHO) == 1:
            if time.perf_counter() - start > 0.03: return None
        return round((time.perf_counter() - start) * 17150, 1)     # cm
    def close(self):
        for p in (self.TRIG, self.ECHO):
            try: self.lg.gpio_free(self.h, p)
            except Exception: pass
        self.lg.gpiochip_close(self.h)

def obstacle_loop():
    """The ultrasonic sensor is only switched on while the robot drives.
    While it is on, gpiozero sends pings all the time - during scans that
    disturbed the camera ("Camera frontend has timed out"), so it is closed then."""
    sensor, blocked, close, last_idle_pub = None, False, 0, 0.0
    while True:
        if not watching():
            if sensor is not None:
                try: sensor.close()
                except Exception: pass
                sensor = None
                print("ultrasonic off", flush=True)
            if blocked:
                blocked = False; obstacle_now["blocked"] = False
            close = 0
            if time.time() - last_idle_pub > 1.0:
                pub("obstacle", {"blocked": False, "distance": None})
                last_idle_pub = time.time()
            time.sleep(0.1)
            continue
        if sensor is None:
            sensor = SimpleSonar()
            print("ultrasonic on", flush=True)
            time.sleep(0.3)
        vals = []
        for _ in range(3):
            try:
                d = sensor.get_distance()
                if d is not None and d >= MIN_VALID_CM:
                    vals.append(d)
            except Exception:
                pass
            time.sleep(0.06)
        dist = sorted(vals)[len(vals) // 2] if vals else None
        if dist is None:
            new = blocked
        else:
            close = close + 1 if dist < STOP_CM else 0
            new = True if close >= NEED_CLOSE else (False if dist > CLEAR_CM else blocked)
        if new != blocked:
            print(("OBSTACLE at %.0f cm" % dist) if new else "path clear", flush=True)
            obstacle_changed(new, dist or 0)
        blocked = new
        obstacle_now["blocked"] = blocked
        if blocked and pos["drive_start"] is not None:             # waiting does not count as driving
            pos["driven"] += time.time() - pos["drive_start"]; pos["drive_start"] = None
        elif not blocked and robot_state["state"] == "driving" and pos["drive_start"] is None:
            pos["drive_start"] = time.time()
        pub("obstacle", {"blocked": blocked, "distance": None if dist is None else round(dist, 1)})
        time.sleep(0.1)

def battery_loop():
    from adc import ADC
    adc = ADC()
    scale = 3 if getattr(adc, "pcb_version", 1) == 1 else 2
    samples, low = [], False
    time.sleep(5)
    while True:
        if robot_state["state"] != "scanning":
            try:
                v = adc.read_adc(2) * scale
                samples = (samples + [v])[-4:]
                avg = sum(samples) / len(samples)
                pct = max(0, min(100, round((avg - BATT_EMPTY) / (BATT_FULL - BATT_EMPTY) * 100)))
                if not low and avg < BATT_LOW: low = True
                elif low and avg > BATT_LOW + 0.2: low = False
                pub("battery", {"voltage": round(avg, 2), "percent": pct, "low": low}, True)
            except Exception as e:
                print("battery read failed:", e, flush=True)
        time.sleep(15)

if __name__ == "__main__":
    off = os.environ.get("SENSORS_OFF", "").lower()     # e.g. SENSORS_OFF=ultrasonic
    if "battery" not in off:
        threading.Thread(target=battery_loop, daemon=True).start()
    threading.Thread(target=position_loop, daemon=True).start()
    print("sensor service running, switched off:", off or "nothing", flush=True)
    if "ultrasonic" not in off:
        obstacle_loop()
    else:
        while True:
            time.sleep(1)
