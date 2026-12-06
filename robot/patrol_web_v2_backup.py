import os, re, sys, json, time, threading, datetime, subprocess, logging
import cv2
import torch
torch.set_num_threads(2)                     # leave CPU for driving and video
from flask import Flask, Response, jsonify, send_from_directory, request
import paho.mqtt.client as mqtt
from picamera2 import Picamera2
from ultralytics import YOLO

sys.path.append("/home/shahriar/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi/Code/Server")
from motor import Ordinary_Car
from infrared import Infrared
from servo import Servo
from buzzer import Buzzer

# ================= Motion settings (duty cycle in %) =================
# 100 % duty = 4095 counts on the PCA9685 (12-bit PWM)
BASE_DUTY = 13.0 # forward duty when centred on the line
KP_DUTY = 4.75 # steering duty per unit of line error
KD_DUTY = 0.9 # damping duty per (error unit / second)
SLOWDOWN = 0.1 # reduce forward duty by 10 % per error unit
MAX_DUTY  = 53.7      # max duty for any wheel
RAMP_DUTY = 100.0 # max duty change per loop (10 ms); 100 = no ramp
PWM_MAX   = 4095      # PCA9685 12-bit resolution
DIRECTION = -1        # motors on this car are wired reversed
CORNER_SIDE = "left"  # corner direction on the loop (used when line is lost)
LOST_TIMEOUT = 3.0    # pause if the line is not found for this long (s)
ERROR = {4: -2, 6: -1, 2: 0, 3: 1, 1: 2}   # sensor value -> line error

# ================= Zones / checkpoint markers =================
ZONES = ["ZONE-A", "ZONE-B"]   # in the order the robot reaches them
CP_MIN_BLACK = 0.1 # all-black must last this long (s) to count as a marker
CP_COOLDOWN  = 3.0    # ignore markers for this long after one (s)
CP_GAP       = 0.15   # short non-black flickers inside a marker are ignored (s)
CLEAR_TIME   = 1.5    # max time to drive straight off a marker (s)
STOP_SETTLE  = 1.5    # wait after stopping at a zone before scanning (s)
POST_ZONE_STRAIGHT = 2.0  # after a zone: if the line is lost, go straight (don't spin) for this long (s)
STOP_AFTER_LAP = True # pause after a full lap and show the lap report

# Objects the robot can check (name -> YOLO class id)
OBJECTS = {"bottle": 39, "sports ball": 32, "cup": 41, "book": 73, "vase": 75, "teddy bear": 77}
DEFAULT_LAYOUT = {"ZONE-A": ["bottle"], "ZONE-B": ["cup"]}

# ================= Scan settings =================
PAN_ANGLES = [65, 90, 115]     # camera pan: left, centre, right
PAN_STEP    = 2      # degrees per servo step (smaller = smoother)
PAN_DELAY   = 0.03   # seconds between servo steps
SCAN_SETTLE = 1.0    # wait at each angle before taking the photo (s)
TILT_ANGLE = 90
CONF = 0.4
MIN_BOX_H = 0.15 # ignore objects smaller than this fraction of the image height (far away)
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
SCAN_DIR = os.path.join(BASE_DIR, "scans")
LAYOUT_FILE = os.path.join(BASE_DIR, "layout.json")
PORT = 8080
MQTT_HOST = "localhost"   # broker runs on the Pi itself
MQTT_PORT = 1883
TOPIC = "robot"

# ================= Extras: obstacle stop, battery, live map =================
OBSTACLE_STOP = True   # stop when sensors_service.py reports something in front
OBSTACLE_TIMEOUT = 2.0 # ignore obstacle reports older than this (s)
SEGMENT_GUESS = 8.0    # live map: seconds between zones until it has learned
# =====================================================================

car, ir, servo, buzzer = Ordinary_Car(), Infrared(), Servo(), Buzzer()
picam2 = Picamera2()
picam2.configure(picam2.create_video_configuration(main={"size": (640, 480), "format": "RGB888"}))
picam2.start()
model = YOLO("yolo11n.pt")
model(picam2.capture_array(), verbose=False)  # warm-up

# ---------------- MQTT ----------------
def on_connect(client, userdata, flags, reason_code, properties=None):
    if reason_code == 0:
        print("MQTT connected")
        client.subscribe(f"{TOPIC}/cmd")
        client.subscribe(f"{TOPIC}/layout/set")
        client.subscribe(f"{TOPIC}/obstacle")
        client.publish(f"{TOPIC}/online", "true", retain=True)
    else:
        print("MQTT connect failed:", reason_code)

def on_message(client, userdata, msg):
    text = msg.payload.decode(errors="ignore").strip()
    if msg.topic == f"{TOPIC}/obstacle":
        try:
            d = json.loads(text)
            obstacle.update(blocked=bool(d.get("blocked")), distance=d.get("distance"), t=time.time())
        except Exception:
            pass
        return
    if msg.topic == f"{TOPIC}/layout/set":
        try:
            apply_layout(json.loads(text))
            print("Layout updated over MQTT")
        except Exception as e:
            print("Bad layout message:", e)
        return
    c = text.lower()
    print("MQTT command:", c)
    handle_command(c)

obstacle = {"blocked": False, "distance": None, "t": 0.0}

def obstacle_blocked():
    return (OBSTACLE_STOP and obstacle["blocked"]
            and time.time() - obstacle["t"] < OBSTACLE_TIMEOUT)

mqttc = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="room-audit-robot")
mqttc.on_connect = on_connect
mqttc.on_message = on_message
mqttc.will_set(f"{TOPIC}/online", "false", retain=True)   # broker sends this if the robot dies
try:
    mqttc.connect(MQTT_HOST, MQTT_PORT, keepalive=30)
    mqttc.loop_start()
except Exception as e:
    print("MQTT not available (robot keeps working without it):", e)

def publish(sub, data, retain=False):
    try:
        mqttc.publish(f"{TOPIC}/{sub}", json.dumps(data, ensure_ascii=False), qos=1, retain=retain)
    except Exception as e:
        print("MQTT publish error:", e)

def now_str():
    return datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")

def publish_status():
    publish("status", {"time": now_str(), "state": state, "lap": lap,
                       "next_zone": ZONES[next_zone_idx], "message": message}, retain=True)

def publish_layout():
    publish("layout", {"zones": ZONES, "objects": list(OBJECTS), "layout": layout}, retain=True)

def apply_layout(data):
    global layout
    layout = {z: [o for o in data.get(z, []) if o in OBJECTS] for z in ZONES}
    with open(LAYOUT_FILE, "w") as f:
        json.dump(layout, f, indent=2)
    print("Layout saved:", layout)
    publish_layout()

def status_loop():
    publish_layout()
    last = None
    while True:
        cur = (state, lap, next_zone_idx, message)
        if cur != last:
            publish_status()
            last = cur
        time.sleep(1)

def position_loop():
    """Live map position (robot/position) + keep the head straight outside scans."""
    last_head = 0.0
    while True:
        i = next_zone_idx
        frm, to = ZONES[i - 1], ZONES[i]
        if state == "scanning":
            st = "scanning"
        elif state == "running":
            st = "blocked" if obstacle_blocked() else "driving"
        else:
            st = "idle"
        prog = min(0.95, seg_drive / learned.get(i, SEGMENT_GUESS))
        publish("position", {"zones": ZONES, "state": st, "from": frm, "to": to,
                             "zone": scan_zone if st == "scanning" else None,
                             "progress": round(prog, 3)})
        if state != "scanning" and current_pan == 90 and time.time() - last_head > 3:
            try:
                servo.set_servo_pwm('0', 90); servo.set_servo_pwm('1', TILT_ANGLE)
            except Exception as e:
                print("head level:", e)
            last_head = time.time()
        time.sleep(0.5)

def load_layout():
    try:
        with open(LAYOUT_FILE) as f:
            data = json.load(f)
    except Exception:
        data = DEFAULT_LAYOUT
    return {z: [o for o in data.get(z, []) if o in OBJECTS] for z in ZONES}

layout = load_layout()
state = "idle"            # idle | running | paused | scanning
message = "Ready. Place the robot just before ZONE-A, then press Start."
scan_requested = False
scans = []
next_zone_idx = 0
lap = 1
lap_results = {}          # zone -> {object: confidence} for the current lap
lap_report = []
last_black = 0.0
frame_lock = threading.Lock()
latest_frame = None
frame_time = 0.0
# live map
scan_zone = None          # zone being scanned (None = manual scan)
seg_drive = 0.0           # seconds driven since the last zone
learned = {}              # zone index -> seconds needed to reach it
_last_duty = (0.0, 0.0, 0.0, 0.0)

# ---------------- Mecanum drive ----------------
def duty_to_pwm(d):
    """Duty cycle in % (-100..100) -> PCA9685 counts (-4095..4095)."""
    return int(round(d / 100.0 * PWM_MAX))

def mecanum_drive(vy, vx, w):
    """Mecanum inverse kinematics (same form as Freenove car.py).
    vy = forward duty %, vx = sideways duty % (+ = right),
    w  = rotation duty % (+ = counter-clockwise / left)."""
    global _last_duty
    fl = vy + vx - w
    bl = vy - vx - w
    fr = vy - vx + w
    br = vy + vx + w
    peak = max(abs(fl), abs(bl), abs(fr), abs(br))
    if peak > MAX_DUTY:
        k = MAX_DUTY / peak
        fl, bl, fr, br = fl * k, bl * k, fr * k, br * k
    target = (fl, bl, fr, br)
    if (vy or vx or w) and obstacle_blocked():
        vy = vx = w = 0                  # something in front: don't move
    if vy == 0 and vx == 0 and w == 0:
        _last_duty = (0.0, 0.0, 0.0, 0.0)
    else:
        _last_duty = tuple(p + max(-RAMP_DUTY, min(RAMP_DUTY, t - p))
                           for p, t in zip(_last_duty, target))
    car.set_motor_model(*(duty_to_pwm(x) * DIRECTION for x in _last_duty))

def stop_motors():
    mecanum_drive(0.0, 0.0, 0.0)

current_pan = 90

def smooth_pan(target):
    """Turn the camera head slowly to the target angle (less shaking)."""
    global current_pan
    target = int(target)
    while current_pan != target:
        step = max(-PAN_STEP, min(PAN_STEP, target - current_pan))
        current_pan += step
        servo.set_servo_pwm('0', current_pan)
        time.sleep(PAN_DELAY)

def beep(t=0.12):
    try:
        buzzer.set_state(True); time.sleep(t); buzzer.set_state(False)
    except Exception:
        pass

# ---------------- Camera thread ----------------
def camera_loop():
    global latest_frame, frame_time
    use_wait = True
    while True:
        try:
            f = picam2.capture_array(wait=3.0) if use_wait else picam2.capture_array()
        except TypeError:
            use_wait = False             # older Picamera2 without a timeout
            continue
        except Exception as e:
            print("camera: no frame for 3 s (", e, ") - restarting the camera", flush=True)
            try:
                picam2.stop(); time.sleep(0.5); picam2.start()
            except Exception as e2:
                print("camera restart failed:", e2, flush=True)
                time.sleep(2)
            continue
        with frame_lock:
            latest_frame = f
            frame_time = time.time()

def get_frame():
    with frame_lock:
        return None if latest_frame is None else latest_frame.copy()

# ---------------- Scan + compare ----------------
def check_zone(zone, found):
    expected = layout.get(zone, [])
    return {
        "expected": expected,
        "ok": [o for o in expected if o in found],
        "missing": [o for o in expected if o not in found],
        "unexpected": [o for o in found if o not in expected],
    }

def do_scan(zone=None):
    global message
    message = f"Scanning {zone or 'here'}..."
    beep()
    stamp = datetime.datetime.now().strftime("%H%M%S")
    found, images = {}, []
    servo.set_servo_pwm('1', TILT_ANGLE)
    for i, angle in enumerate(PAN_ANGLES):
        smooth_pan(angle)
        time.sleep(SCAN_SETTLE)            # let the head stop moving
        frame = get_frame()
        if frame is None:
            continue
        r = model(frame, imgsz=640, conf=CONF, classes=list(OBJECTS.values()), verbose=False)[0]
        h_img = frame.shape[0]
        for b in r.boxes:
            name, conf = model.names[int(b.cls)], float(b.conf)
            x1, y1, x2, y2 = b.xyxy[0].tolist()
            size = (y2 - y1) / h_img
            if size < MIN_BOX_H:
                print(f"  ignored far {name} (height {size:.2f} of image)")
                continue
            found[name] = max(found.get(name, 0.0), conf)
        fname = f"scan_{stamp}_{zone or 'manual'}_{angle}.jpg"
        cv2.imwrite(os.path.join(SCAN_DIR, fname), r.plot())
        images.append(fname)
    smooth_pan(90)
    result = {
        "number": len(scans) + 1,
        "time": datetime.datetime.now().strftime("%H:%M:%S"),
        "zone": zone or "manual",
        "found": {k: round(v, 2) for k, v in found.items()},
        "images": images,
        "check": None,
    }
    if zone:
        result["check"] = check_zone(zone, found)
        lap_results[zone] = dict(found)
    scans.append(result)
    publish("scan", dict(result, time=now_str()))
    summary = ", ".join(f"{k} {v:.0%}" for k, v in found.items()) or "nothing"
    message = f"{result['zone']}: {summary}"
    print(f"[Scan {result['number']}] {message}  check={result['check']}")
    return result

def finish_lap():
    """Compare the whole lap with the expected layout (finds misplaced objects)."""
    report = []
    found_in = {}
    for z, f in lap_results.items():
        for o in f:
            found_in.setdefault(o, []).append(z)
    for z in ZONES:
        if z not in lap_results:
            report.append(f"⏭️ {z}: not scanned")
            continue
        exp, f = layout.get(z, []), lap_results[z]
        for o in exp:
            if o in f:
                report.append(f"✅ {z}: {o} in place")
            else:
                elsewhere = [zz for zz in found_in.get(o, []) if zz != z]
                if elsewhere:
                    report.append(f"⚠️ {z}: {o} MISPLACED - found in {', '.join(elsewhere)}")
                else:
                    report.append(f"❌ {z}: {o} MISSING")
        for o in f:
            if o not in exp and not any(o in layout.get(zz, []) for zz in ZONES):
                report.append(f"➕ {z}: unexpected {o}")
    if not report:
        report.append("No objects expected in the layout.")
    return report

# ---------------- Control thread (driving + markers + scanning) ----------------
def control_loop():
    global state, message, scan_requested, next_zone_idx, lap, lap_report, last_black
    global scan_zone, seg_drive
    err = last_err = rate = 0.0
    last_change = time.time()
    last_side = CORNER_SIDE
    lost_since = None
    black_since = None
    last_seen7 = 0.0
    straight_until = 0.0
    last_cp = 0.0
    stopped = True
    was_blocked = False
    prev_now = time.time()

    def reset_pd():
        nonlocal err, last_err, rate, last_change, lost_since
        err = last_err = rate = 0.0
        last_change = time.time()
        lost_since = None

    while True:
        now = time.time()
        loop_dt = min(now - prev_now, 0.1)
        prev_now = now

        # ----- manual scan (button) -----
        if scan_requested and state in ("running", "paused", "idle"):
            resume = (state == "running")
            stop_motors(); stopped = True
            state = "scanning"
            time.sleep(0.3)
            do_scan(None)
            scan_requested = False
            state = "running" if resume else "paused"
            reset_pd()
            continue

        if state != "running":
            if not stopped:
                stop_motors(); stopped = True
            black_since = None
            time.sleep(0.05)
            continue
        stopped = False

        v = ir.read_all_infrared()

        # ----- checkpoint marker detection -----
        if v == 7:
            if black_since is None:
                black_since = now
            last_seen7 = now
        elif black_since is not None and now - last_seen7 > CP_GAP:
            last_black = last_seen7 - black_since          # marker/corner finished
            black_since = None
        if black_since is not None and v == 7:
            if now - black_since >= CP_MIN_BLACK and now - last_cp > CP_COOLDOWN:
                last_black = now - black_since
                black_since = None
                zone = ZONES[next_zone_idx]
                if seg_drive > 1.0:
                    learned[next_zone_idx] = seg_drive      # live map learns the time
                scan_zone = zone
                stop_motors(); stopped = True
                state = "scanning"
                time.sleep(STOP_SETTLE)            # robot fully still before scanning
                res = do_scan(zone)
                if res["check"] and res["check"]["missing"]:
                    print("  expected object missing - rescanning once")
                    do_scan(zone)
                    for k, c in res["found"].items():          # keep results from both scans
                        lap_results[zone][k] = max(lap_results[zone].get(k, 0.0), c)
                lap_done = (next_zone_idx == len(ZONES) - 1)
                next_zone_idx = (next_zone_idx + 1) % len(ZONES)
                # drive off the marker
                state = "running"
                t0 = time.time()
                while time.time() - t0 < CLEAR_TIME:          # straight until off the marker
                    mecanum_drive(BASE_DUTY, 0.0, 0.0)
                    if ir.read_all_infrared() != 7 and time.time() - t0 > 0.3:
                        break
                    time.sleep(0.01)
                last_cp = time.time()
                scan_zone, seg_drive = None, 0.0
                straight_until = time.time() + POST_ZONE_STRAIGHT
                reset_pd()
                if lap_done:
                    lap_report = finish_lap()
                    publish("lap", {"time": now_str(), "lap": lap, "report": lap_report,
                                    "results": {z: f for z, f in lap_results.items()}})
                    for line in lap_report:
                        if not line.startswith("✅"):
                            publish("alert", {"time": now_str(), "lap": lap, "text": line})
                    print(f"===== Lap {lap} report =====")
                    for line in lap_report:
                        print("  " + line)
                    message = f"Lap {lap} complete - see the lap report"
                    lap_results.clear()
                    lap += 1
                    if STOP_AFTER_LAP:
                        stop_motors(); stopped = True
                        state = "paused"
                continue

        # ----- PD line following -----
        if v in ERROR:
            err = ERROR[v]; lost_since = None
            if err < 0: last_side = "left"
            elif err > 0: last_side = "right"
        elif v in (5, 7):
            pass
        else:
            if lost_since is None:
                lost_since = now
            if now - lost_since > LOST_TIMEOUT:
                stop_motors(); stopped = True
                state = "paused"
                message = "Line lost - paused. Put it back on the line and press Resume."
                continue
            if now < straight_until:
                mecanum_drive(BASE_DUTY, 0.0, 0.0)   # just after a zone: keep going straight
                time.sleep(0.01)
                continue
            err = -3 if last_side == "left" else 3

        if err != last_err:
            dt = max(now - last_change, 0.15)
            rate = max(-6.0, min(6.0, (err - last_err) / dt))
            last_err, last_change = err, now
        elif now - last_change > 0.3:
            rate = 0.0

        if obstacle_blocked():
            if not was_blocked:
                was_blocked = True
                stop_motors()
                d = obstacle["distance"]
                message = f"Obstacle ahead ({d:.0f} cm) - waiting" if d else "Obstacle ahead - waiting"
                publish("alert", {"time": now_str(), "lap": lap, "text": "🚧 " + message})
                print(message, flush=True)
                beep(0.3)
            time.sleep(0.05)
            continue
        if was_blocked:
            was_blocked = False
            message = "Path clear - patrolling"
            reset_pd()
        seg_drive += loop_dt

        steer = KP_DUTY * err + KD_DUTY * rate
        base = BASE_DUTY * max(0.0, 1.0 - SLOWDOWN * abs(err))
        mecanum_drive(base, 0.0, -steer)
        time.sleep(0.01)

# ---------------- Web page ----------------
app = Flask(__name__)

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>Room Audit Robot</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
 body{background:#111;color:#eee;font-family:sans-serif;margin:0;padding:12px;text-align:center}
 img.video{max-width:95%;border:2px solid #444;border-radius:8px}
 .btns button{font-size:16px;padding:11px 16px;margin:5px;border:none;border-radius:10px;color:#fff;cursor:pointer}
 .start{background:#2a9d4b}.scan{background:#2d6cdf}.pause{background:#d08b16}.stop{background:#d33}.grey{background:#555}
 #status{font-size:17px;margin:8px}
 .panel{background:#1d1d1d;border-radius:10px;max-width:900px;margin:12px auto;padding:10px}
 .scanbox{background:#1d1d1d;border-radius:10px;margin:10px auto;padding:8px;max-width:900px;text-align:left}
 .scanbox img{width:32%;margin:0.5%;border-radius:6px}
 table{margin:auto;border-collapse:collapse} td,th{padding:6px 10px;border-bottom:1px solid #333}
 .ok{color:#4cd964}.bad{color:#ff5a52}.warn{color:#ffcc00}
 #report{text-align:left;display:inline-block;font-size:16px;line-height:1.7}
</style></head><body>
<h2>Room Audit Robot</h2>
<img class="video" src="/video">
<div id="status">...</div>
<div class="btns">
 <button class="start" onclick="cmd('start')">&#9654; Start</button>
 <button class="pause" onclick="cmd('pause')">&#9208; Pause / Resume (P)</button>
 <button class="stop"  onclick="cmd('stop')">&#9940; STOP (Esc)</button>
 <button class="scan"  onclick="cmd('scan')">&#128247; Manual scan (Space)</button>
 <button class="grey"  onclick="cmd('resetlap')">&#8634; Reset lap</button>
 &nbsp; Next zone: <select id="zonesel" onchange="setZone(this.value)"></select>
</div>
<div class="panel"><h3>Lap report</h3><div id="report">No complete lap yet.</div></div>
<div class="panel"><h3>Expected layout</h3><div id="layout"></div><br>
 <button class="grey" style="color:#fff;border:none;border-radius:8px;padding:8px 14px" onclick="saveLayout()">Save layout</button><span id="lsaved"></span>
</div>
<div class="panel"><h3>Live tuning</h3><div id="sliders"></div>
 <button class="grey" style="color:#fff;border:none;border-radius:8px;padding:8px 14px" onclick="saveParams()">Save values to file</button><span id="saved"></span>
</div>
<h3>Scan history</h3><div id="scans"></div>
<script>
function cmd(c){ fetch('/cmd/'+c).then(refresh); }
document.addEventListener('keydown', e=>{
  if(e.target.tagName==='INPUT'||e.target.tagName==='SELECT') return;
  if(e.code==='Space'){ e.preventDefault(); cmd('scan'); }
  if(e.key==='p'||e.key==='P') cmd('pause');
  if(e.key==='Escape') cmd('stop');
});
function fmtFound(f){ const k=Object.keys(f); return k.length ? k.map(n=>n+' ('+Math.round(f[n]*100)+'%)').join(', ') : 'nothing'; }
function fmtCheck(c){
  if(!c) return '';
  let s='';
  c.ok.forEach(o=>{ s+='<span class="ok">&#10004; '+o+'</span> &nbsp; '; });
  c.missing.forEach(o=>{ s+='<span class="bad">&#10008; '+o+' missing</span> &nbsp; '; });
  c.unexpected.forEach(o=>{ s+='<span class="warn">+ '+o+'</span> &nbsp; '; });
  return '<br>'+(s || 'nothing expected here');
}
let shown=-1, shownRep=null;
function refresh(){
  fetch('/status').then(r=>r.json()).then(s=>{
    document.getElementById('status').innerHTML='<b>State:</b> '+s.state+' &nbsp;|&nbsp; <b>Lap:</b> '+s.lap+
      ' &nbsp;|&nbsp; <b>Next zone:</b> '+s.next_zone+' &nbsp;|&nbsp; <b>Last all-black:</b> '+s.last_black.toFixed(2)+' s<br>'+s.message;
    const zs=document.getElementById('zonesel');
    if(document.activeElement!==zs) zs.value=s.next_zone;
    const rep=s.report.join('<br>');
    if(rep!==shownRep){ shownRep=rep; document.getElementById('report').innerHTML = rep || 'No complete lap yet.'; }
    const key = s.scans.length ? s.scans[s.scans.length-1].number : 0;
    if(key!==shown){
      shown=key;
      document.getElementById('scans').innerHTML = s.scans.slice().reverse().map(x=>
        '<div class="scanbox"><b>Scan '+x.number+' &ndash; '+x.zone+'</b> at '+x.time+' &mdash; found: '+fmtFound(x.found)+fmtCheck(x.check)+
        '<br>'+x.images.map(i=>'<a href="/scans/'+i+'" target="_blank"><img src="/scans/'+i+'"></a>').join('')+'</div>').join('');
    }
  });
}
let LZ=[], LO=[];
function loadLayout(){
  fetch('/layout').then(r=>r.json()).then(d=>{
    LZ=d.zones; LO=d.objects;
    let h='<table><tr><th></th>'+LO.map(o=>'<th>'+o+'</th>').join('')+'</tr>';
    LZ.forEach(z=>{
      h+='<tr><td><b>'+z+'</b></td>'+LO.map(o=>'<td><input type="checkbox" data-z="'+z+'" data-o="'+o+'"'+((d.layout[z]||[]).includes(o)?' checked':'')+'></td>').join('')+'</tr>';
    });
    document.getElementById('layout').innerHTML=h+'</table>';
    document.getElementById('zonesel').innerHTML=LZ.map(z=>'<option value="'+z+'">'+z+'</option>').join('');
  });
}
function saveLayout(){
  const L={}; LZ.forEach(z=>{ L[z]=[]; });
  document.querySelectorAll('#layout input').forEach(cb=>{ if(cb.checked) L[cb.dataset.z].push(cb.dataset.o); });
  fetch('/layout',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(L)})
    .then(()=>{ document.getElementById('lsaved').innerText=' Saved!'; });
}
function setZone(z){ fetch('/setzone/'+LZ.indexOf(z)); }
const P = {BASE_DUTY:[8,35,0.5], KP_DUTY:[0,15,0.25], KD_DUTY:[0,3,0.05], RAMP_DUTY:[1,100,1], SLOWDOWN:[0,0.4,0.01], CP_MIN_BLACK:[0.05,1.5,0.05], MIN_BOX_H:[0,0.6,0.01]};
function setp(n,v){ fetch('/set/'+n+'/'+v); document.getElementById(n+'_v').innerText=v; }
function saveParams(){ fetch('/save').then(()=>{ document.getElementById('saved').innerText=' Saved!'; }); }
fetch('/params').then(r=>r.json()).then(v=>{
  document.getElementById('sliders').innerHTML = Object.entries(P).map(([n,[a,b,st]])=>
    n+': <b id="'+n+'_v">'+v[n]+'</b><br><input type="range" style="width:85%" min="'+a+'" max="'+b+'" step="'+st+'" value="'+v[n]+'" data-n="'+n+'" oninput="setp(this.dataset.n, this.value)"><br>'
  ).join('');
});
loadLayout();
setInterval(refresh, 1000); refresh();
</script></body></html>"""

@app.route("/")
def index():
    return PAGE

def handle_command(c):
    global state, message, scan_requested, next_zone_idx, lap_report
    if c == "start":
        state, message = "running", "Patrolling - following the line"
    elif c == "scan":
        scan_requested = True
    elif c == "pause":
        if state == "running":
            state, message = "paused", "Paused"
        elif state in ("paused", "idle"):
            state, message = "running", "Patrolling - following the line"
    elif c == "stop":
        state, message = "idle", "Stopped"
        stop_motors()
    elif c == "resetlap":
        next_zone_idx = 0
        lap_results.clear()
        message = f"Lap reset - next zone is {ZONES[0]}"
    return state

@app.route("/cmd/<c>")
def command(c):
    return jsonify(ok=True, state=handle_command(c))

@app.route("/setzone/<int:i>")
def set_zone(i):
    global next_zone_idx, message
    if 0 <= i < len(ZONES):
        next_zone_idx = i
        message = f"Next zone set to {ZONES[i]}"
    return jsonify(ok=True)

@app.route("/layout", methods=["GET", "POST"])
def layout_api():
    global layout
    if request.method == "POST":
        apply_layout(request.get_json(force=True) or {})
    return jsonify(zones=ZONES, objects=list(OBJECTS), layout=layout)

TUNABLE = ["BASE_DUTY", "KP_DUTY", "KD_DUTY", "RAMP_DUTY", "SLOWDOWN", "CP_MIN_BLACK", "MIN_BOX_H"]

@app.route("/params")
def get_params():
    return jsonify({n: globals()[n] for n in TUNABLE})

@app.route("/set/<name>/<value>")
def set_param(name, value):
    if name not in TUNABLE:
        return jsonify(error="unknown"), 400
    globals()[name] = float(value)
    print(f"{name} = {globals()[name]}")
    return jsonify(ok=True)

@app.route("/save")
def save_params():
    path = os.path.abspath(__file__)
    src = open(path).read()
    for n in TUNABLE:
        src = re.sub(rf"^{n}\s*=\s*[^#\n]*", f"{n} = {globals()[n]} ", src, count=1, flags=re.M)
    open(path, "w").write(src)
    return jsonify(ok=True)

@app.route("/dashboard")
def dashboard():
    return send_from_directory(os.path.join(BASE_DIR, "static"), "dashboard.html")

@app.route("/status")
def status():
    return jsonify(state=state, message=message, lap=lap, next_zone=ZONES[next_zone_idx],
                   last_black=last_black, report=lap_report, scans=scans[-8:])

@app.route("/scans/<path:name>")
def scan_image(name):
    return send_from_directory(SCAN_DIR, name)

def stream():
    while True:
        f = get_frame()
        if f is None:
            time.sleep(0.05); continue
        cv2.putText(f, f"{state.upper()}  next: {ZONES[next_zone_idx]}", (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        if time.time() - frame_time > 3:
            cv2.putText(f, "CAMERA STALLED", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
        ok, jpg = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 65])
        if ok:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n"
        time.sleep(0.1)

@app.route("/video")
def video():
    return Response(stream(), mimetype="multipart/x-mixed-replace; boundary=frame")

if __name__ == "__main__":
    os.makedirs(SCAN_DIR, exist_ok=True)
    threading.Thread(target=camera_loop, daemon=True).start()
    threading.Thread(target=control_loop, daemon=True).start()
    threading.Thread(target=status_loop, daemon=True).start()
    servo.set_servo_pwm('0', 90); servo.set_servo_pwm('1', TILT_ANGLE)
    threading.Thread(target=position_loop, daemon=True).start()
    logging.getLogger("werkzeug").setLevel(logging.ERROR)   # hide the GET ... lines
    sensors = None
    try:
        sensors = subprocess.Popen([sys.executable, os.path.join(BASE_DIR, "sensors_service.py")],
                                   cwd=BASE_DIR)
    except Exception as e:
        print("sensor service not started:", e)
    print(f"Open http://<robot-ip>:{PORT}")
    try:
        app.run(host="0.0.0.0", port=PORT, threaded=True)
    finally:
        car.set_motor_model(0, 0, 0, 0)
        if sensors:
            sensors.terminate()
        car.close()
        print("Stopped")
