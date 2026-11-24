import os, re, sys, time, threading, datetime
import cv2
import torch
torch.set_num_threads(2)                     # leave CPU for driving and video
from flask import Flask, Response, jsonify, send_from_directory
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
RAMP_DUTY = 67.0 # max duty change per loop (10 ms); lower = smoother
PWM_MAX   = 4095      # PCA9685 12-bit resolution
DIRECTION = -1        # motors on this car are wired reversed
CORNER_SIDE = "left"  # corner direction on the loop (used when line is lost)
LOST_TIMEOUT = 3.0    # pause if the line is not found for this long (s)
ERROR = {4: -2, 6: -1, 2: 0, 3: 1, 1: 2}   # sensor value -> line error

# ================= Scan settings =================
PAN_ANGLES = [60, 90, 120]     # camera pan: left, centre, right
TILT_ANGLE = 90
TARGET_CLASSES = [39, 32, 41, 73, 75, 77]   # bottle, sports ball, cup, book, vase, teddy bear
CONF = 0.4
SCAN_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scans")
PORT = 8080
# =====================================================================

car, ir, servo, buzzer = Ordinary_Car(), Infrared(), Servo(), Buzzer()
picam2 = Picamera2()
picam2.configure(picam2.create_video_configuration(main={"size": (640, 480), "format": "RGB888"}))
picam2.start()
model = YOLO("yolo11n.pt")
model(picam2.capture_array(), verbose=False)  # warm-up

state = "idle"            # idle | running | paused | scanning
message = "Ready. Press Start."
scan_requested = False
scans = []
frame_lock = threading.Lock()
latest_frame = None
_last_duty = (0.0, 0.0, 0.0, 0.0)   # FL, BL, FR, BR duty currently applied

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
    # if any wheel exceeds MAX_DUTY, scale all four equally (keeps direction of motion)
    peak = max(abs(fl), abs(bl), abs(fr), abs(br))
    if peak > MAX_DUTY:
        k = MAX_DUTY / peak
        fl, bl, fr, br = fl * k, bl * k, fr * k, br * k
    target = (fl, bl, fr, br)
    if vy == 0 and vx == 0 and w == 0:
        _last_duty = (0.0, 0.0, 0.0, 0.0)            # stop immediately (no ramp)
    else:
        _last_duty = tuple(p + max(-RAMP_DUTY, min(RAMP_DUTY, t - p))
                           for p, t in zip(_last_duty, target))
    car.set_motor_model(*(duty_to_pwm(x) * DIRECTION for x in _last_duty))

def stop_motors():
    mecanum_drive(0.0, 0.0, 0.0)

def beep(t=0.12):
    try:
        buzzer.set_state(True); time.sleep(t); buzzer.set_state(False)
    except Exception:
        pass

# ---------------- Camera thread ----------------
def camera_loop():
    global latest_frame
    while True:
        f = picam2.capture_array()
        with frame_lock:
            latest_frame = f

def get_frame():
    with frame_lock:
        return None if latest_frame is None else latest_frame.copy()

# ---------------- Scan ----------------
def do_scan():
    global message
    message = "Scanning..."
    beep()
    stamp = datetime.datetime.now().strftime("%H%M%S")
    found, images = {}, []
    servo.set_servo_pwm('1', TILT_ANGLE)
    for i, angle in enumerate(PAN_ANGLES):
        servo.set_servo_pwm('0', angle)
        time.sleep(0.7)
        frame = get_frame()
        if frame is None:
            continue
        r = model(frame, imgsz=640, conf=CONF, classes=TARGET_CLASSES, verbose=False)[0]
        for b in r.boxes:
            name, conf = model.names[int(b.cls)], float(b.conf)
            found[name] = max(found.get(name, 0.0), conf)
        fname = f"scan_{stamp}_{i}_{angle}.jpg"
        cv2.imwrite(os.path.join(SCAN_DIR, fname), r.plot())
        images.append(fname)
    servo.set_servo_pwm('0', 90)
    result = {
        "number": len(scans) + 1,
        "time": datetime.datetime.now().strftime("%H:%M:%S"),
        "found": {k: round(v, 2) for k, v in found.items()},
        "images": images,
    }
    scans.append(result)
    summary = ", ".join(f"{k} {v:.0%}" for k, v in found.items()) or "nothing"
    message = f"Scan {result['number']}: {summary}"
    print(message)

# ---------------- Control thread (driving + scanning) ----------------
def control_loop():
    global state, message, scan_requested
    err = last_err = rate = 0.0
    last_change = time.time()
    last_side = CORNER_SIDE
    lost_since = None
    stopped = True
    while True:
        now = time.time()

        if scan_requested and state in ("running", "paused", "idle"):
            resume = (state == "running")
            stop_motors(); stopped = True
            state = "scanning"
            time.sleep(0.3)
            do_scan()
            scan_requested = False
            state = "running" if resume else "paused"
            if resume:
                message += "  -> continuing"
            err = last_err = rate = 0.0
            last_change = time.time()
            lost_since = None
            continue

        if state != "running":
            if not stopped:
                stop_motors(); stopped = True
            time.sleep(0.05)
            continue
        stopped = False

        v = ir.read_all_infrared()
        if v in ERROR:
            err = ERROR[v]; lost_since = None
            if err < 0: last_side = "left"
            elif err > 0: last_side = "right"
        elif v in (5, 7):
            pass                                   # all black: keep previous error
        else:
            if lost_since is None:
                lost_since = now
            if now - lost_since > LOST_TIMEOUT:
                stop_motors(); stopped = True
                state = "paused"
                message = "Line lost - paused. Put it back on the line and press Resume."
                continue
            err = -3 if last_side == "left" else 3

        # D term: rate of change of the error (limited)
        if err != last_err:
            dt = max(now - last_change, 0.15)
            rate = max(-6.0, min(6.0, (err - last_err) / dt))
            last_err, last_change = err, now
        elif now - last_change > 0.3:
            rate = 0.0

        steer = KP_DUTY * err + KD_DUTY * rate                   # duty %
        base = BASE_DUTY * max(0.0, 1.0 - SLOWDOWN * abs(err))   # duty %
        mecanum_drive(base, 0.0, -steer)   # Vx = 0: no sideways motion while line following
        time.sleep(0.01)

# ---------------- Web page ----------------
app = Flask(__name__)

PAGE = """<!doctype html><html><head><title>Room Audit Robot - Patrol</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
 body{background:#111;color:#eee;font-family:sans-serif;margin:0;padding:12px;text-align:center}
 img.video{max-width:95%;border:2px solid #444;border-radius:8px}
 .btns button{font-size:17px;padding:12px 18px;margin:6px;border:none;border-radius:10px;color:#fff;cursor:pointer}
 .start{background:#2a9d4b}.scan{background:#2d6cdf}.pause{background:#d08b16}.stop{background:#d33}
 #status{font-size:18px;margin:8px}
 .scanbox{background:#1d1d1d;border-radius:10px;margin:10px auto;padding:8px;max-width:900px;text-align:left}
 .scanbox img{width:32%;margin:0.5%;border-radius:6px}
</style></head><body>
<h2>Room Audit Robot - Patrol</h2>
<img class="video" src="/video">
<div id="status">...</div>
<div class="btns">
 <button class="start" onclick="cmd('start')">&#9654; Start</button>
 <button class="scan"  onclick="cmd('scan')">&#128247; Scan here (Space)</button>
 <button class="pause" onclick="cmd('pause')">&#9208; Pause / Resume (P)</button>
 <button class="stop"  onclick="cmd('stop')">&#9940; STOP (Esc)</button>
</div>
<div style="background:#1d1d1d;border-radius:10px;max-width:700px;margin:10px auto;padding:10px">
 <h3>Live tuning</h3><div id="sliders"></div>
 <button style="background:#555;color:#fff;border:none;border-radius:8px;padding:8px 14px" onclick="saveParams()">Save values to file</button>
 <span id="saved"></span>
</div>
<h3>Scan history</h3><div id="scans"></div>
<script>
function cmd(c){ fetch('/cmd/'+c).then(refresh); }
document.addEventListener('keydown', e=>{
  if(e.target.tagName==='INPUT') return;
  if(e.code==='Space'){ e.preventDefault(); cmd('scan'); }
  if(e.key==='p'||e.key==='P') cmd('pause');
  if(e.key==='Escape') cmd('stop');
});
let shown = 0;
function refresh(){
  fetch('/status').then(r=>r.json()).then(s=>{
    document.getElementById('status').innerHTML = '<b>State:</b> '+s.state+' &nbsp; | &nbsp; '+s.message;
    if(s.scans.length !== shown){
      shown = s.scans.length;
      document.getElementById('scans').innerHTML = s.scans.slice().reverse().map(x=>
        '<div class="scanbox"><b>Scan '+x.number+'</b> at '+x.time+' &mdash; found: '+
        (Object.keys(x.found).length ? Object.entries(x.found).map(([k,v])=>k+' ('+Math.round(v*100)+'%)').join(', ') : 'nothing')+
        '<br>'+x.images.map(i=>'<a href="/scans/'+i+'" target="_blank"><img src="/scans/'+i+'"></a>').join('')+'</div>'
      ).join('');
    }
  });
}
const P = {BASE_DUTY:[8,35,0.5], KP_DUTY:[0,15,0.25], KD_DUTY:[0,3,0.05], RAMP_DUTY:[1,100,1], SLOWDOWN:[0,0.4,0.01]};
function setp(n, v){ fetch('/set/'+n+'/'+v); document.getElementById(n+'_v').innerText = v; }
function saveParams(){ fetch('/save').then(r=>r.json()).then(j=>{ document.getElementById('saved').innerText = ' Saved!'; }); }
fetch('/params').then(r=>r.json()).then(v=>{
  document.getElementById('sliders').innerHTML = Object.entries(P).map(([n,[a,b,st]])=>
    n+': <b id="'+n+'_v">'+v[n]+'</b><br><input type="range" style="width:85%" min="'+a+'" max="'+b+'" step="'+st+'" value="'+v[n]+'" data-n="'+n+'" oninput="setp(this.dataset.n, this.value)"><br>'
  ).join('');
});
setInterval(refresh, 1000); refresh();
</script></body></html>"""

@app.route("/")
def index():
    return PAGE

@app.route("/cmd/<c>")
def command(c):
    global state, message, scan_requested
    if c == "start":
        state, message = "running", "Following the line"
    elif c == "scan":
        scan_requested = True
    elif c == "pause":
        if state == "running":
            state, message = "paused", "Paused"
        elif state in ("paused", "idle"):
            state, message = "running", "Following the line"
    elif c == "stop":
        state, message = "idle", "Stopped"
        stop_motors()
    return jsonify(ok=True, state=state)

TUNABLE = ["BASE_DUTY", "KP_DUTY", "KD_DUTY", "RAMP_DUTY", "SLOWDOWN"]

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

@app.route("/status")
def status():
    return jsonify(state=state, message=message, scans=scans[-10:])

@app.route("/scans/<path:name>")
def scan_image(name):
    return send_from_directory(SCAN_DIR, name)

def stream():
    while True:
        f = get_frame()
        if f is None:
            time.sleep(0.05); continue
        cv2.putText(f, state.upper(), (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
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
    servo.set_servo_pwm('0', 90); servo.set_servo_pwm('1', TILT_ANGLE)
    print(f"Open http://<robot-ip>:{PORT}")
    try:
        app.run(host="0.0.0.0", port=PORT, threaded=True)
    finally:
        car.set_motor_model(0, 0, 0, 0)
        car.close()
        print("Stopped")
