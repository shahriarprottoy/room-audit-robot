import os, sys, time, threading, datetime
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

# ---------------- Line following (your tuned values) ----------------
BASE, KP, KD, SLOWDOWN = 750, 400, 35, 0.15
MAX_PWM = 2200
DIRECTION = -1                 # motors on this car are reversed
CORNER_SIDE = "left"
LOST_TIMEOUT = 3.0
ERROR = {4: -2, 6: -1, 2: 0, 3: 1, 1: 2}

# ---------------- Scan settings ----------------
PAN_ANGLES = [60, 90, 120]     # left, centre, right
TILT_ANGLE = 90
TARGET_CLASSES = [39, 32, 41, 73, 75, 77]   # bottle, sports ball, cup, book, vase, teddy bear
CONF = 0.4
SCAN_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scans")
PORT = 8080
# ------------------------------------------------

car, ir, servo, buzzer = Ordinary_Car(), Infrared(), Servo(), Buzzer()
picam2 = Picamera2()
picam2.configure(picam2.create_video_configuration(main={"size": (640, 480), "format": "RGB888"}))
picam2.start()
model = YOLO("yolo11n.pt")
model(picam2.capture_array(), verbose=False)  # warm-up

state = "idle"            # idle | running | paused | scanning
message = "Ready. Press Start."
scan_requested = False
scans = []                # history of scan results
frame_lock = threading.Lock()
latest_frame = None

def clamp(x):
    return max(-MAX_PWM, min(MAX_PWM, int(x)))

def go(l, r):
    l, r = clamp(l) * DIRECTION, clamp(r) * DIRECTION
    car.set_motor_model(l, l, r, r)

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
        time.sleep(0.7)                        # let the head settle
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
            go(0, 0); stopped = True
            state = "scanning"
            time.sleep(0.3)                    # let the car come to rest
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
                go(0, 0); stopped = True
            time.sleep(0.05)
            continue
        stopped = False

        v = ir.read_all_infrared()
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
                go(0, 0); stopped = True
                state = "paused"; message = "Line lost - paused. Put it back on the line and press Resume."
                continue
            err = -3 if last_side == "left" else 3

        if err != last_err:
            dt = max(now - last_change, 0.15)
            rate = max(-6.0, min(6.0, (err - last_err) / dt))
            last_err, last_change = err, now
        elif now - last_change > 0.3:
            rate = 0.0

        steer = KP * err + KD * rate
        base = BASE * max(0.0, 1.0 - SLOWDOWN * abs(err))
        go(base + steer, base - steer)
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
<h3>Scan history</h3><div id="scans"></div>
<script>
function cmd(c){ fetch('/cmd/'+c).then(refresh); }
document.addEventListener('keydown', e=>{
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
        go(0, 0)
    return jsonify(ok=True, state=state)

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
        time.sleep(0.1)    # ~10 fps is enough and saves CPU for driving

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
