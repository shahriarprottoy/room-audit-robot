import sys, threading, time
import cv2
from flask import Flask, Response, jsonify
from picamera2 import Picamera2
from ultralytics import YOLO
import torch
torch.set_num_threads(2)   # leave CPU free for driving

# Use the Freenove motor code
sys.path.append("/home/shahriar/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi/Code/Server")
from motor import Ordinary_Car

# ---- Settings ----
TARGET_CLASSES = [39, 32, 41, 73, 75, 77]   # bottle, sports ball, cup, book, vase, teddy bear
CONF = 0.4
IMGSZ = 416
SPEED = 1500        # 0-4095
PORT = 8080

# ---- Hardware ----
car = Ordinary_Car()
picam2 = Picamera2()
picam2.configure(picam2.create_video_configuration(main={"size": (640, 480), "format": "RGB888"}))
picam2.start()
time.sleep(1)
model = YOLO("yolo11n.pt")

latest_frame, detections, det_fps = None, [], 0.0
lock = threading.Lock()
last_cmd_time = 0.0
current_cmd = "stop"

# Wheel order: left_front, left_rear, right_front, right_rear
MOVES = {
    "forward":  ( 1,  1,  1,  1),
    "backward": (-1, -1, -1, -1),
    "left":     (-1, -1,  1,  1),   # turn left
    "right":    ( 1,  1, -1, -1),   # turn right
    "slide_left":  (-1,  1,  1, -1),  # mecanum sideways
    "slide_right": ( 1, -1, -1,  1),
    "stop":     ( 0,  0,  0,  0),
}

def camera_loop():
    global latest_frame
    while True:
        frame = picam2.capture_array()
        with lock:
            latest_frame = frame

def detect_loop():
    global detections, det_fps
    while True:
        with lock:
            frame = None if latest_frame is None else latest_frame.copy()
        if frame is None:
            time.sleep(0.05); continue
        if current_cmd != "stop":     # pause AI while driving
            time.sleep(0.1); continue
        t = time.time()
        r = model(frame, imgsz=IMGSZ, conf=CONF, classes=TARGET_CLASSES, verbose=False)[0]
        dets = [(*map(int, b.xyxy[0].tolist()), model.names[int(b.cls)], float(b.conf)) for b in r.boxes]
        with lock:
            detections, det_fps = dets, 1.0 / (time.time() - t)

def watchdog_loop():
    # Safety: stop the car if no command arrives for 1 s
    global current_cmd
    while True:
        if current_cmd != "stop" and time.time() - last_cmd_time > 1.0:
            car.set_motor_model(0, 0, 0, 0)
            current_cmd = "stop"
        time.sleep(0.1)

def generate_stream():
    while True:
        with lock:
            frame = None if latest_frame is None else latest_frame.copy()
            dets, fps = list(detections), det_fps
        if frame is None:
            time.sleep(0.05); continue
        for (x1, y1, x2, y2, label, conf) in dets:
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, f"{label} {conf:.2f}", (x1, max(y1 - 8, 15)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(frame, f"AI: {fps:.1f} FPS", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n"
        time.sleep(0.05)

app = Flask(__name__)

@app.route("/")
def index():
    return """
<html><head><title>Room Audit Robot</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
 body{background:#111;color:#eee;font-family:sans-serif;text-align:center}
 img{max-width:95%;border:2px solid #444}
 .pad{display:grid;grid-template-columns:repeat(3,90px);gap:8px;justify-content:center;margin-top:12px}
 button{height:60px;font-size:16px;border-radius:10px;border:none;background:#2d6cdf;color:#fff;touch-action:none}
 button:active{background:#1b4ea8}
 .stop{background:#d33}
</style></head>
<body>
 <h2>Room Audit Robot</h2>
 <img src="/video">
 <div class="pad">
  <button data-cmd="slide_left">&#8592;&#8592; Q</button>
  <button data-cmd="forward">&#9650; W</button>
  <button data-cmd="slide_right">E &#8594;&#8594;</button>
  <button data-cmd="left">&#10226; A</button>
  <button class="stop" data-cmd="stop">STOP</button>
  <button data-cmd="right">D &#10227;</button>
  <div></div>
  <button data-cmd="backward">&#9660; S</button>
  <div></div>
 </div>
 <p>Hold a button or key to drive. Release to stop.</p>
<script>
 let timer = null, current = null;
 function send(cmd){ fetch('/move/' + cmd).catch(()=>{}); }
 function start(cmd){
   if (current === cmd) return;
   stop(); current = cmd; send(cmd);
   timer = setInterval(()=>send(cmd), 200);   // keep sending while held
 }
 function stop(){ clearInterval(timer); timer = null; current = null; send('stop'); }
 document.querySelectorAll('button').forEach(b=>{
   b.addEventListener('pointerdown', e=>{ e.preventDefault(); start(b.dataset.cmd); });
   b.addEventListener('pointerup', stop);
   b.addEventListener('pointerleave', ()=>{ if(current) stop(); });
 });
 const keys = {w:'forward', s:'backward', a:'left', d:'right', q:'slide_left', e:'slide_right'};
 document.addEventListener('keydown', e=>{ const c = keys[e.key.toLowerCase()]; if(c) start(c); });
 document.addEventListener('keyup',   e=>{ if(keys[e.key.toLowerCase()]) stop(); });
 window.addEventListener('blur', ()=>{ if(current) stop(); });
 document.addEventListener('visibilitychange', ()=>{ if(document.hidden && current) stop(); });
</script>
</body></html>
"""

@app.route("/video")
def video():
    return Response(generate_stream(), mimetype="multipart/x-mixed-replace; boundary=frame")

@app.route("/move/<cmd>")
def move(cmd):
    global last_cmd_time, current_cmd
    if cmd not in MOVES:
        return jsonify(error="unknown command"), 400
    last_cmd_time = time.time()
    if cmd != current_cmd:          # only change motors when the command changes
        car.set_motor_model(*(d * SPEED for d in MOVES[cmd]))
        current_cmd = cmd
    return jsonify(ok=True, cmd=cmd)

@app.route("/detections")
def get_detections():
    with lock:
        return jsonify([{"label": l, "confidence": round(c, 2), "box": [x1, y1, x2, y2]}
                        for (x1, y1, x2, y2, l, c) in detections])

if __name__ == "__main__":
    for f in (camera_loop, detect_loop, watchdog_loop):
        threading.Thread(target=f, daemon=True).start()
    try:
        app.run(host="0.0.0.0", port=PORT, threaded=True)
    finally:
        car.set_motor_model(0, 0, 0, 0)
        car.close()
