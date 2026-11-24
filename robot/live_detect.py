import threading
import time
import cv2
from flask import Flask, Response, jsonify
from picamera2 import Picamera2
from ultralytics import YOLO

# ---- Settings ----
# 39 = bottle, 32 = sports ball, 41 = cup, 73 = book, 75 = vase, 77 = teddy bear
TARGET_CLASSES = [39, 32, 41, 73, 75, 77]
CONF = 0.4          # minimum confidence
IMGSZ = 416         # smaller = faster, bigger = more accurate (416 or 640)
PORT = 8080

# ---- Camera ----
picam2 = Picamera2()
picam2.configure(picam2.create_video_configuration(main={"size": (640, 480), "format": "RGB888"}))
picam2.start()
time.sleep(1)

# ---- AI model ----
model = YOLO("yolo11n.pt")

latest_frame = None
detections = []     # list of (x1, y1, x2, y2, label, conf)
det_fps = 0.0
lock = threading.Lock()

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
            time.sleep(0.05)
            continue
        t = time.time()
        r = model(frame, imgsz=IMGSZ, conf=CONF, classes=TARGET_CLASSES, verbose=False)[0]
        dets = []
        for b in r.boxes:
            x1, y1, x2, y2 = map(int, b.xyxy[0].tolist())
            dets.append((x1, y1, x2, y2, model.names[int(b.cls)], float(b.conf)))
        with lock:
            detections = dets
            det_fps = 1.0 / (time.time() - t)

def generate_stream():
    while True:
        with lock:
            frame = None if latest_frame is None else latest_frame.copy()
            dets = list(detections)
            fps = det_fps
        if frame is None:
            time.sleep(0.05)
            continue
        for (x1, y1, x2, y2, label, conf) in dets:
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, f"{label} {conf:.2f}", (x1, max(y1 - 8, 15)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(frame, f"AI: {fps:.1f} FPS", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n")
        time.sleep(0.05)   # about 20 video frames per second max

# ---- Web server ----
app = Flask(__name__)

@app.route("/")
def index():
    return """
    <html><head><title>Room Audit Robot - Live</title></head>
    <body style="background:#111;color:#eee;font-family:sans-serif;text-align:center">
      <h2>Room Audit Robot - Live Detection</h2>
      <img src="/video" style="max-width:95%;border:2px solid #444">
      <p>Detections as JSON: <a style="color:#8cf" href="/detections">/detections</a></p>
    </body></html>
    """

@app.route("/video")
def video():
    return Response(generate_stream(), mimetype="multipart/x-mixed-replace; boundary=frame")

@app.route("/detections")
def get_detections():
    with lock:
        data = [{"label": l, "confidence": round(c, 2), "box": [x1, y1, x2, y2]}
                for (x1, y1, x2, y2, l, c) in detections]
    return jsonify(data)

if __name__ == "__main__":
    threading.Thread(target=camera_loop, daemon=True).start()
    threading.Thread(target=detect_loop, daemon=True).start()
    print(f"Open http://<robot-ip>:{PORT} in your browser")
    app.run(host="0.0.0.0", port=PORT, threaded=True)
