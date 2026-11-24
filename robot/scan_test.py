import sys, time
import cv2
sys.path.append("/home/shahriar/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi/Code/Server")
from servo import Servo
from picamera2 import Picamera2
from ultralytics import YOLO

PAN_ANGLES = [60, 90, 120]      # left, centre, right (90 = straight ahead)
TILT_ANGLE = 90                 # camera tilt (raise/lower if objects are cut off)
TARGET_CLASSES = [39, 32, 41, 73, 75, 77]   # bottle, sports ball, cup, book, vase, teddy bear
CONF = 0.4

servo = Servo()
picam2 = Picamera2()
picam2.configure(picam2.create_still_configuration(main={"size": (640, 480), "format": "RGB888"}))
picam2.start()
model = YOLO("yolo11n.pt")
model(picam2.capture_array(), verbose=False)    # warm-up so the first scan is fast

def scan():
    found = {}                                    # label -> best confidence
    servo.set_servo_pwm('1', TILT_ANGLE)
    for i, angle in enumerate(PAN_ANGLES):
        servo.set_servo_pwm('0', angle)
        time.sleep(0.6)                           # let the head stop shaking
        frame = picam2.capture_array()
        r = model(frame, imgsz=640, conf=CONF, classes=TARGET_CLASSES, verbose=False)[0]
        labels = []
        for b in r.boxes:
            name, conf = model.names[int(b.cls)], float(b.conf)
            labels.append(f"{name} {conf:.2f}")
            found[name] = max(found.get(name, 0), conf)
        print(f"  pan {angle:3d}°: {', '.join(labels) if labels else 'nothing'}")
        cv2.imwrite(f"scan_{i}_{angle}.jpg", r.plot())
    servo.set_servo_pwm('0', 90)                  # look straight again
    return found

print("Scanning...")
t = time.time()
result = scan()
print(f"Scan took {time.time() - t:.1f} s")
print("FOUND:", ", ".join(f"{k} ({v:.0%})" for k, v in result.items()) or "nothing")
picam2.stop()
