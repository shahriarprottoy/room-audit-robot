import time
import cv2
from picamera2 import Picamera2
from ultralytics import YOLO

picam2 = Picamera2()
config = picam2.create_still_configuration(main={"size": (640, 480), "format": "RGB888"})
picam2.configure(config)
picam2.start()
time.sleep(2)

frame = picam2.capture_array()
picam2.stop()

model = YOLO("yolo11n.pt")
start = time.time()
# 39 = bottle, 32 = sports ball, 41 = cup, 73 = book, 75 = vase, 77 = teddy bear
results = model(frame, imgsz=640, conf=0.4, classes=[39, 32, 41, 73, 75, 77], verbose=False)
print(f"Detection took {time.time() - start:.2f} s")

boxes = results[0].boxes
if len(boxes) == 0:
    print("No objects found")
for box in boxes:
    name = model.names[int(box.cls)]
    conf = float(box.conf)
    print(f"Found: {name}  ({conf*100:.0f}% sure)")

cv2.imwrite("detect.jpg", results[0].plot())
print("Saved detect.jpg")
