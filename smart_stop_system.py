from ultralytics import YOLO
import cv2
import time
import serial

model = YOLO("yolov8n.pt")

caps = [
    cv2.VideoCapture(1),
    cv2.VideoCapture(2),
    cv2.VideoCapture(3)
]

arduino = serial.Serial('COM7', 115200, timeout=1)
time.sleep(2)

OBJECT_HEIGHTS = {
    0: 170,
    56: 90,
    58: 60
}

FOCAL_LENGTHS = [650, 650, 650] 
SCAN_INTERVAL = 1
last_scan_time = 0

while True:

    current_time = time.time()

    if current_time - last_scan_time >= SCAN_INTERVAL:
        last_scan_time = current_time

        any_detected = False

        for cam_index, cap in enumerate(caps):

            ret, frame = cap.read()
            if not ret:
                continue

            results = model(frame, classes=[0, 56], conf=0.6, verbose=False)

            for r in results:
                for box in r.boxes:

                    cls_id = int(box.cls[0])
                    x1, y1, x2, y2 = map(int, box.xyxy[0])

                    width_pixel = x2 - x1
                    height_pixel = y2 - y1
                    area_pixel = width_pixel * height_pixel

                    # FILTER PERSON
                    if cls_id == 0:
                        if not (
                            width_pixel > 140 or
                            area_pixel > 49131
                        ):
                            continue

                    # FILTER CHAIR
                    if cls_id == 56:
                        if not (
                            width_pixel > 215 and
                            height_pixel > 436 or
                            area_pixel > 92868
                        ):
                            continue

                    any_detected = True

        if any_detected:
            arduino.write(b"stop\n")
            print("STOP send to Arduino")
            
        else:
            arduino.write(b"allow\n")
            print("ALLOW send Arduino")

    # tampilkan semua kamera
    for i, cap in enumerate(caps):
        ret, frame = cap.read()
        if ret:
            annotated = model(frame, classes=[0, 56], conf=0.6, verbose=False)[0].plot()
            cv2.imshow(f"Cam {i}", annotated)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

for cap in caps:
    cap.release()


cv2.destroyAllWindows()
