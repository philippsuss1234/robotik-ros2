
from ultralytics import YOLO
import cv2

MODEL_PATH = "cube_detector_best.pt"

model = YOLO(MODEL_PATH)
camera = cv2.VideoCapture(0)

if not camera.isOpened():
    print("Fehler: Logitech-Webcam konnte nicht geöffnet werden.")
    raise SystemExit(1)

print("Webcam gestartet. Zum Beenden q drücken.")

try:
    while True:
        success, frame = camera.read()

        if not success:
            print("Kein Kamerabild empfangen.")
            break

        results = model.predict(frame, conf=0.5, verbose=False)
        image = results[0].plot()

        cv2.imshow("Cube Detection - Logitech Webcam", image)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

finally:
    camera.release()
    cv2.destroyAllWindows()
