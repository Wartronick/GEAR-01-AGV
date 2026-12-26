import cv2
from ultralytics import YOLO
import paho.mqtt.client as mqtt

# --- CONFIGURATION ---
BROKER = "YOUR_MQTT_BROKER_IP"
MISSION_TOPIC = "agv/mission/status"
CAMERA_SOURCE = "http://YOUR_CAMERA_HOST:5000/video_feed"  # Or local USB EasyCap index (e.g. 2)
CONF_THRESHOLD = 0.50

# 1. Load YOLOv8 Nano weights (auto-downloaded by Ultralytics if not present)
print("Loading YOLOv8 Nano perception model...")
model = YOLO("yolov8n.pt")

# 2. Initialize MQTT client
client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
mqtt_connected = False
try:
    client.connect(BROKER, 1883, 60)
    mqtt_connected = True
    print("MQTT Connected.")
except Exception as e:
    print(f"Running without MQTT (visualization only): {e}")

cap = cv2.VideoCapture(CAMERA_SOURCE)

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            continue

        results = model(frame, stream=True, conf=CONF_THRESHOLD)

        for r in results:
            for box in r.boxes:
                cls = int(box.cls)
                label = model.names[cls]
                conf = float(box.conf)

                if label in ["bottle", "stop sign", "cup"]:
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 3)
                    cv2.putText(
                        frame,
                        f"TARGET: {label} ({conf:.2f})",
                        (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.8,
                        (0, 0, 255),
                        2,
                    )
                    if mqtt_connected:
                        client.publish(MISSION_TOPIC, f"target_detected:{label}")

        cv2.imshow("GEAR-01 - YOLOv8 Semantic Perception", frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    cap.release()
    cv2.destroyAllWindows()
    if mqtt_connected:
        client.disconnect()
