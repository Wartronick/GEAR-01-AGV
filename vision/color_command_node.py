import cv2
import numpy as np
import paho.mqtt.client as mqtt
import time

# --- NETWORK CONFIGURATION ---
BROKER = "YOUR_MQTT_BROKER_IP"
VIDEO_URL = "http://YOUR_CAMERA_HOST:5000/video_feed"  # Or set to integer capture index (e.g. 2)

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)

try:
    client.connect(BROKER, 1883, 60)
    client.loop_start()
    print("MQTT Connection Established Successfully.")
except Exception as e:
    print(f"MQTT Connection Failed: {e}")

cap = cv2.VideoCapture(VIDEO_URL)

# --- COLOR SEGMENTATION DICTIONARY (HSV SPACE) ---
color_map = {
    "Green":  {"low": (60, 150, 100), "high": (85, 255, 255),  "bgr": (0, 255, 0),   "cmd": "forward"},
    "Red":    {"low": (0, 150, 70),   "high": (10, 255, 255),  "bgr": (0, 0, 255),   "cmd": "stop"},
    "Yellow": {"low": (25, 150, 100), "high": (35, 255, 255),  "bgr": (0, 255, 255), "cmd": "left"},
    "Blue":   {"low": (100, 150, 50), "high": (140, 255, 255), "bgr": (255, 0, 0),   "cmd": "right"},
}

last_cmd_time = 0.0
COOLDOWN = 1.0  # Refractory period between command dispatches (seconds)

print("LARA System Online: Monitoring Chromatic Signaling (Green, Red, Yellow, Blue)...")

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            continue

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        for color_name, params in color_map.items():
            mask = cv2.inRange(hsv, np.array(params["low"]), np.array(params["high"]))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area > 3500:
                    x, y, w, h = cv2.boundingRect(cnt)
                    cv2.rectangle(frame, (x, y), (x + w, y + h), params["bgr"], 3)
                    cv2.putText(frame, color_name, (x, y - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, params["bgr"], 2)

                    now = time.time()
                    if now - last_cmd_time > COOLDOWN:
                        print(f"[{color_name}] Detected -> Action: {params['cmd']}")
                        client.publish("agv/control/move", params["cmd"])
                        last_cmd_time = now

        cv2.imshow("LARA Monitor - UTFPR Research Node", frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    client.loop_stop()
    cap.release()
    cv2.destroyAllWindows()
    print("System deinitialized.")
