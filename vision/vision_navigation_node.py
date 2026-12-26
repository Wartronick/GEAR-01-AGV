import cv2
import numpy as np
import paho.mqtt.client as mqtt
import time

# ==========================================================
# CALIBRATED PARAMETERS & CONTROL CONSTANTS
# ==========================================================
THRESHOLD = 226    # Binary threshold for track segmentation
DEADZONE  = 16     # Error tolerance margin (pixels)
OFFSET    = -1     # Horizontal alignment compensation (pixels)
# ==========================================================

# --- MQTT NETWORK CONFIGURATION ---
MQTT_SERVER = "YOUR_MQTT_BROKER_IP"
MQTT_TOPIC  = "agv/control/move"

# --- VIDEO ACQUISITION SETUP (USB EasyCap / V4L2 device index) ---
VIDEO_SOURCE = 2

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
client.connect(MQTT_SERVER, 1883, 60)

cap = cv2.VideoCapture(VIDEO_SOURCE)
print(f"Initializing GEAR-01 Computer Vision Engine with OSD... (Source: video{VIDEO_SOURCE})")

last_command = "STOP"
error = 0


def send_command(cmd: str) -> None:
    """Publish navigation commands via MQTT only upon state change."""
    global last_command
    if cmd != last_command:
        client.publish(MQTT_TOPIC, cmd)
        last_command = cmd


try:
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        # 1. Region of Interest (ROI) & Pre-processing
        height, width = frame.shape[:2]
        roi_height = 120
        roi = frame[height - roi_height:height, 0:width].copy()

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, THRESHOLD, 255, cv2.THRESH_BINARY_INV)

        # 2. Geometric Centroid via Spatial Image Moments (Cx = M10 / M00)
        M = cv2.moments(thresh)
        screen_center = (width // 2) + OFFSET

        # --- ON-SCREEN DISPLAY (OSD) RENDERING ---
        cv2.rectangle(frame, (0, 0), (width, 50), (0, 0, 0), -1)

        if M["m00"] > 0:
            cx = int(M["m10"] / M["m00"])
            error = cx - screen_center

            if abs(error) <= DEADZONE:
                send_command("forward")
                color = (0, 255, 0)      # Green: nominal trajectory
            elif error < -DEADZONE:
                send_command("left")
                color = (0, 255, 255)    # Yellow: corrective maneuver
            else:
                send_command("right")
                color = (0, 255, 255)    # Yellow: corrective maneuver

            cv2.circle(roi, (cx, 60), 15, color, -1)
            cv2.line(roi, (screen_center, 0), (screen_center, roi_height), (255, 0, 0), 2)

            cv2.putText(frame, f"CMD: {last_command.upper()}", (10, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2)
            cv2.putText(frame, f"ERR: {error} px", (width - 220, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        else:
            send_command("stop")
            cv2.putText(frame, "STATUS: LINE LOST", (10, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

        # Deadzone alignment guides
        cv2.line(frame, (screen_center - DEADZONE, 0), (screen_center - DEADZONE, height), (50, 50, 50), 1)
        cv2.line(frame, (screen_center + DEADZONE, 0), (screen_center + DEADZONE, height), (50, 50, 50), 1)

        # 3. Visualization Windows
        mask_3ch = cv2.cvtColor(thresh, cv2.COLOR_GRAY2BGR)
        cv2.imshow("GEAR-01 LARA AI - Primary OSD View", frame)
        cv2.imshow("Binary Mask (Robot Perception)", mask_3ch)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            send_command("stop")
            break

except KeyboardInterrupt:
    print("\nExecution interrupted by user. Initiating safety shutdown...")
    send_command("stop")
finally:
    cap.release()
    cv2.destroyAllWindows()
    client.disconnect()
    print("System deinitialized successfully.")
