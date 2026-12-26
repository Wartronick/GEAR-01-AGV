import cv2
import numpy as np

# --- VIDEO SOURCE (USB EasyCap / V4L2 device index) ---
VIDEO_SOURCE = 2


def nothing(_x):
    pass


cap = cv2.VideoCapture(VIDEO_SOURCE)
if not cap.isOpened():
    print(f"ERROR: Could not open video{VIDEO_SOURCE}.")
    raise SystemExit(1)

cv2.namedWindow("GEAR-01 Calibration")
cv2.createTrackbar("Threshold", "GEAR-01 Calibration", 60, 255, nothing)
cv2.createTrackbar("Deadzone", "GEAR-01 Calibration", 45, 100, nothing)
cv2.createTrackbar("Offset", "GEAR-01 Calibration", 100, 200, nothing)

print("GEAR-01 Calibration Tool Started!")
print("Adjust trackbars until the track LINE is WHITE and the floor is BLACK.")
print("Press 'q' to exit and print calibrated constants.")

thr_val = 60
dz_val = 45
of_val = 0

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            continue

        height, width = frame.shape[:2]
        roi = frame[int(height / 2):height, 0:width]

        thr_val = cv2.getTrackbarPos("Threshold", "GEAR-01 Calibration")
        dz_val = cv2.getTrackbarPos("Deadzone", "GEAR-01 Calibration")
        of_val = cv2.getTrackbarPos("Offset", "GEAR-01 Calibration") - 100

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        _, mask = cv2.threshold(blur, thr_val, 255, cv2.THRESH_BINARY_INV)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        center = (width / 2) + of_val
        cv2.line(frame, (int(center - dz_val), 0), (int(center - dz_val), height), (0, 255, 255), 2)
        cv2.line(frame, (int(center + dz_val), 0), (int(center + dz_val), height), (0, 255, 255), 2)
        cv2.line(frame, (int(center), 0), (int(center), height), (255, 255, 255), 1)

        cv2.imshow("GEAR-01 Calibration (Binary Mask)", mask)
        cv2.imshow("GEAR-01 Original View (Guides)", frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

finally:
    print("\n" + "=" * 36)
    print("CALIBRATED CONSTANTS:")
    print(f"THRESHOLD = {thr_val}")
    print(f"DEADZONE  = {dz_val}")
    print(f"OFFSET    = {of_val}")
    print("=" * 36)
    print("Copy these values into vision_navigation_node.py.")

    cap.release()
    cv2.destroyAllWindows()
