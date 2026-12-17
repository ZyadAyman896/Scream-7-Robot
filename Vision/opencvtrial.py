import time
import cv2
import numpy as np
import requests

face_cascade = cv2.CascadeClassifier(
    cv2.data.haarcascades + "haarcascade_frontalface_default.xml"
)

url = "http://192.168.4.1/capture"
yaw_url = "http://192.168.4.1:8080/yaw"
tilt_url = "http://192.168.4.1:8080/tilt"
session = requests.Session()

dead_zone = 12       # How many pixels from center counts as "CENTERED"

# --- Yaw (Left / Right) settings ---
yaw_angle = 90.0     # Start centered at 90 degrees
min_yaw = 20.0       # Safe minimum yaw angle
max_yaw = 160.0      # Safe maximum yaw angle
kp_yaw = 0.04        # How strongly horizontal pixel error turns into degrees

# --- Tilt (Up / Down) settings ---
tilt_angle = 90.0    # Start centered at 90 degrees
min_tilt = 30.0      # Safe minimum tilt angle (adjust to mechanical limits)
max_tilt = 150.0     # Safe maximum tilt angle (adjust to mechanical limits)
kp_tilt = 0.04       # How strongly vertical pixel error turns into degrees

last_yaw_sent_time = 0.0
last_tilt_sent_time = 0.0
send_interval = 0.06 # Send at most once every 60 ms per axis so Wi-Fi stays smooth


def send_servo_angle(target_url: str, angle: int, axis: str):
    global last_yaw_sent_time, last_tilt_sent_time
    now = time.monotonic()

    if axis == "yaw":
        if now - last_yaw_sent_time < send_interval:
            return
    elif axis == "tilt":
        if now - last_tilt_sent_time < send_interval:
            return

    try:
        session.get(target_url, params={"angle": angle}, timeout=0.15)
        if axis == "yaw":
            last_yaw_sent_time = now
        elif axis == "tilt":
            last_tilt_sent_time = now
    except requests.RequestException:
        pass


print("Press Esc to quit.")
while True:
    try:
        r = session.get(url, timeout=5)
        img = cv2.imdecode(np.frombuffer(r.content, np.uint8), cv2.IMREAD_COLOR)
    except Exception as e:
        print("Frame error:", e)
        continue

    if img is None:
        continue

    frame_height, frame_width = img.shape[:2]
    frame_center_x = frame_width // 2
    frame_center_y = frame_height // 2

    # Draw vertical and horizontal center lines
    cv2.line(img, (frame_center_x, 0), (frame_center_x, frame_height), (0, 255, 0), 1)
    cv2.line(img, (0, frame_center_y), (frame_width, frame_center_y), (0, 255, 0), 1)

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    faces = face_cascade.detectMultiScale(gray, scaleFactor=1.2, minNeighbors=5)

    for (x, y, w, h) in faces:
        cv2.rectangle(img, (x, y), (x + w, y + h), (255, 255, 0), 2)

        face_center_x = x + (w // 2)
        face_center_y = y + (h // 2)

        diff_x = face_center_x - frame_center_x
        diff_y = face_center_y - frame_center_y

        # Left / Right check + Yaw angle calculation
        if diff_x > dead_zone:
            horiz = "MOVE RIGHT"
            yaw_angle += diff_x * kp_yaw
        elif diff_x < -dead_zone:
            horiz = "MOVE LEFT"
            yaw_angle += diff_x * kp_yaw
        else:
            horiz = "CENTERED X"

        # Up / Down check + Tilt angle calculation
        # Note: in OpenCV images, y increases downward (diff_y > 0 means face is lower in frame).
        # Flip += to -= if the tilt servo moves the wrong way on your bracket.
        if diff_y > dead_zone:
            vert = "MOVE DOWN"
            tilt_angle += diff_y * kp_tilt
        elif diff_y < -dead_zone:
            vert = "MOVE UP"
            tilt_angle += diff_y * kp_tilt
        else:
            vert = "CENTERED Y"

        # Clamp angles within safe limits
        yaw_angle = max(min_yaw, min(max_yaw, yaw_angle))
        tilt_angle = max(min_tilt, min(max_tilt, tilt_angle))

        yaw_deg = int(round(yaw_angle))
        tilt_deg = int(round(tilt_angle))

        send_servo_angle(yaw_url, yaw_deg, "yaw")
        send_servo_angle(tilt_url, tilt_deg, "tilt")

        print(f"{horiz} | {vert} | Yaw: {yaw_deg}° | Tilt: {tilt_deg}°")

    cv2.imshow("ESP32-CAM Face Detection", img)
    if cv2.waitKey(1) & 0xFF == 27:
        break

cv2.destroyAllWindows()