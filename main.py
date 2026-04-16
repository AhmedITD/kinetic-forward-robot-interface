import cv2
import mediapipe as mp
import pickle
import numpy as np
import os
import time
import urllib.request

try:
    with open('gesture_model.pkl', 'rb') as f:
        model = pickle.load(f)
except FileNotFoundError:
    model = None
    print("WARNING: 'gesture_model.pkl' not found. Gesture prediction disabled.")

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),        # thumb
    (0, 5), (5, 6), (6, 7), (7, 8),        # index
    (5, 9), (9, 10), (10, 11), (11, 12),   # middle
    (9, 13), (13, 14), (14, 15), (15, 16), # ring
    (13, 17), (17, 18), (18, 19), (19, 20),# pinky
    (0, 17),                                # palm base
]


def _draw_hand_landmarks(frame_bgr, landmarks_norm):
    h, w = frame_bgr.shape[:2]
    pts = []
    for lm in landmarks_norm:
        pts.append((int(lm.x * w), int(lm.y * h)))
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame_bgr, pts[a], pts[b], (0, 255, 0), 2)
    for p in pts:
        cv2.circle(frame_bgr, p, 3, (0, 0, 255), -1)


class HandTracker:
    def __init__(self, max_num_hands=1):
        self.max_num_hands = max_num_hands
        self._mode = None

        # Prefer legacy "solutions" API if available, otherwise use tasks API.
        if hasattr(mp, "solutions") and hasattr(mp.solutions, "hands"):
            self._mode = "solutions"
            self._mp_hands = mp.solutions.hands
            self._hands = self._mp_hands.Hands(max_num_hands=max_num_hands)
            self._mp_drawing = mp.solutions.drawing_utils
        else:
            self._mode = "tasks"
            from mediapipe.tasks import python as mp_python
            from mediapipe.tasks.python import vision as mp_vision

            model_path = os.path.join(os.path.dirname(__file__), "hand_landmarker.task")
            if not os.path.exists(model_path):
                url = "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task"
                print("Downloading hand model to:", model_path)
                urllib.request.urlretrieve(url, model_path)

            base_options = mp_python.BaseOptions(model_asset_path=model_path)
            options = mp_vision.HandLandmarkerOptions(
                base_options=base_options,
                running_mode=mp_vision.RunningMode.VIDEO,
                num_hands=max_num_hands,
            )
            self._landmarker = mp_vision.HandLandmarker.create_from_options(options)

    def process(self, frame_rgb, timestamp_ms):
        if self._mode == "solutions":
            result = self._hands.process(frame_rgb)
            return result.multi_hand_landmarks or []

        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=frame_rgb)
        result = self._landmarker.detect_for_video(mp_image, timestamp_ms)
        return result.hand_landmarks or []

    def draw(self, frame_bgr, landmarks):
        if self._mode == "solutions":
            for hand_landmarks in landmarks:
                self._mp_drawing.draw_landmarks(frame_bgr, hand_landmarks, self._mp_hands.HAND_CONNECTIONS)
            return

        for lm_list in landmarks:
            _draw_hand_landmarks(frame_bgr, lm_list)

# On Windows, MSMF can fail on some webcams/drivers. Prefer DirectShow.
cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
tracker = HandTracker(max_num_hands=1)

print("Live gesture recognition - Press Q to quit")

# Optional Panda simulation (PyBullet). If PyBullet isn't installed, the camera app still works.
try:
    from panda_simulation import PandaSimulation

    panda = PandaSimulation(gui=True)
    panda.connect()
except Exception as e:  # noqa: BLE001
    panda = None
    print("Panda simulation disabled:", e)

# Optional ESP32+MPU6050 IMU input (via pyserial).
# Enable by setting IMU_PORT, e.g. in PowerShell: $env:IMU_PORT="COM5"
imu = None
try:
    imu_port = os.environ.get("IMU_PORT", "").strip()
    if imu_port:
        from imu_receiver import ImuReceiver

        imu = ImuReceiver(port=imu_port, baud=115200, alpha=0.98)
        imu.start()
        print(f"IMU enabled on {imu_port}")
except Exception as e:  # noqa: BLE001
    imu = None
    print("IMU disabled:", e)


def angle_between(v1, v2):
    """Return angle between vectors in radians."""
    norm_product = np.linalg.norm(v1) * np.linalg.norm(v2)
    if norm_product < 1e-8:
        return 0.0
    cos_theta = np.dot(v1, v2) / norm_product
    cos_theta = np.clip(cos_theta, -1.0, 1.0)
    return float(np.arccos(cos_theta))


def forward_kinematics_2d(theta1, theta2, theta3, links):
    """3-DOF planar arm forward kinematics (returns joint positions)."""
    l1, l2, l3 = links
    base = np.array([0.0, 0.0])
    p1 = base + np.array([l1 * np.cos(theta1), l1 * np.sin(theta1)])
    p2 = p1 + np.array([l2 * np.cos(theta1 + theta2), l2 * np.sin(theta1 + theta2)])
    p3 = p2 + np.array([l3 * np.cos(theta1 + theta2 + theta3), l3 * np.sin(theta1 + theta2 + theta3)])
    return [base, p1, p2, p3]


def hand_to_robot_angles(hand_landmarks):
    """Convert hand landmarks into 3 robot joint angles."""
    lm = hand_landmarks.landmark

    wrist = np.array([lm[0].x, lm[0].y, lm[0].z])
    index_mcp = np.array([lm[5].x, lm[5].y, lm[5].z])
    index_pip = np.array([lm[6].x, lm[6].y, lm[6].z])
    index_tip = np.array([lm[8].x, lm[8].y, lm[8].z])
    middle_mcp = np.array([lm[9].x, lm[9].y, lm[9].z])

    # Shoulder-like angle from wrist to index MCP in image plane
    v_base = index_mcp - wrist
    theta1 = float(np.arctan2(v_base[1], v_base[0]))

    # Elbow-like bend from index finger segments
    v1 = index_pip - index_mcp
    v2 = index_tip - index_pip
    theta2 = angle_between(v1, v2)

    # Wrist-like twist from spread between index and middle base
    v3 = middle_mcp - index_mcp
    theta3 = angle_between(v_base, v3)

    # Center around zero for smoother robot behavior
    theta2 = theta2 - (np.pi / 2.0)
    theta3 = theta3 - (np.pi / 4.0)
    return theta1, theta2, theta3

_camera_fail_count = 0
while True:
    ret, frame = cap.read()
    if not ret:
        _camera_fail_count += 1
        if _camera_fail_count == 1:
            print("WARNING: Can't read from camera. Retrying...")
        if _camera_fail_count > 150:  # ~5 seconds at 30fps
            print("ERROR: Camera read failed. Check webcam permissions / close other camera apps.")
            break
        time.sleep(0.03)
        continue
    _camera_fail_count = 0
    frame = cv2.flip(frame, 1)
    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    timestamp_ms = int(time.time() * 1000)
    landmarks_list = tracker.process(rgb, timestamp_ms)

    gesture_text = "No hand detected"
    fk_text = ""
    imu_text = ""

    if landmarks_list:
        tracker.draw(frame, landmarks_list)
        for hand_landmarks in landmarks_list:

            features = []
            if hasattr(hand_landmarks, "landmark"):
                lm_iter = hand_landmarks.landmark  # solutions API
            else:
                lm_iter = hand_landmarks  # tasks API returns list of landmarks

            for lm in lm_iter:
                features.extend([lm.x, lm.y, getattr(lm, "z", 0.0)])

            if model is not None:
                features = np.array(features).reshape(1, -1)
                predicted_gesture = model.predict(features)[0]
                gesture_text = f"Gesture: {predicted_gesture}"
            else:
                gesture_text = "Gesture: (model missing)"

            # Hand landmarks -> robot joint angles -> forward kinematics
            theta1, theta2, theta3 = hand_to_robot_angles(
                hand_landmarks if hasattr(hand_landmarks, "landmark") else type("LMWrap", (), {"landmark": hand_landmarks})()
            )
            links = [80, 70, 60]
            joints = forward_kinematics_2d(theta1, theta2, theta3, links)

            # Stream to Panda: map our 3 angles onto Panda's first 3 joints, keep others at a neutral posture.
            if panda is not None:
                q = [0.0, -0.3, 0.0, -2.2, 0.0, 2.0, 0.8]
                q[0] = float(np.clip(theta1, -2.7, 2.7))
                q[1] = float(np.clip(theta2, -1.7, 1.0))
                q[2] = float(np.clip(theta3, -2.7, 2.7))

                # Use IMU roll/pitch/yaw to control wrist joints (4-6) if available.
                if imu is not None:
                    ori = imu.get_orientation()
                    # Basic mapping (tune as needed). Limit to safe-ish joint ranges.
                    q[3] = float(np.clip(-2.2 + ori.pitch, -3.0, -0.1))
                    q[4] = float(np.clip(ori.yaw, -2.7, 2.7))
                    q[5] = float(np.clip(2.0 + ori.roll, -0.5, 3.5))
                    imu_text = f"IMU r={ori.roll:+.2f}, p={ori.pitch:+.2f}, y={ori.yaw:+.2f}"
                panda.set_arm_joint_positions(q)
                panda.step()

            # Draw robot arm on right side of frame
            h, w, _ = frame.shape
            origin = np.array([int(w * 0.75), int(h * 0.75)])
            scale = 1.0
            pts = []
            for p in joints:
                # Flip y for display because image y is downward
                x = int(origin[0] + p[0] * scale)
                y = int(origin[1] - p[1] * scale)
                pts.append((x, y))

            for i in range(len(pts) - 1):
                cv2.line(frame, pts[i], pts[i + 1], (255, 200, 0), 4)
                cv2.circle(frame, pts[i], 6, (0, 0, 255), -1)
            cv2.circle(frame, pts[-1], 7, (0, 255, 255), -1)

            end_effector = joints[-1]
            fk_text = f"EE x={end_effector[0]:.1f}, y={end_effector[1]:.1f}"

    cv2.putText(frame, gesture_text, (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
    if fk_text:
        cv2.putText(frame, fk_text, (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 200, 0), 2)
    if imu_text:
        cv2.putText(frame, imu_text, (10, 125), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 180, 255), 2)
    cv2.imshow('Live Gesture Recognition', frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
if imu is not None:
    imu.stop()
if panda is not None:
    panda.disconnect()