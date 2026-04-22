import cv2
try:
    import mediapipe as mp
    MEDIAPIPE_AVAILABLE = True
except ImportError:
    MEDIAPIPE_AVAILABLE = False
    print("MediaPipe not available. OpenCV control will be disabled.")
import numpy as np
from PyQt5.QtCore import QThread, pyqtSignal
from PyQt5.QtGui import QPixmap, QImage

class OpenCVController(QThread):
    frame_signal = pyqtSignal(QPixmap)
    angles_signal = pyqtSignal(list)

    def __init__(self):
        super().__init__()
        self.running = False
        if not MEDIAPIPE_AVAILABLE:
            return

        # Try different camera indices if default fails
        self.cap = None
        for i in range(3):  # Try camera indices 0, 1, 2
            try:
                self.cap = cv2.VideoCapture(i)
                if self.cap.isOpened():
                    print(f"Camera opened on index {i}")
                    break
            except:
                continue

        if self.cap is None or not self.cap.isOpened():
            print("Could not open any camera")
            return

        # Set camera properties for better performance
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS, 30)

        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.5
        )
        self.mp_draw = mp.solutions.drawing_utils
        self.last_angles = [90] * 7

    def run(self):
        if not MEDIAPIPE_AVAILABLE:
            return
        self.running = True
        while self.running:
            try:
                ret, frame = self.cap.read()
                if not ret:
                    self.msleep(100)  # Wait a bit if camera fails
                    continue

                frame = cv2.flip(frame, 1)  # Mirror
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                results = self.hands.process(rgb)

                angles = [90] * 8  # Default eight-axis pose (including elbow)
                if results.multi_hand_landmarks:
                    for hand_landmarks in results.multi_hand_landmarks:
                        self.mp_draw.draw_landmarks(frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
                        try:
                            angles = self.calculate_angles(hand_landmarks)
                        except Exception as e:
                            print(f"Error calculating angles: {e}")
                            angles = [90] * 8  # Fallback to neutral pose

                # Emit frame
                try:
                    height, width, channel = frame.shape
                    bytes_per_line = 3 * width
                    q_img = QImage(frame.data, width, height, bytes_per_line, QImage.Format_RGB888).rgbSwapped()
                    pixmap = QPixmap.fromImage(q_img)
                    self.frame_signal.emit(pixmap)
                except Exception as e:
                    print(f"Error processing frame: {e}")

                # Emit angles if changed
                if angles != self.last_angles:
                    self.angles_signal.emit(angles)
                    self.last_angles = angles

            except Exception as e:
                print(f"OpenCV error: {e}")
                self.msleep(500)  # Wait longer on error

            self.msleep(30)  # ~30 FPS

    def calculate_angles(self, landmarks):
        angles = []
        lm = landmarks.landmark

        # Thumb: based on tip vs MCP joint distance and angle
        thumb_tip = lm[4]
        thumb_mcp = lm[2]
        thumb_ip = lm[3]

        # Calculate thumb angle based on finger curl
        thumb_angle = 0
        if thumb_tip.y > thumb_ip.y:  # Thumb tip below IP joint = closed
            thumb_angle = 180
        elif thumb_tip.x < thumb_mcp.x:  # Thumb extended left
            thumb_angle = 0
        else:
            thumb_angle = 90
        angles.append(thumb_angle)

        # Fingers: based on tip vs PIP joint and finger curl
        finger_tips = [8, 12, 16, 20]  # Index, Middle, Ring, Pinky
        finger_pips = [6, 10, 14, 18]  # PIP joints

        for tip_idx, pip_idx in zip(finger_tips, finger_pips):
            tip = lm[tip_idx]
            pip = lm[pip_idx]
            mcp = lm[pip_idx - 2]  # MCP joint

            # Calculate finger curl based on tip position relative to joints
            if tip.y > pip.y + 0.05:  # Tip well below PIP = fully closed
                angle = 180
            elif tip.y > pip.y:  # Tip below PIP = partially closed
                angle = 135
            elif tip.y > mcp.y:  # Tip at MCP level = half open
                angle = 90
            else:  # Tip above MCP = open
                angle = 0
            angles.append(angle)

        # Wrist: calculate based on overall hand orientation
        wrist_angle = 90  # Default neutral
        palm_base = lm[0]
        middle_finger_base = lm[9]

        # Adjust wrist based on hand tilt
        if palm_base.x > middle_finger_base.x + 0.05:
            wrist_angle = 45  # Tilted left
        elif palm_base.x < middle_finger_base.x - 0.05:
            wrist_angle = 135  # Tilted right
        angles.append(wrist_angle)

        # Thumb rotation: based on thumb position relative to index
        thumb_rot = 90  # Default
        index_base = lm[5]
        if thumb_mcp.x < index_base.x - 0.05:
            thumb_rot = 180  # Thumb rotated out
        elif thumb_mcp.x > index_base.x + 0.05:
            thumb_rot = 90  # Thumb rotated in
        angles.append(thumb_rot)

        # Elbow: estimate based on wrist position and hand orientation
        elbow_angle = 90  # Default neutral
        # For now, keep elbow at neutral since we can't detect arm position from hand alone
        angles.append(elbow_angle)

        return angles

    def stop(self):
        if not MEDIAPIPE_AVAILABLE:
            return
        self.running = False
        self.cap.release()
        self.wait()
