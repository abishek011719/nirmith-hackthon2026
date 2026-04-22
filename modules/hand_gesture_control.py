import cv2
try:
    import mediapipe as mp
    MEDIAPIPE_AVAILABLE = True
except ImportError as e:
    MEDIAPIPE_AVAILABLE = False
    print(f"MediaPipe not available: {e}")
import math
from PyQt5.QtCore import QThread, pyqtSignal
from PyQt5.QtGui import QPixmap, QImage

class HandGestureController(QThread):
    frame_signal = pyqtSignal(QPixmap)
    gesture_signal = pyqtSignal(dict)
    
    def __init__(self):
        super().__init__()
        self.running = False
        if not MEDIAPIPE_AVAILABLE:
            return
        
        # MediaPipe setup
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.7
        )
        self.mp_draw = mp.solutions.drawing_utils
        
        # Camera
        self.cap = cv2.VideoCapture(0)
        
        # State tracking
        self.prev_thumb_state = 0
        self.prev_thumb_bend = 0
        self.prev_wrist = 90
        
        # Control zone dimensions
        self.zone_x1 = 0
        self.zone_y1 = 0
        self.zone_x2 = 0
        self.zone_y2 = 0

    def run(self):
        if not MEDIAPIPE_AVAILABLE:
            return
        self.running = True
        while self.running:
            ret, frame = self.cap.read()
            if not ret:
                continue

            frame = cv2.flip(frame, 1)
            h, w, _ = frame.shape

            # Set control zone
            self.zone_x1 = int(w * 0.2)
            self.zone_y1 = int(h * 0.2)
            self.zone_x2 = int(w * 0.8)
            self.zone_y2 = int(h * 0.8)
            
            # Draw control boundary
            cv2.rectangle(frame, (self.zone_x1, self.zone_y1), (self.zone_x2, self.zone_y2), (255, 255, 0), 2)

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            result = self.hands.process(rgb)

            gesture_data = None
            
            if result.multi_hand_landmarks:
                hand_landmarks = result.multi_hand_landmarks[0]
                lm = hand_landmarks.landmark

                # WRIST POSITION
                cx = int(lm[0].x * w)
                cy = int(lm[0].y * h)

                # INSIDE CONTROL ZONE
                if self.zone_x1 < cx < self.zone_x2 and self.zone_y1 < cy < self.zone_y2:
                    # SIZE FILTER (ignore far hands)
                    hand_size = abs(lm[0].y - lm[9].y)

                    if hand_size > 0.1:
                        # FINGERS
                        index = int(self.finger_closed(lm, 8, 6))
                        middle = int(self.finger_closed(lm, 12, 10))
                        ring = int(self.finger_closed(lm, 16, 14))
                        pinky = int(self.finger_closed(lm, 20, 18))

                        # THUMB
                        thumb_bend = self.thumb_flex(lm)
                        thumb_rot = self.thumb_rotation(lm)

                        # WRIST
                        wrist_angle = self.wrist_rotation(lm)

                        gesture_data = {
                            'thumb_bend': thumb_bend,
                            'index': index,
                            'middle': middle,
                            'ring': ring,
                            'pinky': pinky,
                            'thumb_rotate': thumb_rot,
                            'wrist': wrist_angle,
                            'tracking': True
                        }

                        # DRAW HAND
                        self.mp_draw.draw_landmarks(
                            frame,
                            hand_landmarks,
                            self.mp_hands.HAND_CONNECTIONS
                        )

                        cv2.putText(frame, "TRACKING", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                        cv2.putText(frame, f"Wrist:{wrist_angle}", (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
                        cv2.putText(
                            frame,
                            f"Thumb:{thumb_bend} Rot:{thumb_rot} Wrist:{wrist_angle}",
                            (10, 120),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.5,
                            (255, 200, 0),
                            1,
                        )
                        cv2.putText(frame, f"Index:{index} Middle:{middle} Ring:{ring} Pinky:{pinky}", 
                                   (10, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
                        cv2.putText(
                            frame,
                            "Thumb bend and thumb rotation are streamed separately",
                            (10, 170),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.45,
                            (180, 180, 255),
                            1,
                        )
                    else:
                        cv2.putText(frame, "HAND TOO FAR", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)
                else:
                    cv2.putText(frame, "OUTSIDE ZONE", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            else:
                cv2.putText(frame, "NO HAND DETECTED", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

            # Emit frame
            height, width, channel = frame.shape
            bytes_per_line = 3 * width
            q_img = QImage(frame.data, width, height, bytes_per_line, QImage.Format_RGB888).rgbSwapped()
            pixmap = QPixmap.fromImage(q_img)
            self.frame_signal.emit(pixmap)

            # Emit gesture data if available
            if gesture_data:
                self.gesture_signal.emit(gesture_data)

            self.msleep(50)  # ~20 FPS

    def finger_closed(self, lm, tip, pip):
        return lm[tip].y > lm[pip].y

    def thumb_flex(self, lm):
        mcp = lm[2]
        ip = lm[3]
        tip = lm[4]

        mcp_to_ip_x = mcp.x - ip.x
        mcp_to_ip_y = mcp.y - ip.y
        tip_to_ip_x = tip.x - ip.x
        tip_to_ip_y = tip.y - ip.y

        base_angle = math.degrees(
            math.atan2(tip_to_ip_y, tip_to_ip_x) -
            math.atan2(mcp_to_ip_y, mcp_to_ip_x)
        )
        joint_angle = abs(base_angle)
        if joint_angle > 180:
            joint_angle = 360 - joint_angle

        if joint_angle < 145:
            state = 180
        elif joint_angle > 160:
            state = 0
        else:
            state = self.prev_thumb_bend

        self.prev_thumb_bend = state
        return state

    def thumb_rotation(self, lm):
        thumb_tip = lm[4]
        wrist = lm[0]
        dx = thumb_tip.x - wrist.x

        if dx > 0.05:
            state = 1  # OPEN
        elif dx < -0.05:
            state = 0  # CLOSE
        else:
            state = self.prev_thumb_state  # HOLD

        self.prev_thumb_state = state
        return 180 if state == 1 else 90

    def wrist_rotation(self, lm):
        wrist = lm[0]
        index_base = lm[5]

        dx = index_base.x - wrist.x
        dy = wrist.y - index_base.y

        angle = math.degrees(math.atan2(dx, dy))

        # LIMIT RANGE (reduce noise)
        angle = max(-40, min(40, angle))

        # MAP → SERVO
        target = int((angle + 40) * (180 / 80))

        # SMOOTHING
        wrist_angle = int(self.prev_wrist * 0.85 + target * 0.15)
        self.prev_wrist = wrist_angle

        return wrist_angle

    def stop(self):
        if not MEDIAPIPE_AVAILABLE:
            return
        self.running = False
        if hasattr(self, 'cap'):
            self.cap.release()
        self.wait()
