import cv2
try:
    import mediapipe as mp
    MEDIAPIPE_AVAILABLE = True
except ImportError:
    MEDIAPIPE_AVAILABLE = False
    print("MediaPipe not available. OpenCV control will be disabled.")
from time import monotonic
from PyQt5.QtCore import QThread, pyqtSignal
from PyQt5.QtGui import QPixmap, QImage

class OpenCVController(QThread):
    frame_signal = pyqtSignal(QPixmap)
    angles_signal = pyqtSignal(dict)

    def __init__(self):
        super().__init__()
        self.running = False
        self.camera_ready = False
        self.vision_servo_names = ["index", "middle", "ring", "pinky", "thumb_rotate"]
        self.last_states = {
            "index": 0,
            "middle": 0,
            "ring": 0,
            "pinky": 0,
            "thumb_rotate": 0,
        }
        self.pending_states = dict(self.last_states)
        self.pending_counts = {name: 0 for name in self.last_states}
        self.last_emit_at = 0.0
        self.min_emit_interval = 0.055
        self.emitted_once = False
        self.lost_frames = 0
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
        self.camera_ready = True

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

    def _debounce_state(self, name, candidate, stable_frames=2):
        current = self.last_states[name]
        pending = self.pending_states[name]

        if candidate == current:
            self.pending_states[name] = candidate
            self.pending_counts[name] = 0
            return current

        if candidate == pending:
            self.pending_counts[name] += 1
        else:
            self.pending_states[name] = candidate
            self.pending_counts[name] = 1

        if self.pending_counts[name] >= stable_frames:
            self.last_states[name] = candidate
            self.pending_states[name] = candidate
            self.pending_counts[name] = 0

        return self.last_states[name]

    def _finger_state(self, lm, name, tip_idx, pip_idx, margin=0.025):
        tip_y = lm[tip_idx].y
        pip_y = lm[pip_idx].y
        current = self.last_states[name]

        # Hysteresis: once closed, require a cleaner open pose before flipping.
        if current:
            candidate = 0 if tip_y < pip_y - margin else 1
        else:
            candidate = 1 if tip_y > pip_y + margin else 0

        return self._debounce_state(name, candidate, stable_frames=2)

    def _thumb_rotate_state(self, lm):
        thumb_tip = lm[4]
        wrist = lm[0]
        dx = thumb_tip.x - wrist.x
        current = self.last_states["thumb_rotate"]

        if current:
            candidate = 0 if dx < 0.02 else 1
        else:
            candidate = 1 if dx > 0.06 else 0

        return self._debounce_state("thumb_rotate", candidate, stable_frames=2)

    def run(self):
        if not MEDIAPIPE_AVAILABLE or not self.camera_ready:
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

                previous_states = dict(self.last_states)
                states = dict(self.last_states)
                tracking = False
                if results.multi_hand_landmarks:
                    for hand_landmarks in results.multi_hand_landmarks:
                        self.mp_draw.draw_landmarks(frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
                        try:
                            states = self.calculate_states(hand_landmarks)
                            tracking = True
                            self.lost_frames = 0
                        except Exception as e:
                            print(f"Error calculating vision states: {e}")
                            states = dict(self.last_states)
                else:
                    self.lost_frames += 1

                if tracking:
                    overlay_parts = []
                    for name in self.vision_servo_names:
                        if name == "thumb_rotate":
                            angle = 180 if states[name] else 90
                            overlay_parts.append(f"thumb_rotate state={states[name]} angle={angle}")
                        else:
                            angle = 180 if states[name] else 0
                            overlay_parts.append(f"{name} state={states[name]} angle={angle}")
                    overlay = " ".join(overlay_parts)
                else:
                    overlay = f"NO HAND - holding last safe states {previous_states}"
                cv2.putText(
                    frame,
                    "Vision states: fingers 0/180, thumb_rotate 0=>90 1=>180",
                    (10, 32),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (80, 255, 160),
                    2,
                )
                cv2.putText(
                    frame,
                    overlay,
                    (10, 62),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    (255, 220, 80) if tracking else (80, 160, 255),
                    1,
                )

                # Emit frame
                try:
                    height, width, channel = frame.shape
                    bytes_per_line = 3 * width
                    q_img = QImage(frame.data, width, height, bytes_per_line, QImage.Format_RGB888).rgbSwapped()
                    pixmap = QPixmap.fromImage(q_img)
                    self.frame_signal.emit(pixmap)
                except Exception as e:
                    print(f"Error processing frame: {e}")

                # Emit only changed binary states. On tracking loss we hold
                # locally and do not send fallback jumps to the servos.
                now = monotonic()
                should_emit = tracking and (not self.emitted_once or states != previous_states)
                if should_emit and now - self.last_emit_at >= self.min_emit_interval:
                    self.angles_signal.emit(states)
                    self.emitted_once = True
                    self.last_emit_at = now

            except Exception as e:
                print(f"OpenCV error: {e}")
                self.msleep(500)  # Wait longer on error

            self.msleep(30)  # ~30 FPS

    def calculate_states(self, landmarks):
        lm = landmarks.landmark

        return {
            "index": self._finger_state(lm, "index", 8, 6, margin=0.03),
            "middle": self._finger_state(lm, "middle", 12, 10),
            "ring": self._finger_state(lm, "ring", 16, 14),
            "pinky": self._finger_state(lm, "pinky", 20, 18),
            "thumb_rotate": self._thumb_rotate_state(lm),
        }

    def stop(self):
        if not MEDIAPIPE_AVAILABLE:
            return
        self.running = False
        if hasattr(self, "cap") and self.cap:
            self.cap.release()
        self.wait()
