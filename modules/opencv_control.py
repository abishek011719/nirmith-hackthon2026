import cv2
try:
    import mediapipe as mp
    MEDIAPIPE_AVAILABLE = True
except ImportError:
    MEDIAPIPE_AVAILABLE = False
    print("MediaPipe not available. OpenCV control will be disabled.")
import math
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
        self.last_thumb_debug_state = None
        self.last_thumb_debug_at = 0.0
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

    def _landmark_distance(self, a, b):
        return math.hypot(a.x - b.x, a.y - b.y)

    def _point_inside_polygon(self, point, polygon):
        x, y = point
        inside = False
        j = len(polygon) - 1
        for i in range(len(polygon)):
            xi, yi = polygon[i]
            xj, yj = polygon[j]
            intersects = ((yi > y) != (yj > y)) and (
                x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-9) + xi
            )
            if intersects:
                inside = not inside
            j = i
        return inside

    def _thumb_open_close_metrics(self, lm):
        thumb_tip = lm[4]
        palm_points = [lm[index] for index in (0, 5, 9, 13, 17)]
        palm_center_x = sum(point.x for point in palm_points) / len(palm_points)
        palm_center_y = sum(point.y for point in palm_points) / len(palm_points)
        palm_width = max(self._landmark_distance(lm[5], lm[17]), 1e-4)
        palm_polygon = [(point.x, point.y) for point in palm_points]

        return {
            "inside_palm": int(self._point_inside_polygon((thumb_tip.x, thumb_tip.y), palm_polygon)),
            "tip_center_ratio": math.hypot(
                thumb_tip.x - palm_center_x,
                thumb_tip.y - palm_center_y,
            ) / palm_width,
            "tip_index_ratio": self._landmark_distance(thumb_tip, lm[5]) / palm_width,
            "tip_mcp_ratio": self._landmark_distance(thumb_tip, lm[2]) / palm_width,
        }

    def _log_thumb_detection(self, raw_state, stable_state, metrics):
        now = monotonic()
        changed = self.last_thumb_debug_state != stable_state
        if changed or now - self.last_thumb_debug_at >= 1.0:
            print(
                "source=vision stage=mediapipe servo=thumb_rotate "
                f"thumb_raw_state={raw_state} thumb_state={stable_state} "
                f"inside_palm={metrics['inside_palm']} "
                f"tip_center_ratio={metrics['tip_center_ratio']:.2f} "
                f"tip_index_ratio={metrics['tip_index_ratio']:.2f} "
                f"tip_mcp_ratio={metrics['tip_mcp_ratio']:.2f}"
            )
            self.last_thumb_debug_state = stable_state
            self.last_thumb_debug_at = now

    def _thumb_rotate_state(self, lm):
        metrics = self._thumb_open_close_metrics(lm)
        current = self.last_states["thumb_rotate"]

        if current:
            candidate = 0 if (
                not metrics["inside_palm"]
                and metrics["tip_center_ratio"] > 0.86
            ) else 1
        else:
            candidate = 1 if (
                metrics["inside_palm"]
                or metrics["tip_center_ratio"] < 0.68
            ) else 0

        stable_state = self._debounce_state("thumb_rotate", candidate, stable_frames=2)
        self._log_thumb_detection(candidate, stable_state, metrics)
        return stable_state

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
                    thumb_state = states["thumb_rotate"]
                    thumb_angle = 180 if thumb_state else 90
                    mode_overlay = f"Vision active=1 thumb_state={thumb_state} thumb_rotate_angle={thumb_angle}"
                    overlay = " ".join(overlay_parts)
                else:
                    thumb_state = previous_states["thumb_rotate"]
                    thumb_angle = 180 if thumb_state else 90
                    mode_overlay = f"Vision active=0 thumb_state={thumb_state} thumb_rotate_angle={thumb_angle}"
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
                    mode_overlay,
                    (10, 62),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    (255, 220, 80) if tracking else (80, 160, 255),
                    1,
                )
                cv2.putText(
                    frame,
                    overlay,
                    (10, 88),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.44,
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
