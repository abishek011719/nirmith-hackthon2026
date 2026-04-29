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
        self.pending_thumb_state = 0
        self.pending_thumb_count = 0
        self.prev_thumb_bend = 0
        self.prev_wrist = 90
        self.prev_finger_states = {
            "index": 0,
            "middle": 0,
            "ring": 0,
            "pinky": 0,
        }
        self.pending_finger_states = dict(self.prev_finger_states)
        self.pending_finger_counts = {name: 0 for name in self.prev_finger_states}
        self.last_emitted_gesture = None
        self.last_thumb_debug_state = None
        self.last_thumb_debug_at = 0.0
        
        # Control zone dimensions
        self.zone_x1 = 0
        self.zone_y1 = 0
        self.zone_x2 = 0
        self.zone_y2 = 0

    def _debounce_binary_state(self, name, candidate, stable_frames=2):
        current = self.prev_finger_states[name]
        pending = self.pending_finger_states[name]

        if candidate == current:
            self.pending_finger_states[name] = candidate
            self.pending_finger_counts[name] = 0
            return current

        if candidate == pending:
            self.pending_finger_counts[name] += 1
        else:
            self.pending_finger_states[name] = candidate
            self.pending_finger_counts[name] = 1

        if self.pending_finger_counts[name] >= stable_frames:
            self.prev_finger_states[name] = candidate
            self.pending_finger_states[name] = candidate
            self.pending_finger_counts[name] = 0

        return self.prev_finger_states[name]

    def _debounce_thumb_state(self, candidate, stable_frames=2):
        if candidate == self.prev_thumb_state:
            self.pending_thumb_state = candidate
            self.pending_thumb_count = 0
            return self.prev_thumb_state

        if candidate == self.pending_thumb_state:
            self.pending_thumb_count += 1
        else:
            self.pending_thumb_state = candidate
            self.pending_thumb_count = 1

        if self.pending_thumb_count >= stable_frames:
            self.prev_thumb_state = candidate
            self.pending_thumb_state = candidate
            self.pending_thumb_count = 0

        return self.prev_thumb_state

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
                        index = self._debounce_binary_state(
                            "index",
                            int(self.finger_closed(lm, 8, 6, margin=0.025, previous=self.prev_finger_states["index"])),
                            stable_frames=2,
                        )
                        middle = self._debounce_binary_state(
                            "middle",
                            int(self.finger_closed(lm, 12, 10, previous=self.prev_finger_states["middle"]))
                        )
                        ring = self._debounce_binary_state(
                            "ring",
                            int(self.finger_closed(lm, 16, 14, previous=self.prev_finger_states["ring"]))
                        )
                        pinky = self._debounce_binary_state(
                            "pinky",
                            int(self.finger_closed(lm, 20, 18, previous=self.prev_finger_states["pinky"]))
                        )

                        # THUMB
                        thumb_bend = self.thumb_flex(lm)
                        thumb_rot_live = self.thumb_rotation(lm)
                        thumb_rot = 180 if thumb_rot_live else 90

                        # WRIST
                        wrist_angle = self.wrist_rotation(lm)

                        gesture_data = {
                            'thumb_bend': thumb_bend,
                            'index': index,
                            'middle': middle,
                            'ring': ring,
                            'pinky': pinky,
                            'thumb_rotate_live': thumb_rot_live,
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
                            f"Thumb:{thumb_bend} thumb_state:{thumb_rot_live} thumb_rotate:{thumb_rot} Wrist:{wrist_angle}",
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
                            "Thumb open/close drives thumb_rotate only",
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
            if gesture_data and self._should_emit_gesture(gesture_data):
                self.last_emitted_gesture = {
                    "thumb_rotate_live": int(bool(gesture_data["thumb_rotate_live"])),
                    "index": int(bool(gesture_data["index"])),
                    "middle": int(bool(gesture_data["middle"])),
                    "ring": int(bool(gesture_data["ring"])),
                    "pinky": int(bool(gesture_data["pinky"])),
                    "wrist": int(gesture_data["wrist"]),
                }
                self.gesture_signal.emit(gesture_data)

            self.msleep(50)  # ~20 FPS

    def _should_emit_gesture(self, gesture_data):
        current = {
            "thumb_rotate_live": int(bool(gesture_data["thumb_rotate_live"])),
            "index": int(bool(gesture_data["index"])),
            "middle": int(bool(gesture_data["middle"])),
            "ring": int(bool(gesture_data["ring"])),
            "pinky": int(bool(gesture_data["pinky"])),
            "wrist": int(gesture_data["wrist"]),
        }
        if self.last_emitted_gesture is None:
            return True
        for name in ("thumb_rotate_live", "index", "middle", "ring", "pinky"):
            if current[name] != self.last_emitted_gesture.get(name):
                return True
        return abs(current["wrist"] - self.last_emitted_gesture.get("wrist", current["wrist"])) > 2

    def finger_closed(self, lm, tip, pip, margin=0.015, previous=0):
        tip_y = lm[tip].y
        pip_y = lm[pip].y

        if tip_y > pip_y + margin:
            return 1
        if tip_y < pip_y - margin:
            return 0
        return previous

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

        # Map the thumb bend smoothly so it still responds when the pose
        # sits between the old snap points.
        low = 135.0
        high = 165.0
        if joint_angle <= low:
            target = 180
        elif joint_angle >= high:
            target = 0
        else:
            target = int(round(180 - ((joint_angle - low) * 180 / (high - low))))

        state = int(self.prev_thumb_bend * 0.65 + target * 0.35)

        self.prev_thumb_bend = state
        return state

    def _distance(self, a, b):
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
        palm_width = max(self._distance(lm[5], lm[17]), 1e-4)
        palm_polygon = [(point.x, point.y) for point in palm_points]

        return {
            "inside_palm": int(self._point_inside_polygon((thumb_tip.x, thumb_tip.y), palm_polygon)),
            "tip_center_ratio": math.hypot(
                thumb_tip.x - palm_center_x,
                thumb_tip.y - palm_center_y,
            ) / palm_width,
            "tip_index_ratio": self._distance(thumb_tip, lm[5]) / palm_width,
            "tip_mcp_ratio": self._distance(thumb_tip, lm[2]) / palm_width,
        }

    def _log_thumb_detection(self, raw_state, stable_state, metrics):
        now = cv2.getTickCount() / cv2.getTickFrequency()
        changed = self.last_thumb_debug_state != stable_state
        if changed or now - self.last_thumb_debug_at >= 1.0:
            print(
                "source=gesture stage=mediapipe servo=thumb_rotate "
                f"thumb_raw_state={raw_state} thumb_state={stable_state} "
                f"inside_palm={metrics['inside_palm']} "
                f"tip_center_ratio={metrics['tip_center_ratio']:.2f} "
                f"tip_index_ratio={metrics['tip_index_ratio']:.2f} "
                f"tip_mcp_ratio={metrics['tip_mcp_ratio']:.2f}"
            )
            self.last_thumb_debug_state = stable_state
            self.last_thumb_debug_at = now

    def thumb_rotation(self, lm):
        metrics = self._thumb_open_close_metrics(lm)

        if self.prev_thumb_state:
            candidate = 0 if (
                not metrics["inside_palm"]
                and metrics["tip_center_ratio"] > 0.86
            ) else 1
        else:
            candidate = 1 if (
                metrics["inside_palm"]
                or metrics["tip_center_ratio"] < 0.68
            ) else 0

        stable_state = self._debounce_thumb_state(candidate, stable_frames=2)
        self._log_thumb_detection(candidate, stable_state, metrics)
        return stable_state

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
