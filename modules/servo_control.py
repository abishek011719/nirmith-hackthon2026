from dataclasses import dataclass
from time import monotonic


SERVO_ORDER = (
    "thumb",
    "index",
    "middle",
    "ring",
    "pinky",
    "wrist",
    "thumb_rotate",
    "elbow",
)

VISION_SERVOS = ("index", "middle", "ring", "pinky", "thumb_rotate")

SERVO_LIMITS = {
    "thumb": (0, 180),
    "index": (0, 180),
    "middle": (0, 180),
    "ring": (0, 180),
    "pinky": (0, 180),
    "wrist": (0, 180),
    "thumb_rotate": (90, 180),
    "elbow": (0, 180),
}

DEFAULT_POSE = {
    "thumb": 0,
    "index": 0,
    "middle": 0,
    "ring": 0,
    "pinky": 0,
    "wrist": 90,
    "thumb_rotate": 90,
    "elbow": 90,
}

SERVO_DISPLAY_NAMES = {
    "thumb": "Thumb",
    "index": "Index",
    "middle": "Middle",
    "ring": "Ring",
    "pinky": "Pinky",
    "wrist": "Wrist",
    "thumb_rotate": "Thumb Rotate",
    "elbow": "Elbow",
}

SERVO_AXIS_CODES = {
    "thumb": "T",
    "index": "I",
    "middle": "M",
    "ring": "R",
    "pinky": "K",
    "wrist": "W",
    "thumb_rotate": "O",
    "elbow": "E",
}

AXIS_CODE_TO_SERVO = {code: servo for servo, code in SERVO_AXIS_CODES.items()}
AXIS_CODE_TO_SERVO["P"] = "pinky"

SERVO_ALIASES = {
    "t": "thumb",
    "thumb": "thumb",
    "i": "index",
    "index": "index",
    "m": "middle",
    "middle": "middle",
    "r": "ring",
    "ring": "ring",
    "k": "pinky",
    "p": "pinky",
    "pinky": "pinky",
    "little": "pinky",
    "w": "wrist",
    "wrist": "wrist",
    "o": "thumb_rotate",
    "thumb_rotate": "thumb_rotate",
    "thumbrotate": "thumb_rotate",
    "thumb_rotation": "thumb_rotate",
    "thumbrotation": "thumb_rotate",
    "thumb-rotate": "thumb_rotate",
    "inside_thumb": "thumb_rotate",
    "inner_thumb": "thumb_rotate",
    "thumb_inside": "thumb_rotate",
    "e": "elbow",
    "elbow": "elbow",
}


@dataclass
class SafeServoCommand:
    servo: str
    requested: int
    clamped: int
    command: str
    source: str
    should_send: bool
    reason: str = ""

    @property
    def log_line(self):
        sent = self.clamped if self.should_send else f"skipped:{self.reason or 'unchanged'}"
        return (
            f"source={self.source} servo={self.servo} "
            f"requested={self.requested} clamped={self.clamped} sent={sent}"
        )


@dataclass
class SafePoseCommand:
    requested_values: list
    clamped_values: list
    source: str
    should_send: bool
    reason: str = ""

    @property
    def log_line(self):
        sent = self.clamped_values if self.should_send else f"skipped:{self.reason or 'unchanged'}"
        return (
            f"source={self.source} pose_requested={self.requested_values} "
            f"pose_clamped={self.clamped_values} sent={sent}"
        )


def normalize_servo_name(name):
    key = str(name).strip().replace(" ", "_").replace("-", "_").lower()
    return SERVO_ALIASES.get(key)


def coerce_angle(value):
    try:
        return int(round(float(value)))
    except (TypeError, ValueError):
        return 0


def clamp_angle(servo, angle):
    servo_id = normalize_servo_name(servo)
    if servo_id is None:
        raise ValueError(f"Unknown servo name: {servo}")

    requested = coerce_angle(angle)
    low, high = SERVO_LIMITS[servo_id]
    return max(low, min(high, requested))


class ServoSafetyController:
    def __init__(self):
        self.last_sent = {}
        self.last_sent_at = {}
        self.last_pose = None
        self.last_pose_sent_at = 0.0

    def reset_tracking(self):
        self.last_sent.clear()
        self.last_sent_at.clear()
        self.last_pose = None
        self.last_pose_sent_at = 0.0

    def default_pose_list(self):
        return [DEFAULT_POSE[servo] for servo in SERVO_ORDER]

    def _deadband_for(self, servo, source):
        source_key = str(source).lower()
        if source_key in {"slider", "vision"}:
            return 0
        if source_key == "gesture":
            return 2 if servo == "wrist" else 0
        return 1

    def _min_interval_for(self, servo, source):
        source_key = str(source).lower()
        if source_key == "vision":
            return 0.045 if servo == "index" else 0.05
        if source_key == "gesture":
            return 0.035 if servo == "index" else 0.05
        if source_key == "slider":
            return 0.0
        return 0.0

    def prepare_servo_command(self, servo, angle, source="control", force=False):
        servo_id = normalize_servo_name(servo)
        if servo_id is None:
            raise ValueError(f"Unknown servo name: {servo}")

        requested = coerce_angle(angle)
        clamped = clamp_angle(servo_id, requested)
        command = f"{servo_id},{clamped}"

        now = monotonic()
        previous = self.last_sent.get(servo_id)
        if not force and previous is not None:
            deadband = self._deadband_for(servo_id, source)
            if abs(clamped - previous) <= deadband:
                return SafeServoCommand(
                    servo=servo_id,
                    requested=requested,
                    clamped=clamped,
                    command=command,
                    source=source,
                    should_send=False,
                    reason="duplicate",
                )

            min_interval = self._min_interval_for(servo_id, source)
            if min_interval > 0 and now - self.last_sent_at.get(servo_id, 0.0) < min_interval:
                return SafeServoCommand(
                    servo=servo_id,
                    requested=requested,
                    clamped=clamped,
                    command=command,
                    source=source,
                    should_send=False,
                    reason="rate_limited",
                )

        return SafeServoCommand(
            servo=servo_id,
            requested=requested,
            clamped=clamped,
            command=command,
            source=source,
            should_send=True,
        )

    def record_servo_sent(self, safe_command):
        self.last_sent[safe_command.servo] = safe_command.clamped
        self.last_sent_at[safe_command.servo] = monotonic()

    def normalize_pose(self, values):
        if isinstance(values, dict):
            requested = [
                coerce_angle(values.get(servo, self.last_sent.get(servo, DEFAULT_POSE[servo])))
                for servo in SERVO_ORDER
            ]
        else:
            requested = [coerce_angle(value) for value in values]
            while len(requested) < len(SERVO_ORDER):
                servo = SERVO_ORDER[len(requested)]
                requested.append(self.last_sent.get(servo, DEFAULT_POSE[servo]))
            requested = requested[: len(SERVO_ORDER)]

        clamped = [
            clamp_angle(servo, requested[index])
            for index, servo in enumerate(SERVO_ORDER)
        ]
        return requested, clamped

    def prepare_pose_command(self, values, source="control", force=False):
        requested, clamped = self.normalize_pose(values)
        now = monotonic()

        if not force and self.last_pose is not None:
            changed = False
            for index, servo in enumerate(SERVO_ORDER):
                if abs(clamped[index] - self.last_pose[index]) > self._deadband_for(servo, source):
                    changed = True
                    break

            if not changed:
                return SafePoseCommand(requested, clamped, source, False, "unchanged")

            source_key = str(source).lower()
            min_interval = 0.035 if source_key == "gesture" else 0.05 if source_key == "vision" else 0.0
            if min_interval > 0 and now - self.last_pose_sent_at < min_interval:
                return SafePoseCommand(requested, clamped, source, False, "rate_limited")

        return SafePoseCommand(requested, clamped, source, True)

    def record_pose_sent(self, safe_pose):
        self.last_pose = list(safe_pose.clamped_values)
        self.last_pose_sent_at = monotonic()
        for servo, value in zip(SERVO_ORDER, safe_pose.clamped_values):
            self.last_sent[servo] = value
            self.last_sent_at[servo] = self.last_pose_sent_at
