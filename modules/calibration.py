from collections import deque
from dataclasses import dataclass
from time import monotonic

from PyQt5.QtCore import QTimer

from modules.servo_control import DEFAULT_POSE, SERVO_DISPLAY_NAMES, SERVO_LIMITS, clamp_angle


CALIBRATION_ENABLED_ON_STARTUP = True
CALIBRATION_REQUIRE_CONFIRMATION = True
CALIBRATION_SLOW_STEP_DEG = 3
CALIBRATION_SLOW_DELAY_MS = 20
CALIBRATION_FAST_STEP_DEG = 15
CALIBRATION_FAST_DELAY_MS = 8
CALIBRATION_HOLD_MS = 400
CALIBRATION_INCLUDE_NORMAL_THUMB = False
CALIBRATION_INCLUDE_WRIST_ELBOW = False
CALIBRATION_USE_CAMERA_OBSTRUCTION_CHECK = False

CALIBRATION_DEFAULT_ORDER = ("thumb_rotate", "index", "middle", "ring", "pinky")
CALIBRATION_OPTIONAL_THUMB = ("thumb",)
CALIBRATION_OPTIONAL_WRIST_ELBOW = ("wrist", "elbow")
CALIBRATION_INDEX_MAX_COMMANDS_PER_SECOND = 25


@dataclass
class SelfSyncCalibrationConfig:
    enabled_on_startup: bool = CALIBRATION_ENABLED_ON_STARTUP
    require_confirmation: bool = CALIBRATION_REQUIRE_CONFIRMATION
    slow_step_deg: int = CALIBRATION_SLOW_STEP_DEG
    slow_delay_ms: int = CALIBRATION_SLOW_DELAY_MS
    fast_step_deg: int = CALIBRATION_FAST_STEP_DEG
    fast_delay_ms: int = CALIBRATION_FAST_DELAY_MS
    hold_ms: int = CALIBRATION_HOLD_MS
    include_normal_thumb_in_calibration: bool = CALIBRATION_INCLUDE_NORMAL_THUMB
    include_wrist_elbow: bool = CALIBRATION_INCLUDE_WRIST_ELBOW
    use_camera_obstruction_check: bool = CALIBRATION_USE_CAMERA_OBSTRUCTION_CHECK


@dataclass
class CalibrationResult:
    servo_name: str
    min_angle: int
    max_angle: int
    status: str = "PENDING"
    obstruction: str = "unverified"
    slow_completed: bool = False
    fast_completed: bool = False
    skipped_fast: bool = False
    retry_count: int = 0
    reason: str = ""


@dataclass
class CalibrationAction:
    kind: str
    servo_name: str = ""
    angle: int = 0
    phase: str = ""
    delay_ms: int = 0
    description: str = ""


class SelfSyncCalibrationController:
    def __init__(
        self,
        send_servo_command,
        add_log,
        status_callback=None,
        report_callback=None,
        confirmation_callback=None,
        camera_check_callback=None,
        get_last_angles_callback=None,
        start_callback=None,
        stop_callback=None,
        config=None,
    ):
        self.send_servo_command = send_servo_command
        self.add_log = add_log
        self.status_callback = status_callback or (lambda _message: None)
        self.report_callback = report_callback or (lambda _report, _results: None)
        self.confirmation_callback = confirmation_callback
        self.camera_check_callback = camera_check_callback
        self.get_last_angles_callback = get_last_angles_callback or (lambda: {})
        self.start_callback = start_callback
        self.stop_callback = stop_callback
        self.config = config or SelfSyncCalibrationConfig()

        self.timer = QTimer()
        self.timer.setSingleShot(True)
        self.timer.timeout.connect(self._run_next_action)

        self.active = False
        self.aborted = False
        self.actions = deque()
        self.results = {}
        self.order = []
        self.last_planned_angles = {}
        self.last_commanded = {}
        self.index_command_times = deque()
        self.index_rate_warning_at = 0.0
        self.fast_pass_started = False

    def is_active(self):
        return self.active

    def run_self_sync_calibration(self, include_normal_thumb=None, include_wrist_elbow=None):
        if self.active:
            self.add_log("Self Sync Calibration is already running.", "warning")
            return False

        self.active = True
        self.aborted = False
        self.fast_pass_started = False
        self.actions.clear()
        self.results.clear()
        self.last_commanded.clear()
        self.index_command_times.clear()

        self.order = self._build_order(include_normal_thumb, include_wrist_elbow)
        self.last_planned_angles = self._initial_angles()
        for servo_name in self.order:
            min_angle, max_angle = self._servo_range(servo_name)
            self.results[servo_name] = CalibrationResult(servo_name, min_angle, max_angle)

        self.add_log("CALIBRATION_STARTED", "warning")
        self.status_callback("Calibration: Running slow pass")
        if self.start_callback:
            self.start_callback()

        for servo_name in self.order:
            self.calibrate_servo_slow(servo_name, *self._servo_range(servo_name))

        self.actions.append(CalibrationAction(kind="slow_done"))
        self.timer.start(0)
        return True

    def stop_self_sync_calibration(self, reason="CALIBRATION_ABORTED", show_report=True):
        if not self.active:
            return False

        self.aborted = True
        self.active = False
        self.timer.stop()
        self.actions.clear()
        self.add_log(reason, "error")
        self.status_callback("Calibration: Aborted")
        print(reason)
        if self.stop_callback:
            self.stop_callback(aborted=True)
        for result in self.results.values():
            if result.status in {"PENDING", "RUNNING"}:
                result.status = "ABORTED"
                result.reason = "aborted"
        if show_report:
            self.report_callback(self.generate_calibration_report(), self.results)
        return True

    def calibrate_servo_slow(self, servo_name, min_angle, max_angle):
        self._queue_move_servo_smooth(
            servo_name,
            min_angle,
            "slow",
            self.config.slow_step_deg,
            self.config.slow_delay_ms,
        )
        self._queue_hold(servo_name, "slow", min_angle)
        self._queue_move_servo_smooth(
            servo_name,
            max_angle,
            "slow",
            self.config.slow_step_deg,
            self.config.slow_delay_ms,
        )
        self._queue_hold(servo_name, "slow", max_angle)
        self._queue_move_servo_smooth(
            servo_name,
            min_angle,
            "slow",
            self.config.slow_step_deg,
            self.config.slow_delay_ms,
        )
        self._queue_hold(servo_name, "slow", min_angle)
        self.actions.append(CalibrationAction(kind="confirm", servo_name=servo_name))

    def calibrate_servo_fast(self, servo_name, min_angle, max_angle):
        self._queue_move_servo_smooth(
            servo_name,
            max_angle,
            "fast",
            self.config.fast_step_deg,
            self.config.fast_delay_ms,
        )
        self._queue_hold(servo_name, "fast", max_angle, hold_ms=max(120, self.config.hold_ms // 2))
        self._queue_move_servo_smooth(
            servo_name,
            min_angle,
            "fast",
            self.config.fast_step_deg,
            self.config.fast_delay_ms,
        )
        self._queue_hold(servo_name, "fast", min_angle, hold_ms=max(120, self.config.hold_ms // 2))

    def move_servo_smooth(self, servo_name, start, end, step, delay_ms, phase):
        for angle in self._smooth_angles(servo_name, start, end, step):
            self.actions.append(
                CalibrationAction(
                    kind="send",
                    servo_name=servo_name,
                    angle=angle,
                    phase=phase,
                    delay_ms=delay_ms,
                )
            )

    def check_obstruction_with_camera(self, servo_name):
        if not self.config.use_camera_obstruction_check:
            return None
        if not self.camera_check_callback:
            return None
        return self.camera_check_callback(servo_name, self.results[servo_name])

    def ask_user_obstruction_confirmation(self, servo_name):
        if not self.config.require_confirmation or not self.confirmation_callback:
            self.add_log(
                "Obstruction detection unavailable: no sensor/camera/user confirmation",
                "warning",
            )
            return "unverified"
        return self.confirmation_callback(servo_name)

    def generate_calibration_report(self):
        lines = ["Self Sync Calibration Report:"]
        for servo_name in self.order:
            result = self.results[servo_name]
            lines.append(
                f"- {servo_name}: {result.status}, min={result.min_angle}, max={result.max_angle}, "
                f"obstruction={result.obstruction}"
            )
        if any(result.status in {"POSSIBLE_OBSTRUCTION", "USER_MARKED_OBSTRUCTED"} for result in self.results.values()):
            lines.append("Inspect any servo marked possible before retrying or running the fast pass.")
        return "\n".join(lines)

    def _build_order(self, include_normal_thumb, include_wrist_elbow):
        include_thumb = (
            self.config.include_normal_thumb_in_calibration
            if include_normal_thumb is None
            else bool(include_normal_thumb)
        )
        include_optional_arm = (
            self.config.include_wrist_elbow
            if include_wrist_elbow is None
            else bool(include_wrist_elbow)
        )

        order = list(CALIBRATION_DEFAULT_ORDER)
        if include_thumb:
            order.extend(CALIBRATION_OPTIONAL_THUMB)
        if include_optional_arm:
            order.extend(CALIBRATION_OPTIONAL_WRIST_ELBOW)
        return order

    def _initial_angles(self):
        angles = dict(DEFAULT_POSE)
        try:
            angles.update(self.get_last_angles_callback() or {})
        except Exception as exc:
            self.add_log(f"Calibration could not read last known angles: {exc}", "warning")
        return {
            servo_name: clamp_angle(servo_name, angles.get(servo_name, DEFAULT_POSE[servo_name]))
            for servo_name in DEFAULT_POSE
        }

    def _servo_range(self, servo_name):
        low, high = SERVO_LIMITS[servo_name]
        return clamp_angle(servo_name, low), clamp_angle(servo_name, high)

    def _queue_move_servo_smooth(self, servo_name, target, phase, step, delay_ms):
        start = self.last_planned_angles.get(servo_name, DEFAULT_POSE[servo_name])
        target = clamp_angle(servo_name, target)
        self.move_servo_smooth(servo_name, start, target, step, delay_ms, phase)
        self.last_planned_angles[servo_name] = target

    def _queue_hold(self, servo_name, phase, angle, hold_ms=None):
        self.actions.append(
            CalibrationAction(
                kind="hold",
                servo_name=servo_name,
                angle=clamp_angle(servo_name, angle),
                phase=phase,
                delay_ms=self.config.hold_ms if hold_ms is None else hold_ms,
            )
        )

    def _smooth_angles(self, servo_name, start, end, step):
        start = clamp_angle(servo_name, start)
        end = clamp_angle(servo_name, end)
        step = max(1, abs(int(step)))

        if start == end:
            return [end]

        direction = 1 if end > start else -1
        angles = []
        current = start
        while current != end:
            current += step * direction
            if direction > 0:
                current = min(current, end)
            else:
                current = max(current, end)
            angles.append(clamp_angle(servo_name, current))
        return angles

    def _run_next_action(self):
        if not self.active or self.aborted:
            return

        if not self.actions:
            self._finish_calibration()
            return

        action = self.actions.popleft()
        delay_ms = self._execute_action(action)
        if self.active and not self.aborted:
            self.timer.start(max(0, delay_ms))

    def _execute_action(self, action):
        if action.kind == "send":
            return self._execute_send_action(action)
        if action.kind == "hold":
            self.status_callback(
                f"Calibration: Running {action.phase} pass"
            )
            return action.delay_ms
        if action.kind == "confirm":
            self._confirm_servo(action.servo_name)
            return 0
        if action.kind == "slow_done":
            self._start_fast_pass()
            return 0
        if action.kind == "fast_done":
            self._return_to_safe_position()
            return 0
        if action.kind == "safe_done":
            self._finish_calibration()
            return 0
        return 0

    def _execute_send_action(self, action):
        result = self.results.get(action.servo_name)
        if result and result.status == "PENDING":
            result.status = "RUNNING"

        if action.servo_name == "index" and self._index_rate_limited():
            now = monotonic()
            if now - self.index_rate_warning_at >= 1.0:
                self.index_rate_warning_at = now
                self.add_log(
                    f"index_commands_per_second={self._index_commands_per_second()}; throttling calibration index commands.",
                    "warning",
                )
            self.actions.appendleft(action)
            return max(action.delay_ms, 40)

        sent_info = self._send_single_step(action.phase, action.servo_name, action.angle)
        if action.servo_name == "index" and sent_info.get("sent_command", False):
            self.index_command_times.append(monotonic())
            cps = self._index_commands_per_second()
            print(f"source=calibration metric=index_commands_per_second value={cps}")
            if cps > CALIBRATION_INDEX_MAX_COMMANDS_PER_SECOND:
                self.add_log(
                    f"index_commands_per_second={cps}; throttling calibration index commands.",
                    "warning",
                )
                return max(action.delay_ms, 40)

        if result and action.phase == "slow":
            result.slow_completed = True
        elif result and action.phase == "fast":
            result.fast_completed = True
        return action.delay_ms

    def _send_single_step(self, phase, servo_name, target):
        clamped_target = clamp_angle(servo_name, target)
        previous = self.last_commanded.get(servo_name)
        if previous == clamped_target:
            line = (
                f"source=calibration phase={phase} servo={servo_name} "
                f"target={target} sent=skipped duplicate=true"
            )
            print(line)
            return {"ok": True, "clamped": clamped_target, "sent_command": False, "skipped": True}

        self.status_callback(
            f"Calibration {phase}: {SERVO_DISPLAY_NAMES[servo_name]} -> {clamped_target} degrees."
        )
        info = self.send_servo_command(servo_name, clamped_target)
        if not isinstance(info, dict):
            info = {"ok": bool(info), "clamped": clamped_target, "sent_command": bool(info)}

        sent = info.get("sent", clamped_target if info.get("ok") else "failed")
        skipped = str(info.get("skipped", False)).lower()
        line = (
            f"source=calibration phase={phase} servo={servo_name} "
            f"target={target} sent={sent} skipped={skipped}"
        )
        print(line)
        self.add_log(line, "info" if info.get("ok") else "error")

        if info.get("ok"):
            self.last_commanded[servo_name] = clamped_target
        else:
            result = self.results.get(servo_name)
            if result:
                result.status = "UNVERIFIED"
                result.reason = "command_failed"
        return info

    def _index_rate_limited(self):
        return self._index_commands_per_second() >= CALIBRATION_INDEX_MAX_COMMANDS_PER_SECOND

    def _index_commands_per_second(self):
        now = monotonic()
        while self.index_command_times and now - self.index_command_times[0] > 1.0:
            self.index_command_times.popleft()
        return len(self.index_command_times)

    def _confirm_servo(self, servo_name):
        result = self.results[servo_name]

        camera_result = self.check_obstruction_with_camera(servo_name)
        if camera_result in {"not_detected", "possible"}:
            result.obstruction = camera_result
            result.status = "POSSIBLE_OBSTRUCTION" if camera_result == "possible" else "PASS"
            if camera_result == "possible":
                result.skipped_fast = True
                result.reason = "camera_possible_obstruction"
                self.status_callback("Calibration: Failed / Obstruction marked")
            self._log_result(result)
            return

        answer = self.ask_user_obstruction_confirmation(servo_name)
        if answer == "abort":
            if self.active:
                self.stop_self_sync_calibration("CALIBRATION_ABORTED", show_report=True)
            return
        if answer == "retry":
            result.retry_count += 1
            result.status = "PENDING"
            result.reason = "retry_requested"
            self.add_log(f"Calibration retry requested for {servo_name}.", "warning")
            retry_actions = deque()
            old_actions = self.actions
            self.actions = retry_actions
            self.calibrate_servo_slow(servo_name, result.min_angle, result.max_angle)
            self.actions = retry_actions + old_actions
            return

        if answer == "obstructed":
            result.status = "USER_MARKED_OBSTRUCTED"
            result.obstruction = "possible"
            result.skipped_fast = True
            result.reason = "user_marked_obstructed"
            self.status_callback("Calibration: Failed / Obstruction marked")
            self.add_log(
                f"source=calibration servo={servo_name} reason=possible_obstruction recommendation=mechanical_inspection",
                "warning",
            )
        elif answer == "skip":
            result.status = "UNVERIFIED"
            result.obstruction = "unverified"
            result.skipped_fast = True
            result.reason = "user_skipped"
        elif answer == "yes":
            result.status = "PASS"
            result.obstruction = "not_detected"
        else:
            result.status = "UNVERIFIED"
            result.obstruction = "unverified"
            result.reason = "no_feedback_available"

        self._log_result(result)

    def _start_fast_pass(self):
        if not self.active:
            return
        self.fast_pass_started = True
        self.status_callback("Calibration: Running fast pass")
        self.add_log("CALIBRATION_FAST_PASS_STARTED", "warning")

        for servo_name in self.order:
            result = self.results[servo_name]
            if result.obstruction == "possible" or result.skipped_fast or result.status in {
                "POSSIBLE_OBSTRUCTION",
                "USER_MARKED_OBSTRUCTED",
                "UNVERIFIED",
                "ABORTED",
            }:
                result.skipped_fast = True
                self.add_log(
                    f"source=calibration phase=fast servo={servo_name} skipped=true reason={result.reason or 'not_safe'}",
                    "warning",
                )
                continue
            self.calibrate_servo_fast(servo_name, result.min_angle, result.max_angle)

        self.actions.append(CalibrationAction(kind="fast_done"))

    def _return_to_safe_position(self):
        self.status_callback("Calibration: Returning safe open")
        self.add_log("CALIBRATION_SAFE_RETURN_STARTED", "warning")

        for servo_name in self.order:
            target = DEFAULT_POSE[servo_name]
            phase = "safe_return"
            self.actions.append(
                CalibrationAction(
                    kind="send",
                    servo_name=servo_name,
                    angle=target,
                    phase=phase,
                    delay_ms=max(self.config.slow_delay_ms, 20),
                )
            )
        self.actions.append(CalibrationAction(kind="safe_done"))

    def _finish_calibration(self):
        if not self.active:
            return
        self.active = False
        self.timer.stop()
        for result in self.results.values():
            if result.status == "RUNNING":
                result.status = "PASS"
            self._log_result(result)
        self.add_log("CALIBRATION_COMPLETED", "success")
        self.status_callback("Calibration: Completed")
        if self.stop_callback:
            self.stop_callback(aborted=False)
        self.report_callback(self.generate_calibration_report(), self.results)

    def _log_result(self, result):
        line = (
            f"source=calibration result servo={result.servo_name} "
            f"status={result.status} obstruction={result.obstruction}"
        )
        print(line)
        self.add_log(line, "success" if result.status == "PASS" else "warning")
