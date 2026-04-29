import sys
import os
from collections import deque
from datetime import datetime
from time import monotonic

# Add parent directory to Python path to enable module imports
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

# Import MediaPipe-powered modules before PyQt on this Windows setup.
from modules.communication import SerialCommunicator, WiFiCommunicator, get_available_com_ports
from modules.hand_gesture_control import (
    HandGestureController,
    MEDIAPIPE_AVAILABLE as GESTURE_MEDIAPIPE,
)
from modules.opencv_control import MEDIAPIPE_AVAILABLE, OpenCVController
from modules.servo_control import (
    AXIS_CODE_TO_SERVO,
    DEFAULT_POSE,
    SERVO_AXIS_CODES,
    SERVO_DISPLAY_NAMES,
    SERVO_LIMITS,
    SERVO_ORDER,
    VISION_SERVOS,
    ServoSafetyController,
    normalize_servo_name,
)

from PyQt5.QtCore import QSettings, Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QAction,
    QCheckBox,
    QComboBox,
    QDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSlider,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from modules.calibration import SelfSyncCalibrationConfig, SelfSyncCalibrationController


class MainWindow(QMainWindow):
    SERIAL_AXIS_CODES = [SERVO_AXIS_CODES[servo] for servo in SERVO_ORDER]

    def __init__(self):
        super().__init__()
        self.servo_ids = list(SERVO_ORDER)
        self.servo_names = [SERVO_DISPLAY_NAMES[servo] for servo in self.servo_ids]
        self.servo_safety = ServoSafetyController()
        self.serial_communicator = None
        self.wifi_communicator = None
        self.device_name = "BlackNox-Hand"
        self.opencv_controller = None
        self.gesture_controller = None
        self.metric_labels = {}
        self.slider_value_labels = []
        self.sliders = []
        self.manual_control_widgets = []
        self.last_auto_log_ts = 0.0
        self.last_gesture_log_ts = 0.0
        self.last_gesture_states = {}
        self.index_command_times = deque()
        self.last_index_rate_log_ts = 0.0
        self.active_motion_source = None
        self.last_vision_states = {}
        self.pending_status_context = ""
        self.health_bpm = 0
        self.health_spo2 = 0
        self.finger_present = False
        self.buzzer_enabled = False
        self.health_live_enabled = False
        self.show_mode_active = False
        self.show_mode_step_index = 0
        self.show_mode_cycle_count = 0
        self.show_mode_sequence = [
            {
                "title": "Grand Opening",
                "detail": "Open palm with a centered wrist to welcome the audience.",
                "pose": [0, 0, 0, 0, 0, 90, 90, 90],
                "delay_ms": 700,
            },
            {
                "title": "Thumb Rotation Reveal",
                "detail": "Rotate the thumb platform to show the extra servo channel.",
                "pose": [0, 0, 0, 0, 0, 90, 170, 90],
                "delay_ms": 700,
            },
            {
                "title": "Power Grip",
                "detail": "Close every finger for a confident grasp pose.",
                "pose": [180, 180, 180, 180, 180, 95, 170, 90],
                "delay_ms": 850,
            },
            {
                "title": "Precision Tripod",
                "detail": "Show thumb, index, and middle working together for precision handling.",
                "pose": [180, 180, 180, 0, 0, 105, 160, 90],
                "delay_ms": 800,
            },
            {
                "title": "Point Gesture",
                "detail": "Highlight index isolation while the thumb stays engaged.",
                "pose": [120, 0, 180, 180, 180, 100, 150, 90],
                "delay_ms": 750,
            },
            {
                "title": "Wrist Sweep Left",
                "detail": "Sweep the wrist left for a stage-style presentation motion.",
                "pose": [0, 0, 0, 0, 0, 40, 110, 90],
                "delay_ms": 600,
            },
            {
                "title": "Wrist Sweep Right",
                "detail": "Sweep the wrist right and keep the hand open to feel expressive.",
                "pose": [0, 0, 0, 0, 0, 140, 110, 90],
                "delay_ms": 600,
            },
            {
                "title": "Finger Cascade",
                "detail": "Close fingers in a staged cascade pose for a premium demo look.",
                "pose": [0, 180, 140, 100, 60, 90, 150, 90],
                "delay_ms": 700,
            },
            {
                "title": "Hero Pose",
                "detail": "Finish centered with a strong thumb-rotation showcase.",
                "pose": [90, 35, 35, 35, 35, 90, 170, 90],
                "delay_ms": 950,
            },
        ]

        self.timer = QTimer()
        self.timer.timeout.connect(self.check_connections)
        self.serial_poll_timer = QTimer()
        self.serial_poll_timer.setInterval(120)
        self.serial_poll_timer.timeout.connect(self.process_serial_messages)
        self.show_mode_timer = QTimer()
        self.show_mode_timer.setSingleShot(True)
        self.show_mode_timer.timeout.connect(self.advance_show_mode)
        self.settings = QSettings("BlackNox", "ProstheticStudio")
        self.calibration_config = SelfSyncCalibrationConfig()
        self.calibration_config.enabled_on_startup = self.settings.value(
            "calibration/ask_on_startup",
            self.calibration_config.enabled_on_startup,
            type=bool,
        )
        self.calibration_config.include_normal_thumb_in_calibration = self.settings.value(
            "calibration/include_normal_thumb",
            self.calibration_config.include_normal_thumb_in_calibration,
            type=bool,
        )
        self.calibration_config.include_wrist_elbow = self.settings.value(
            "calibration/include_wrist_elbow",
            self.calibration_config.include_wrist_elbow,
            type=bool,
        )
        self.calibration_controller = SelfSyncCalibrationController(
            send_servo_command=self.send_calibration_servo_command,
            add_log=self.add_log,
            status_callback=self.update_calibration_status,
            report_callback=self.show_calibration_report,
            confirmation_callback=self.ask_user_obstruction_confirmation,
            camera_check_callback=self.check_obstruction_with_camera,
            get_last_angles_callback=self.get_last_servo_angles,
            start_callback=self.on_calibration_started,
            stop_callback=self.on_calibration_stopped,
            config=self.calibration_config,
        )

        self.setWindowTitle("BlackNox Prosthetic + Health Studio - Made by Abishek M.")
        self.setGeometry(90, 60, 1280, 860)
        self.setMinimumSize(1120, 740)
        self.setFont(QFont("Bahnschrift", 10))

        self.apply_premium_theme()
        self.init_ui()
        self.refresh_serial_ports(silent=True)
        self.update_manual_pose_preview()
        self.update_dashboard()
        self.add_log("Serial control studio ready. Connect your ESP32 to begin.", "success")

    def apply_premium_theme(self):
        self.setStyleSheet(
            """
            QMainWindow {
                background: #020103;
            }
            QWidget#AppRoot {
                background: qradialgradient(
                    cx: 0.5, cy: 0.02, radius: 1.3,
                    fx: 0.45, fy: 0.0,
                    stop: 0 #1a0f2b,
                    stop: 0.35 #0c0714,
                    stop: 0.78 #050307,
                    stop: 1 #010001
                );
                color: #f3ecff;
                font-family: "Bahnschrift SemiCondensed", "Trebuchet MS";
            }
            QDialog {
                background: #08050d;
                color: #f3ecff;
            }
            QScrollArea, QScrollArea > QWidget > QWidget {
                background: transparent;
                border: none;
            }
            QFrame#HeroCard {
                background: qlineargradient(
                    x1: 0, y1: 0, x2: 1, y2: 1,
                    stop: 0 #120a1d,
                    stop: 0.55 #09060f,
                    stop: 1 #191126
                );
                border: 1px solid #35224c;
                border-radius: 30px;
            }
            QFrame#PanelCard {
                background: qlineargradient(
                    x1: 0, y1: 0, x2: 1, y2: 1,
                    stop: 0 #0d0814,
                    stop: 1 #07040b
                );
                border: 1px solid #261733;
                border-radius: 24px;
            }
            QFrame#MetricCard {
                background: qlineargradient(
                    x1: 0, y1: 0, x2: 1, y2: 1,
                    stop: 0 #120b1c,
                    stop: 1 #08050d
                );
                border: 1px solid #2a1938;
                border-radius: 20px;
            }
            QFrame#SliderCard {
                background: #08050d;
                border: 1px solid #251632;
                border-radius: 18px;
            }
            QLabel#HeroEyebrow,
            QLabel#CardEyebrow,
            QLabel#MetricTitle,
            QLabel#TelemetryCaption {
                color: #c084fc;
                font-size: 11px;
                font-weight: 700;
                letter-spacing: 2px;
                text-transform: uppercase;
            }
            QLabel#HeroTitle {
                color: #fbf7ff;
                font-size: 34px;
                font-weight: 700;
            }
            QLabel#HeroSubtitle,
            QLabel#CardDescription,
            QLabel#MetricDetail,
            QLabel#ServoMeta {
                color: #a697bb;
                font-size: 13px;
            }
            QLabel#CardTitle {
                color: #f6f0ff;
                font-size: 24px;
                font-weight: 700;
            }
            QLabel#ModeValue {
                color: #b983ff;
                font-size: 28px;
                font-weight: 700;
            }
            QLabel#MetricValue {
                color: #f6f0ff;
                font-size: 24px;
                font-weight: 700;
            }
            QLabel#MetricValue[tone="online"] {
                color: #8ef0c7;
            }
            QLabel#MetricValue[tone="accent"] {
                color: #d9a7ff;
            }
            QLabel#MetricValue[tone="warning"] {
                color: #ffb7d6;
            }
            QLabel#MetricValue[tone="alert"] {
                color: #ff9a9a;
            }
            QLabel#TagPill {
                background: rgba(185, 131, 255, 0.08);
                border: 1px solid rgba(192, 132, 252, 0.28);
                border-radius: 14px;
                color: #efe4ff;
                padding: 6px 12px;
                font-size: 12px;
            }
            QLabel#StatusPill {
                min-width: 110px;
                padding: 8px 14px;
                border-radius: 15px;
                font-size: 12px;
                font-weight: 700;
                text-align: center;
            }
            QLabel#StatusPill[status="connected"] {
                color: #a9ffd7;
                background: rgba(33, 93, 66, 0.34);
                border: 1px solid #39795a;
            }
            QLabel#StatusPill[status="disconnected"] {
                color: #ffb2b2;
                background: rgba(98, 29, 44, 0.34);
                border: 1px solid #8e4058;
            }
            QLabel#StatusPill[status="warning"] {
                color: #efd4ff;
                background: rgba(84, 43, 121, 0.34);
                border: 1px solid #8b5cf6;
            }
            QLabel#ServoName {
                color: #f8f3ff;
                font-size: 16px;
                font-weight: 700;
            }
            QLabel#ServoValue {
                color: #d9a7ff;
                font-size: 26px;
                font-weight: 700;
            }
            QLabel#TelemetryValue {
                color: #f5efff;
                font-size: 15px;
                font-weight: 600;
            }
            QLabel#CameraSurface {
                background: qlineargradient(
                    x1: 0, y1: 0, x2: 1, y2: 1,
                    stop: 0 #040207,
                    stop: 1 #10091a
                );
                border: 1px dashed #533177;
                border-radius: 24px;
                color: #a89cbc;
                font-size: 15px;
                padding: 18px;
            }
            QComboBox,
            QLineEdit,
            QTextEdit {
                background: #05030a;
                border: 1px solid #2d1a40;
                border-radius: 16px;
                padding: 10px 12px;
                color: #f0e7ff;
                selection-background-color: #8b5cf6;
            }
            QComboBox:focus,
            QLineEdit:focus,
            QTextEdit:focus {
                border: 1px solid #a855f7;
            }
            QComboBox::drop-down {
                border: none;
                width: 28px;
            }
            QComboBox::down-arrow {
                image: none;
                border-left: 6px solid transparent;
                border-right: 6px solid transparent;
                border-top: 7px solid #d9a7ff;
                margin-right: 10px;
            }
            QPushButton {
                background: #120b1b;
                border: 1px solid #38224f;
                border-radius: 16px;
                color: #f7f1ff;
                padding: 11px 16px;
                font-size: 13px;
                font-weight: 700;
            }
            QPushButton:hover {
                background: #1b1128;
                border: 1px solid #60388b;
            }
            QPushButton:pressed {
                background: #09050d;
            }
            QPushButton:disabled {
                color: #6f6280;
                background: #08050c;
                border: 1px solid #191022;
            }
            QPushButton[variant="primary"] {
                background: qlineargradient(
                    x1: 0, y1: 0, x2: 1, y2: 1,
                    stop: 0 #a855f7,
                    stop: 1 #6d28d9
                );
                border: 1px solid #c084fc;
                color: #fefaff;
            }
            QPushButton[variant="primary"]:hover {
                background: qlineargradient(
                    x1: 0, y1: 0, x2: 1, y2: 1,
                    stop: 0 #b66bff,
                    stop: 1 #7c3aed
                );
            }
            QPushButton[variant="ghost"] {
                background: transparent;
                border: 1px solid #4a2d69;
                color: #ecdfff;
            }
            QPushButton[variant="danger"] {
                background: qlineargradient(
                    x1: 0, y1: 0, x2: 1, y2: 1,
                    stop: 0 #d946ef,
                    stop: 1 #7e22ce
                );
                border: 1px solid #e9a6ff;
                color: #fff7ff;
            }
            QPushButton[compact="true"] {
                padding: 8px 10px;
                border-radius: 12px;
                font-size: 11px;
            }
            QTabWidget::pane {
                border: none;
                background: transparent;
            }
            QTabBar::tab {
                background: #09050d;
                border: 1px solid #2a1938;
                border-radius: 15px;
                color: #ab9cbd;
                padding: 10px 16px;
                margin-right: 8px;
                min-width: 132px;
            }
            QTabBar::tab:selected {
                background: qlineargradient(
                    x1: 0, y1: 0, x2: 1, y2: 1,
                    stop: 0 #a855f7,
                    stop: 1 #6d28d9
                );
                border: 1px solid #d9a7ff;
                color: #fffaff;
            }
            QTabBar::tab:hover:!selected {
                color: #efe4ff;
                border: 1px solid #60388b;
            }
            QSlider::groove:horizontal {
                height: 8px;
                border-radius: 4px;
                background: #1c1327;
            }
            QSlider::sub-page:horizontal {
                border-radius: 4px;
                background: qlineargradient(
                    x1: 0, y1: 0, x2: 1, y2: 0,
                    stop: 0 #7c3aed,
                    stop: 1 #d946ef
                );
            }
            QSlider::handle:horizontal {
                background: #faf5ff;
                border: 2px solid #c084fc;
                width: 20px;
                margin: -7px 0;
                border-radius: 10px;
            }
            QTextEdit#LogConsole {
                background: #020103;
                border: 1px solid #23152f;
                border-radius: 20px;
                color: #dbcff0;
                padding: 12px;
                font-family: "Consolas", "Courier New";
                font-size: 12px;
            }
            QCheckBox {
                background: transparent;
                color: #ffffff;
                spacing: 8px;
                font-size: 13px;
                font-weight: 600;
            }
            QCheckBox:disabled {
                color: #8d819d;
            }
            QCheckBox::indicator {
                width: 18px;
                height: 18px;
                border-radius: 5px;
                border: 1px solid #7c3aed;
                background: #05030a;
            }
            QCheckBox::indicator:hover {
                border: 1px solid #c084fc;
            }
            QCheckBox::indicator:checked {
                background: #7c3aed;
                border: 1px solid #d9a7ff;
            }
            QScrollBar:vertical {
                background: transparent;
                width: 12px;
                margin: 4px;
            }
            QScrollBar::handle:vertical {
                background: #5b357f;
                border-radius: 6px;
                min-height: 30px;
            }
            QScrollBar::add-line:vertical,
            QScrollBar::sub-line:vertical,
            QScrollBar::add-page:vertical,
            QScrollBar::sub-page:vertical {
                background: transparent;
                border: none;
            }
            """
        )

    def init_ui(self):
        self.build_menu_bar()
        central = QWidget()
        outer_layout = QVBoxLayout(central)
        outer_layout.setContentsMargins(0, 0, 0, 0)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)

        root = QWidget()
        root.setObjectName("AppRoot")
        main_layout = QVBoxLayout(root)
        main_layout.setContentsMargins(28, 26, 28, 30)
        main_layout.setSpacing(22)

        main_layout.addWidget(self.build_hero_card())
        main_layout.addLayout(self.build_metric_strip())
        main_layout.addLayout(self.build_connection_deck())
        main_layout.addWidget(self.build_tabs_panel())
        main_layout.addLayout(self.build_bottom_panels())

        scroll.setWidget(root)
        outer_layout.addWidget(scroll)
        self.setCentralWidget(central)

    def build_menu_bar(self):
        tools_menu = self.menuBar().addMenu("Tools")
        self.self_sync_calibration_action = QAction("Self Sync Calibration", self)
        self.self_sync_calibration_action.triggered.connect(self.request_self_sync_calibration)
        tools_menu.addAction(self.self_sync_calibration_action)

    def build_hero_card(self):
        hero = QFrame()
        hero.setObjectName("HeroCard")
        layout = QHBoxLayout(hero)
        layout.setContentsMargins(28, 28, 28, 28)
        layout.setSpacing(24)

        left = QVBoxLayout()
        left.setSpacing(10)

        eyebrow = QLabel("WIRELESS IOT PROSTHETIC STUDIO")
        eyebrow.setObjectName("HeroEyebrow")
        title = QLabel("Dark black and purple, tuned for live control")
        title.setObjectName("HeroTitle")
        title.setWordWrap(True)
        subtitle = QLabel(
            "This cockpit now supports USB setup and wireless IoT control. Manual sliders, command presets, "
            "OpenCV, and gesture modes can drive the ESP32 over WiFi once the device is connected."
        )
        subtitle.setObjectName("HeroSubtitle")
        subtitle.setWordWrap(True)

        tags_layout = QHBoxLayout()
        tags_layout.setSpacing(10)
        tags_layout.addWidget(self.create_tag_pill("Serial 115200"))
        tags_layout.addWidget(self.create_tag_pill("Live Slider Control"))
        tags_layout.addWidget(self.create_tag_pill("Gesture + Vision"))
        tags_layout.addWidget(self.create_tag_pill("8 Servo Axes"))
        tags_layout.addWidget(self.create_tag_pill("SpO2 + Buzzer"))
        tags_layout.addWidget(self.create_tag_pill("Made by Abishek M."))
        tags_layout.addStretch()

        left.addWidget(eyebrow)
        left.addWidget(title)
        left.addWidget(subtitle)
        left.addLayout(tags_layout)

        right = QFrame()
        right.setObjectName("PanelCard")
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(20, 20, 20, 20)
        right_layout.setSpacing(14)

        status_title = QLabel("CONTROL STATE")
        status_title.setObjectName("CardEyebrow")
        self.mode_value_label = QLabel("Standby")
        self.mode_value_label.setObjectName("ModeValue")
        self.mode_detail_label = QLabel(
            "Connect serial for setup or wireless for untethered live control."
        )
        self.mode_detail_label.setObjectName("CardDescription")
        self.mode_detail_label.setWordWrap(True)

        self.route_caption_label = QLabel("ACTIVE PATH")
        self.route_caption_label.setObjectName("TelemetryCaption")
        self.route_value_label = QLabel("No active control route yet.")
        self.route_value_label.setObjectName("TelemetryValue")

        self.emergency_stop_btn = QPushButton("EMERGENCY STOP")
        self.style_button(self.emergency_stop_btn, "danger")
        self.emergency_stop_btn.clicked.connect(self.emergency_stop)

        right_layout.addWidget(status_title)
        right_layout.addWidget(self.mode_value_label)
        right_layout.addWidget(self.mode_detail_label)
        right_layout.addSpacing(4)
        right_layout.addWidget(self.route_caption_label)
        right_layout.addWidget(self.route_value_label)
        right_layout.addStretch()
        right_layout.addWidget(self.emergency_stop_btn)

        layout.addLayout(left, 7)
        layout.addWidget(right, 4)
        return hero

    def build_metric_strip(self):
        layout = QHBoxLayout()
        layout.setSpacing(14)

        self.metric_labels["serial"] = self.create_metric_card(
            layout, "Serial Link", "Offline", "USB setup, health reports, and fallback control."
        )
        self.metric_labels["wifi"] = self.create_metric_card(
            layout, "Wireless", "Offline", "IoT TCP control for manual, OpenCV, and gestures."
        )
        self.metric_labels["manual"] = self.create_metric_card(
            layout, "Manual Live", "Idle", "Every slider writes through the active route."
        )
        self.metric_labels["vision"] = self.create_metric_card(
            layout, "Vision", "Idle", "OpenCV tracking streams over WiFi or serial."
        )
        self.metric_labels["gesture"] = self.create_metric_card(
            layout, "Gesture", "Idle", "Finger and wrist tracking over the active route."
        )
        self.metric_labels["health"] = self.create_metric_card(
            layout, "Health", "No Data", "MAX30102 and buzzer telemetry over serial."
        )
        return layout

    def build_connection_deck(self):
        layout = QGridLayout()
        layout.setHorizontalSpacing(18)
        layout.setVerticalSpacing(18)
        layout.addWidget(self.build_serial_card(), 0, 0)
        layout.addWidget(self.build_studio_card(), 0, 1)
        layout.setColumnStretch(0, 1)
        layout.setColumnStretch(1, 1)
        return layout

    def build_serial_card(self):
        card, layout = self.create_panel_card(
            "Transport",
            "Serial Link",
            "Pick the USB COM port for setup, health telemetry, WiFi credentials, ESP32 renaming, and fallback control.",
        )

        status_row = QHBoxLayout()
        status_row.setSpacing(10)
        self.serial_status_label = self.create_status_pill("Offline", "disconnected")
        self.serial_helper_label = QLabel("Scan for the ESP32 COM port, then connect to arm the studio.")
        self.serial_helper_label.setObjectName("CardDescription")
        self.serial_helper_label.setWordWrap(True)
        status_row.addWidget(self.serial_status_label)
        status_row.addWidget(self.serial_helper_label, 1)

        port_row = QHBoxLayout()
        port_row.setSpacing(10)
        self.serial_port_combo = QComboBox()
        self.refresh_ports_btn = QPushButton("Refresh Ports")
        self.style_button(self.refresh_ports_btn, "ghost")
        self.refresh_ports_btn.clicked.connect(self.refresh_serial_ports)
        port_row.addWidget(self.serial_port_combo, 1)
        port_row.addWidget(self.refresh_ports_btn)

        controls = QHBoxLayout()
        controls.setSpacing(10)
        self.serial_connect_btn = QPushButton("Connect Serial")
        self.style_button(self.serial_connect_btn, "primary")
        self.serial_connect_btn.clicked.connect(self.connect_serial)

        self.serial_disconnect_btn = QPushButton("Disconnect")
        self.style_button(self.serial_disconnect_btn, "ghost")
        self.serial_disconnect_btn.clicked.connect(self.disconnect_serial)

        controls.addWidget(self.serial_connect_btn)
        controls.addWidget(self.serial_disconnect_btn)

        wifi_setup = QFrame()
        wifi_setup.setObjectName("SliderCard")
        wifi_layout = QVBoxLayout(wifi_setup)
        wifi_layout.setContentsMargins(16, 16, 16, 16)
        wifi_layout.setSpacing(10)

        wifi_title = QLabel("ESP32 WiFi Setup")
        wifi_title.setObjectName("ServoName")
        wifi_note = QLabel("Send network credentials once over USB serial. The ESP32 saves them and uses them after reboot.")
        wifi_note.setObjectName("CardDescription")
        wifi_note.setWordWrap(True)

        wifi_fields = QHBoxLayout()
        wifi_fields.setSpacing(10)
        self.wifi_ssid_input = QLineEdit()
        self.wifi_ssid_input.setPlaceholderText("WiFi SSID")
        self.wifi_password_input = QLineEdit()
        self.wifi_password_input.setPlaceholderText("WiFi password")
        self.wifi_password_input.setEchoMode(QLineEdit.Password)
        wifi_fields.addWidget(self.wifi_ssid_input, 1)
        wifi_fields.addWidget(self.wifi_password_input, 1)

        device_fields = QHBoxLayout()
        device_fields.setSpacing(10)
        self.device_name_input = QLineEdit()
        self.device_name_input.setPlaceholderText("ESP32 device name")
        self.device_name_input.setText(self.device_name)
        self.device_rename_btn = QPushButton("Rename ESP32")
        self.style_button(self.device_rename_btn, "ghost")
        self.device_rename_btn.clicked.connect(self.rename_esp32)
        device_fields.addWidget(self.device_name_input, 1)
        device_fields.addWidget(self.device_rename_btn)

        wifi_actions = QHBoxLayout()
        wifi_actions.setSpacing(10)
        self.wifi_save_btn = QPushButton("Save WiFi To ESP32")
        self.style_button(self.wifi_save_btn, "primary")
        self.wifi_save_btn.clicked.connect(self.save_wifi_credentials)
        self.wifi_reboot_btn = QPushButton("Reboot ESP32")
        self.style_button(self.wifi_reboot_btn, "ghost")
        self.wifi_reboot_btn.clicked.connect(self.reboot_esp32)
        self.wifi_disable_btn = QPushButton("Disable WiFi")
        self.style_button(self.wifi_disable_btn, "danger")
        self.wifi_disable_btn.clicked.connect(self.disable_esp32_wifi)
        self.wifi_feedback_label = QLabel("Connect serial first, then save the network.")
        self.wifi_feedback_label.setObjectName("CardDescription")
        self.wifi_feedback_label.setWordWrap(True)
        wifi_actions.addWidget(self.wifi_save_btn)
        wifi_actions.addWidget(self.wifi_reboot_btn)
        wifi_actions.addWidget(self.wifi_disable_btn)
        wifi_actions.addStretch()

        wifi_layout.addWidget(wifi_title)
        wifi_layout.addWidget(wifi_note)
        wifi_layout.addLayout(wifi_fields)
        wifi_layout.addLayout(device_fields)
        wifi_layout.addLayout(wifi_actions)
        wifi_layout.addWidget(self.wifi_feedback_label)

        layout.addLayout(status_row)
        layout.addLayout(port_row)
        layout.addLayout(controls)
        layout.addWidget(wifi_setup)
        return card

    def build_studio_card(self):
        card, layout = self.create_panel_card(
            "Workflow",
            "Wireless IoT Control",
            "Serial is the primary control path. WiFi TCP remains available for untethered demos after setup.",
        )

        self.wireless_status_label = self.create_status_pill("Offline", "disconnected")
        self.manual_live_status_label = QLabel("Control route is waiting for serial or wireless connection.")
        self.manual_live_status_label.setObjectName("TelemetryValue")
        self.manual_live_status_label.setWordWrap(True)

        wireless_fields = QHBoxLayout()
        wireless_fields.setSpacing(10)
        self.wifi_ip_input = QLineEdit()
        self.wifi_ip_input.setPlaceholderText("ESP32 IP address")
        self.wifi_port_input = QLineEdit()
        self.wifi_port_input.setPlaceholderText("Port")
        self.wifi_port_input.setText("8080")
        self.wifi_port_input.setMaximumWidth(110)
        wireless_fields.addWidget(self.wifi_ip_input, 1)
        wireless_fields.addWidget(self.wifi_port_input)

        route_row = QHBoxLayout()
        route_row.setSpacing(10)
        self.control_route_combo = QComboBox()
        self.control_route_combo.addItems(["Auto", "Wireless", "Serial"])
        self.control_route_combo.currentTextChanged.connect(lambda _: self.update_dashboard())
        self.wifi_connect_btn = QPushButton("Connect Wireless")
        self.style_button(self.wifi_connect_btn, "primary")
        self.wifi_connect_btn.clicked.connect(self.connect_wireless)
        self.wifi_disconnect_btn = QPushButton("Disconnect Wireless")
        self.style_button(self.wifi_disconnect_btn, "ghost")
        self.wifi_disconnect_btn.clicked.connect(self.disconnect_wireless)
        route_row.addWidget(self.control_route_combo)
        route_row.addWidget(self.wifi_connect_btn)
        route_row.addWidget(self.wifi_disconnect_btn)

        self.wifi_control_feedback_label = QLabel("Use the IP printed by the ESP32 after it connects to WiFi.")
        self.wifi_control_feedback_label.setObjectName("CardDescription")
        self.wifi_control_feedback_label.setWordWrap(True)

        sinric_panel = QFrame()
        sinric_panel.setObjectName("SliderCard")
        sinric_layout = QVBoxLayout(sinric_panel)
        sinric_layout.setContentsMargins(16, 16, 16, 16)
        sinric_layout.setSpacing(10)

        self.sinric_enable_check = QCheckBox("Enable Sinric Pro / Wi-Fi wrist-elbow control")
        self.sinric_enable_check.stateChanged.connect(self.set_sinric_runtime_enabled)

        sinric_note = QLabel("Firmware default is compile-time OFF. Enable with ENABLE_SINRIC_PRO = 1 and upload.")
        sinric_note.setObjectName("CardDescription")
        sinric_note.setWordWrap(True)

        sinric_actions = QHBoxLayout()
        sinric_actions.setSpacing(10)
        self.wifi_status_btn = QPushButton("Wi-Fi Status")
        self.style_button(self.wifi_status_btn, "ghost")
        self.wifi_status_btn.clicked.connect(self.request_wifi_status)
        self.sinric_status_btn = QPushButton("Query Sinric Status")
        self.style_button(self.sinric_status_btn, "ghost")
        self.sinric_status_btn.clicked.connect(self.request_sinric_status)
        sinric_actions.addWidget(self.wifi_status_btn)
        sinric_actions.addWidget(self.sinric_status_btn)
        sinric_actions.addStretch()

        self.sinric_feedback_label = QLabel("Sinric controls only wrist and elbow when enabled in firmware.")
        self.sinric_feedback_label.setObjectName("CardDescription")
        self.sinric_feedback_label.setWordWrap(True)

        sinric_layout.addWidget(self.sinric_enable_check)
        sinric_layout.addWidget(sinric_note)
        sinric_layout.addLayout(sinric_actions)
        sinric_layout.addWidget(self.sinric_feedback_label)

        self.credit_label = QLabel("Software made by Abishek M.")
        self.credit_label.setObjectName("TelemetryCaption")

        layout.addWidget(self.wireless_status_label)
        layout.addWidget(self.manual_live_status_label)
        layout.addLayout(wireless_fields)
        layout.addLayout(route_row)
        layout.addWidget(self.wifi_control_feedback_label)
        layout.addWidget(sinric_panel)
        layout.addStretch()
        layout.addWidget(self.credit_label)
        return card

    def build_tabs_panel(self):
        card, layout = self.create_panel_card(
            "Control",
            "Operation Deck",
            "Everything below can use wireless IoT control when connected, with serial as setup and fallback.",
        )

        self.tabs = QTabWidget()
        self.tabs.addTab(self.build_manual_tab(), "Manual Live")
        self.tabs.addTab(self.build_command_tab(), "Command Deck")
        self.tabs.addTab(self.build_opencv_tab(), "Vision Tracking")
        self.tabs.addTab(self.build_gesture_tab(), "Gesture Pilot")

        layout.addWidget(self.tabs)
        return card

    def build_manual_tab(self):
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(6, 10, 6, 6)
        layout.setSpacing(14)

        intro = QLabel(
            "Move a slider to stream the matching safe servo command over the active route. "
            "Release commits the final value."
        )
        intro.setObjectName("CardDescription")
        intro.setWordWrap(True)

        self.manual_pose_label = QLabel()
        self.manual_pose_label.setObjectName("TelemetryValue")

        self.manual_axis_feedback_label = QLabel("Manual live control is waiting for serial.")
        self.manual_axis_feedback_label.setObjectName("TelemetryValue")
        self.manual_axis_feedback_label.setWordWrap(True)

        layout.addWidget(intro)
        layout.addWidget(self.manual_pose_label)
        layout.addWidget(self.manual_axis_feedback_label)

        for index, servo_id in enumerate(self.servo_ids):
            name = SERVO_DISPLAY_NAMES[servo_id]
            axis_code = SERVO_AXIS_CODES[servo_id]
            low, high = SERVO_LIMITS[servo_id]
            default_value = DEFAULT_POSE[servo_id]

            slider_card = QFrame()
            slider_card.setObjectName("SliderCard")
            slider_layout = QHBoxLayout(slider_card)
            slider_layout.setContentsMargins(18, 16, 18, 16)
            slider_layout.setSpacing(14)

            label_column = QVBoxLayout()
            label_column.setSpacing(2)
            name_label = QLabel(name)
            name_label.setObjectName("ServoName")
            meta_label = QLabel(f"Axis {axis_code} | Range {low}-{high} degrees")
            meta_label.setObjectName("ServoMeta")
            label_column.addWidget(name_label)
            label_column.addWidget(meta_label)

            slider = QSlider(Qt.Horizontal)
            slider.setRange(low, high)
            slider.setValue(default_value)

            value_label = QLabel(f"{slider.value()} deg")
            value_label.setObjectName("ServoValue")
            value_label.setAlignment(Qt.AlignCenter)
            value_label.setMinimumWidth(88)

            slider.valueChanged.connect(
                lambda value, idx=index, lbl=value_label: self.update_slider_display(idx, value, lbl)
            )
            slider.sliderMoved.connect(
                lambda value, idx=index: self.handle_slider_live_move(idx, value)
            )
            slider.sliderReleased.connect(
                lambda idx=index: self.handle_slider_release(idx)
            )

            presets = QHBoxLayout()
            presets.setSpacing(8)
            if servo_id == "thumb_rotate":
                preset_angles = [("90", 90), ("135", 135), ("180", 180)]
            else:
                preset_angles = [("0", 0), ("90", 90), ("180", 180)]
            for text, angle in preset_angles:
                preset_btn = QPushButton(text)
                self.style_button(preset_btn, "ghost", compact=True)
                preset_btn.clicked.connect(
                    lambda _, slider_ref=slider, idx=index, target=angle: self.set_slider_preset(slider_ref, idx, target)
                )
                presets.addWidget(preset_btn)

            value_column = QVBoxLayout()
            value_column.setSpacing(8)
            value_column.addWidget(value_label)
            value_column.addLayout(presets)

            slider_layout.addLayout(label_column, 2)
            slider_layout.addWidget(slider, 5)
            slider_layout.addLayout(value_column, 2)

            self.sliders.append(slider)
            self.slider_value_labels.append(value_label)
            self.manual_control_widgets.append(slider)
            layout.addWidget(slider_card)

        action_row = QHBoxLayout()
        action_row.setSpacing(10)
        neutral_btn = QPushButton("Reset All To Neutral")
        self.style_button(neutral_btn, "primary")
        neutral_btn.clicked.connect(self.reset_manual_sliders)

        open_btn = QPushButton("Open Hand")
        self.style_button(open_btn, "ghost")
        open_btn.clicked.connect(lambda: self.send_serial_command("R", "Open Hand"))

        self.self_sync_calibration_btn = QPushButton("Self Sync Calibration")
        self.style_button(self.self_sync_calibration_btn, "primary")
        self.self_sync_calibration_btn.clicked.connect(self.request_self_sync_calibration)

        self.include_normal_thumb_calibration_check = QCheckBox("Include normal thumb")
        self.include_normal_thumb_calibration_check.setChecked(
            self.calibration_config.include_normal_thumb_in_calibration
        )
        self.include_wrist_elbow_calibration_check = QCheckBox("Include elbow/wrist movement")
        self.include_wrist_elbow_calibration_check.setChecked(
            self.calibration_config.include_wrist_elbow
        )

        action_row.addWidget(neutral_btn)
        action_row.addWidget(open_btn)
        action_row.addWidget(self.self_sync_calibration_btn)
        action_row.addWidget(self.include_normal_thumb_calibration_check)
        action_row.addWidget(self.include_wrist_elbow_calibration_check)
        action_row.addStretch()
        layout.addLayout(action_row)

        self.calibration_report_label = QLabel("Self Sync Calibration has not run in this session.")
        self.calibration_report_label.setObjectName("CardDescription")
        self.calibration_report_label.setWordWrap(True)
        self.calibration_status_label = QLabel("Calibration: Idle")
        self.calibration_status_label.setObjectName("TelemetryValue")
        self.calibration_status_label.setWordWrap(True)
        layout.addWidget(self.calibration_status_label)
        layout.addWidget(self.calibration_report_label)

        self.manual_control_widgets.extend(
            [
                neutral_btn,
                open_btn,
                self.self_sync_calibration_btn,
                self.include_normal_thumb_calibration_check,
                self.include_wrist_elbow_calibration_check,
            ]
        )
        layout.addStretch()
        return tab

    def build_command_tab(self):
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(6, 10, 6, 6)
        layout.setSpacing(14)

        self.command_feedback_label = QLabel("Command presets write through the active control route.")
        self.command_feedback_label.setObjectName("TelemetryValue")
        self.command_feedback_label.setWordWrap(True)
        layout.addWidget(self.command_feedback_label)

        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(14)
        grid.addWidget(
            self.create_command_group(
                "Hand",
                "Quick open and grasp presets.",
                [("Grab", "G"), ("Open", "R"), ("Tripod", "T")],
            ),
            0,
            0,
        )
        grid.addWidget(
            self.create_command_group(
                "Elbow",
                "Step through elbow positions.",
                [("Rest", "ER"), ("Half", "EH"), ("Full", "EF")],
            ),
            0,
            1,
        )
        grid.addWidget(
            self.create_command_group(
                "Wrist",
                "Use safe wrist presets.",
                [("Rest", "WR"), ("Half", "WH"), ("Full", "WF")],
            ),
            1,
            0,
        )
        grid.addWidget(
            self.create_command_group(
                "Thumb Rotate",
                "Rotate the thumb platform directly.",
                [("Open", "TO"), ("Close", "TC")],
            ),
            1,
            1,
        )

        layout.addLayout(grid)
        layout.addStretch()
        return tab

    def build_opencv_tab(self):
        tab = QWidget()
        layout = QHBoxLayout(tab)
        layout.setContentsMargins(6, 10, 6, 6)
        layout.setSpacing(16)

        self.camera_label = self.create_camera_surface(
            "Vision feed is idle.\nConnect wireless or serial and start tracking to stream angles to the ESP32."
        )

        side_card, side_layout = self.create_panel_card(
            "Tracking",
            "OpenCV Binary Control",
            "This mode converts detected hand landmarks into finger states plus thumb_rotate state/angle; normal thumb is not sent.",
        )

        self.opencv_status_pill = self.create_status_pill("Idle", "warning")
        self.opencv_readout_label = QLabel("No live pose yet.")
        self.opencv_readout_label.setObjectName("TelemetryValue")
        self.opencv_readout_label.setWordWrap(True)

        self.start_opencv_btn = QPushButton("Start Vision Tracking")
        self.style_button(self.start_opencv_btn, "primary")
        self.start_opencv_btn.clicked.connect(self.start_opencv)

        self.stop_opencv_btn = QPushButton("Stop Tracking")
        self.style_button(self.stop_opencv_btn, "ghost")
        self.stop_opencv_btn.clicked.connect(self.stop_opencv)

        notes = QLabel(
            "Requirements:\n"
            "- Wireless or serial control must be connected\n"
            "- Only one camera mode runs at a time\n"
            "- MediaPipe support is required"
        )
        notes.setObjectName("CardDescription")
        notes.setWordWrap(True)

        side_layout.addWidget(self.opencv_status_pill)
        side_layout.addWidget(self.opencv_readout_label)
        side_layout.addWidget(self.start_opencv_btn)
        side_layout.addWidget(self.stop_opencv_btn)
        side_layout.addWidget(notes)
        side_layout.addStretch()

        layout.addWidget(self.camera_label, 7)
        layout.addWidget(side_card, 4)

        if not MEDIAPIPE_AVAILABLE:
            self.start_opencv_btn.setEnabled(False)
            self.stop_opencv_btn.setEnabled(False)
            self.set_camera_placeholder(
                self.camera_label,
                "MediaPipe is unavailable.\nInstall the required dependencies before using camera control.",
            )

        return tab

    def build_gesture_tab(self):
        tab = QWidget()
        layout = QHBoxLayout(tab)
        layout.setContentsMargins(6, 10, 6, 6)
        layout.setSpacing(16)

        self.gesture_camera_label = self.create_camera_surface(
            "Gesture feed is idle.\nConnect wireless or serial and start hand tracking to drive fingers and wrist."
        )

        side_card, side_layout = self.create_panel_card(
            "Tracking",
            "Gesture Pilot",
            "Track finger states and wrist rotation inside the control zone, then stream them over the active control route.",
        )

        self.gesture_status_pill = self.create_status_pill("Idle", "warning")
        self.gesture_readout_label = QLabel("Awaiting your hand.")
        self.gesture_readout_label.setObjectName("TelemetryValue")
        self.gesture_readout_label.setWordWrap(True)

        self.start_gesture_btn = QPushButton("Start Gesture Tracking")
        self.style_button(self.start_gesture_btn, "primary")
        self.start_gesture_btn.clicked.connect(self.start_gesture)

        self.stop_gesture_btn = QPushButton("Stop Gesture Tracking")
        self.style_button(self.stop_gesture_btn, "ghost")
        self.stop_gesture_btn.clicked.connect(self.stop_gesture)

        notes = QLabel(
            "Gesture rules:\n"
            "- Connect wireless or serial first\n"
            "- Keep your hand inside the yellow frame\n"
            "- Finger states are binary and wrist is 0-180 degrees"
        )
        notes.setObjectName("CardDescription")
        notes.setWordWrap(True)

        side_layout.addWidget(self.gesture_status_pill)
        side_layout.addWidget(self.gesture_readout_label)
        side_layout.addWidget(self.start_gesture_btn)
        side_layout.addWidget(self.stop_gesture_btn)
        side_layout.addWidget(notes)
        side_layout.addStretch()

        layout.addWidget(self.gesture_camera_label, 7)
        layout.addWidget(side_card, 4)

        if not GESTURE_MEDIAPIPE:
            self.start_gesture_btn.setEnabled(False)
            self.stop_gesture_btn.setEnabled(False)
            self.set_camera_placeholder(
                self.gesture_camera_label,
                "MediaPipe is unavailable.\nUse Python 3.7-3.11 with the required dependencies.",
            )

        return tab

    def build_bottom_panels(self):
        layout = QHBoxLayout()
        layout.setSpacing(18)

        logs_card, logs_layout = self.create_panel_card(
            "Logs",
            "Live Mission Feed",
            "Connection events, manual commits, and mode changes land here with timestamps.",
        )

        logs_header = QHBoxLayout()
        logs_header.addStretch()
        clear_logs_btn = QPushButton("Clear Feed")
        self.style_button(clear_logs_btn, "ghost", compact=True)
        clear_logs_btn.clicked.connect(lambda: self.logs.clear())
        logs_header.addWidget(clear_logs_btn)

        self.logs = QTextEdit()
        self.logs.setObjectName("LogConsole")
        self.logs.setReadOnly(True)
        self.logs.setMinimumHeight(210)

        logs_layout.addLayout(logs_header)
        logs_layout.addWidget(self.logs)

        telemetry_card, telemetry_layout = self.create_panel_card(
            "Telemetry",
            "System Snapshot",
            "Keep an eye on the last action, current pose, health telemetry, and buzzer posture while you test the hand.",
        )

        self.last_action_value = QLabel("Waiting for first action.")
        self.last_action_value.setObjectName("TelemetryValue")
        self.latest_pose_value = QLabel("No pose streamed yet.")
        self.latest_pose_value.setObjectName("TelemetryValue")
        self.safety_state_value = QLabel("Safety state normal.")
        self.safety_state_value.setObjectName("TelemetryValue")
        self.health_bpm_value = QLabel("-- BPM")
        self.health_bpm_value.setObjectName("TelemetryValue")
        self.health_spo2_value = QLabel("-- %")
        self.health_spo2_value.setObjectName("TelemetryValue")
        self.health_sensor_value = QLabel("Waiting for sensor report.")
        self.health_sensor_value.setObjectName("TelemetryValue")
        self.buzzer_state_value = QLabel("Buzzer auto mode enabled.")
        self.buzzer_state_value.setObjectName("TelemetryValue")

        telemetry_layout.addWidget(self.make_telemetry_row("LAST ACTION", self.last_action_value))
        telemetry_layout.addWidget(self.make_telemetry_row("LATEST POSE", self.latest_pose_value))
        telemetry_layout.addWidget(self.make_telemetry_row("SAFETY", self.safety_state_value))
        telemetry_layout.addWidget(self.make_telemetry_row("HEART RATE", self.health_bpm_value))
        telemetry_layout.addWidget(self.make_telemetry_row("SPO2", self.health_spo2_value))
        telemetry_layout.addWidget(self.make_telemetry_row("SENSOR", self.health_sensor_value))
        telemetry_layout.addWidget(self.make_telemetry_row("BUZZER", self.buzzer_state_value))

        health_row = QHBoxLayout()
        health_row.setSpacing(10)
        self.health_live_start_btn = QPushButton("Show Real Value")
        self.style_button(self.health_live_start_btn, "primary")
        self.health_live_start_btn.clicked.connect(self.start_health_monitoring)
        self.health_live_stop_btn = QPushButton("Stop Live Value")
        self.style_button(self.health_live_stop_btn, "ghost")
        self.health_live_stop_btn.clicked.connect(self.stop_health_monitoring)
        health_row.addWidget(self.health_live_start_btn)
        health_row.addWidget(self.health_live_stop_btn)
        telemetry_layout.addLayout(health_row)

        buzzer_row = QHBoxLayout()
        buzzer_row.setSpacing(10)
        self.buzzer_enable_btn = QPushButton("Enable Buzzer")
        self.style_button(self.buzzer_enable_btn, "primary")
        self.buzzer_enable_btn.clicked.connect(lambda: self.set_buzzer_enabled(True, send=True))
        self.buzzer_mute_btn = QPushButton("Mute Buzzer")
        self.style_button(self.buzzer_mute_btn, "ghost")
        self.buzzer_mute_btn.clicked.connect(lambda: self.set_buzzer_enabled(False, send=True))
        buzzer_row.addWidget(self.buzzer_enable_btn)
        buzzer_row.addWidget(self.buzzer_mute_btn)
        telemetry_layout.addLayout(buzzer_row)

        notes = QLabel(
            "Control backend:\n"
            "- Primary servo commands: thumb,value ... thumb_rotate,value ... elbow,value\n"
            "- Legacy axis aliases still work: T, I, M, R, K, W, O, E\n"
            "- Wireless pose packets: <T,I,M,R,K,W,O,E>\n"
            "- Presets: G, R, T, ER, EH, EF, WR, WH, WF, TO, TC\n"
            "- thumb_rotate is always clamped to 90-180 degrees\n"
            "- Sinric status: WIFI_STATUS, SINRIC_STATUS, SINRIC_ON, SINRIC_OFF\n"
            "- Device name: NAME:your_device_name\n"
            "- Health monitor: HEALTH,1 start | HEALTH,0 stop | HEALTH? once\n"
            "- Health reports: REPORT,bpm,spo2 | Buzzer: BZ,1 or BZ,0; firmware default is muted"
        )
        notes.setObjectName("CardDescription")
        notes.setWordWrap(True)
        telemetry_layout.addWidget(notes)
        telemetry_layout.addStretch()

        layout.addWidget(logs_card, 7)
        layout.addWidget(telemetry_card, 5)
        return layout

    def create_panel_card(self, eyebrow, title, description):
        card = QFrame()
        card.setObjectName("PanelCard")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(22, 22, 22, 22)
        layout.setSpacing(14)

        eyebrow_label = QLabel(eyebrow.upper())
        eyebrow_label.setObjectName("CardEyebrow")
        title_label = QLabel(title)
        title_label.setObjectName("CardTitle")
        description_label = QLabel(description)
        description_label.setObjectName("CardDescription")
        description_label.setWordWrap(True)

        layout.addWidget(eyebrow_label)
        layout.addWidget(title_label)
        layout.addWidget(description_label)
        return card, layout

    def create_metric_card(self, parent_layout, title, value, detail):
        card = QFrame()
        card.setObjectName("MetricCard")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(18, 18, 18, 18)
        layout.setSpacing(6)

        title_label = QLabel(title.upper())
        title_label.setObjectName("MetricTitle")
        value_label = QLabel(value)
        value_label.setObjectName("MetricValue")
        detail_label = QLabel(detail)
        detail_label.setObjectName("MetricDetail")
        detail_label.setWordWrap(True)

        layout.addWidget(title_label)
        layout.addWidget(value_label)
        layout.addWidget(detail_label)
        parent_layout.addWidget(card)
        return value_label

    def create_tag_pill(self, text):
        label = QLabel(text)
        label.setObjectName("TagPill")
        return label

    def create_status_pill(self, text, status):
        label = QLabel(text)
        label.setObjectName("StatusPill")
        label.setAlignment(Qt.AlignCenter)
        self.set_status_pill(label, text, status)
        return label

    def create_camera_surface(self, text):
        label = QLabel(text)
        label.setObjectName("CameraSurface")
        label.setAlignment(Qt.AlignCenter)
        label.setWordWrap(True)
        label.setMinimumSize(620, 390)
        return label

    def create_command_group(self, title, description, commands):
        card = QFrame()
        card.setObjectName("SliderCard")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(18, 18, 18, 18)
        layout.setSpacing(12)

        title_label = QLabel(title)
        title_label.setObjectName("ServoName")
        desc_label = QLabel(description)
        desc_label.setObjectName("CardDescription")
        desc_label.setWordWrap(True)

        button_grid = QGridLayout()
        button_grid.setHorizontalSpacing(10)
        button_grid.setVerticalSpacing(10)
        for index, (label, command) in enumerate(commands):
            button = QPushButton(label)
            self.style_button(button, "primary" if index == 0 else "ghost")
            button.clicked.connect(lambda _, cmd=command, name=label: self.send_serial_command(cmd, name))
            button_grid.addWidget(button, index // 2, index % 2)

        layout.addWidget(title_label)
        layout.addWidget(desc_label)
        layout.addLayout(button_grid)
        return card

    def make_telemetry_row(self, caption, value_label):
        wrapper = QWidget()
        layout = QVBoxLayout(wrapper)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        caption_label = QLabel(caption)
        caption_label.setObjectName("TelemetryCaption")
        layout.addWidget(caption_label)
        layout.addWidget(value_label)
        return wrapper

    def style_button(self, button, variant="default", compact=False):
        button.setProperty("variant", variant)
        button.setProperty("compact", compact)
        self.restyle_widget(button)

    def restyle_widget(self, widget):
        widget.style().unpolish(widget)
        widget.style().polish(widget)
        widget.update()

    def set_status_pill(self, label, text, status):
        label.setText(text)
        label.setProperty("status", status)
        self.restyle_widget(label)

    def set_metric_value(self, label, text, tone):
        label.setText(text)
        label.setProperty("tone", tone)
        self.restyle_widget(label)

    def add_log(self, message, level="info"):
        stamp = datetime.now().strftime("%H:%M:%S")
        palette = {
            "info": "#c084fc",
            "success": "#8ef0c7",
            "warning": "#ffb7d6",
            "error": "#ff9a9a",
        }
        tag = level.upper()
        color = palette.get(level, "#c084fc")
        self.logs.append(
            f'<span style="color:{color};">[{stamp}] {tag}</span> '
            f'<span style="color:#efe4ff;">{message}</span>'
        )
        self.last_action_value.setText(message)

    def show_startup_calibration_prompt(self):
        if not self.calibration_config.enabled_on_startup:
            return

        result = self.show_self_sync_calibration_dialog(startup=True)
        if result["action"] == "run":
            self.run_self_sync_calibration(
                already_confirmed=True,
                include_normal_thumb=result["include_thumb"],
                include_wrist_elbow=result["include_wrist_elbow"],
            )
        elif result["action"] == "stop":
            self.emergency_stop()
        else:
            self.add_log("Startup Self Sync Calibration skipped by user.", "info")
            self.active_motion_source = None
            self.update_dashboard()

    def request_self_sync_calibration(self):
        result = self.show_self_sync_calibration_dialog(startup=False)
        if result["action"] == "run":
            self.run_self_sync_calibration(
                already_confirmed=True,
                include_normal_thumb=result["include_thumb"],
                include_wrist_elbow=result["include_wrist_elbow"],
            )
        elif result["action"] == "stop":
            self.emergency_stop()
        else:
            self.add_log("Self Sync Calibration request skipped by user.", "info")

    def save_calibration_preferences(self):
        self.settings.setValue("calibration/ask_on_startup", self.calibration_config.enabled_on_startup)
        self.settings.setValue(
            "calibration/include_normal_thumb",
            self.calibration_config.include_normal_thumb_in_calibration,
        )
        self.settings.setValue("calibration/include_wrist_elbow", self.calibration_config.include_wrist_elbow)

    def show_self_sync_calibration_dialog(self, startup=False):
        dialog = QDialog(self)
        dialog.setWindowTitle("Self Sync Calibration")
        layout = QVBoxLayout(dialog)
        layout.setContentsMargins(22, 20, 22, 18)
        layout.setSpacing(12)

        title = QLabel("Self Sync Calibration")
        title.setObjectName("ServoName")
        warning = QLabel(
            "Make sure the prosthetic hand is not worn, fingers are clear, and nothing is blocking movement."
        )
        warning.setObjectName("CardDescription")
        warning.setWordWrap(True)

        serial_ready = self.is_serial_live()
        serial_status = QLabel(
            "Serial connected. Calibration can run over the primary USB serial route."
            if serial_ready
            else "Serial not connected. Connect ESP32 before calibration."
        )
        serial_status.setObjectName("TelemetryValue")
        serial_status.setWordWrap(True)

        ask_check = QCheckBox("Ask me on startup")
        ask_check.setChecked(self.calibration_config.enabled_on_startup)
        ask_check.setVisible(startup)

        include_thumb_check = QCheckBox("Include normal thumb")
        include_thumb_check.setChecked(
            self.include_normal_thumb_calibration_check.isChecked()
            if hasattr(self, "include_normal_thumb_calibration_check")
            else self.calibration_config.include_normal_thumb_in_calibration
        )
        include_wrist_check = QCheckBox("Include elbow/wrist movement")
        include_wrist_check.setChecked(
            self.include_wrist_elbow_calibration_check.isChecked()
            if hasattr(self, "include_wrist_elbow_calibration_check")
            else self.calibration_config.include_wrist_elbow
        )

        button_row = QHBoxLayout()
        button_row.setSpacing(10)
        run_btn = QPushButton("Run Calibration")
        self.style_button(run_btn, "primary")
        run_btn.setEnabled(serial_ready)
        skip_btn = QPushButton("Skip")
        self.style_button(skip_btn, "primary")
        stop_btn = QPushButton("Emergency Stop")
        self.style_button(stop_btn, "danger")
        button_row.addWidget(run_btn)
        button_row.addWidget(skip_btn)
        button_row.addWidget(stop_btn)

        result = {"action": "skip", "include_thumb": False, "include_wrist_elbow": False}

        def finish(action):
            result["action"] = action
            result["include_thumb"] = include_thumb_check.isChecked()
            result["include_wrist_elbow"] = include_wrist_check.isChecked()
            self.calibration_config.enabled_on_startup = ask_check.isChecked()
            self.calibration_config.include_normal_thumb_in_calibration = result["include_thumb"]
            self.calibration_config.include_wrist_elbow = result["include_wrist_elbow"]
            self.save_calibration_preferences()
            if hasattr(self, "include_normal_thumb_calibration_check"):
                self.include_normal_thumb_calibration_check.setChecked(result["include_thumb"])
            if hasattr(self, "include_wrist_elbow_calibration_check"):
                self.include_wrist_elbow_calibration_check.setChecked(result["include_wrist_elbow"])
            dialog.accept()

        run_btn.clicked.connect(lambda: finish("run"))
        skip_btn.clicked.connect(lambda: finish("skip"))
        stop_btn.clicked.connect(lambda: finish("stop"))

        layout.addWidget(title)
        layout.addWidget(warning)
        layout.addWidget(serial_status)
        layout.addWidget(ask_check)
        layout.addWidget(include_thumb_check)
        layout.addWidget(include_wrist_check)
        layout.addLayout(button_row)

        dialog.exec_()
        return result

    def run_self_sync_calibration(self, already_confirmed=False, include_normal_thumb=None, include_wrist_elbow=None):
        if self.is_calibration_running():
            self.add_log("Self Sync Calibration is already running.", "warning")
            return

        if not self.is_serial_live():
            QMessageBox.warning(
                self,
                "Serial Required",
                "Serial not connected. Connect ESP32 before calibration.",
            )
            self.add_log("Self Sync Calibration blocked: serial is not connected.", "error")
            if hasattr(self, "calibration_status_label"):
                self.calibration_status_label.setText("Calibration: Idle")
            return

        if self.calibration_config.require_confirmation and not already_confirmed:
            self.request_self_sync_calibration()
            return

        include_thumb = (
            include_normal_thumb
            if include_normal_thumb is not None
            else (
                self.include_normal_thumb_calibration_check.isChecked()
                if hasattr(self, "include_normal_thumb_calibration_check")
                else self.calibration_config.include_normal_thumb_in_calibration
            )
        )
        include_wrist_elbow = (
            include_wrist_elbow
            if include_wrist_elbow is not None
            else (
                self.include_wrist_elbow_calibration_check.isChecked()
                if hasattr(self, "include_wrist_elbow_calibration_check")
                else self.calibration_config.include_wrist_elbow
            )
        )

        self.calibration_config.include_normal_thumb_in_calibration = bool(include_thumb)
        self.calibration_config.include_wrist_elbow = bool(include_wrist_elbow)
        self.save_calibration_preferences()
        if hasattr(self, "control_route_combo"):
            self.control_route_combo.setCurrentText("Serial")
        self.calibration_report_label.setText("Self Sync Calibration is running.")
        if hasattr(self, "calibration_status_label"):
            self.calibration_status_label.setText("Calibration: Running slow pass")
        started = self.calibration_controller.run_self_sync_calibration(
            include_normal_thumb=include_thumb,
            include_wrist_elbow=include_wrist_elbow,
        )
        if started:
            self.update_dashboard()

    def is_calibration_running(self):
        return bool(
            hasattr(self, "calibration_controller")
            and self.calibration_controller
            and self.calibration_controller.is_active()
        )

    def on_calibration_started(self):
        if self.opencv_controller:
            self.stop_opencv()
        if self.gesture_controller:
            self.stop_gesture()
        if self.show_mode_timer.isActive():
            self.show_mode_timer.stop()
        self.show_mode_active = False
        self.active_motion_source = "calibration"
        self.set_calibration_controls_locked(True)
        self.send_control_command("CALIBRATE_START", source="calibration", log=False)
        self.safety_state_value.setText("Calibration owns servo control. Other movement modes are locked.")
        if hasattr(self, "calibration_status_label"):
            self.calibration_status_label.setText("Calibration: Running slow pass")
        self.add_log("Self Sync Calibration owns servo control until completion or emergency stop.", "warning")
        self.update_dashboard()

    def on_calibration_stopped(self, aborted=False):
        self.send_control_command("CALIBRATE_STOP", source="calibration", log=False)
        self.active_motion_source = None
        self.set_calibration_controls_locked(False)
        if aborted:
            self.safety_state_value.setText("Self Sync Calibration aborted. Inspect the hand before retrying.")
            if hasattr(self, "calibration_report_label"):
                self.calibration_report_label.setText("CALIBRATION_ABORTED. Inspect the hand before retrying.")
            if hasattr(self, "calibration_status_label"):
                self.calibration_status_label.setText("Calibration: Aborted")
        else:
            self.safety_state_value.setText("Self Sync Calibration finished. Hand returned to safe open positions.")
            if hasattr(self, "calibration_status_label"):
                self.calibration_status_label.setText("Calibration: Completed")
        self.update_dashboard()

    def set_calibration_controls_locked(self, locked):
        for widget in getattr(self, "manual_control_widgets", []):
            if widget is self.self_sync_calibration_btn:
                widget.setEnabled(not locked and self.is_serial_live())
            else:
                widget.setEnabled(not locked)

        for button_name in (
            "start_opencv_btn",
            "stop_opencv_btn",
            "start_gesture_btn",
            "stop_gesture_btn",
        ):
            if hasattr(self, button_name):
                getattr(self, button_name).setEnabled(not locked)

    def update_calibration_status(self, message):
        if hasattr(self, "calibration_status_label"):
            self.calibration_status_label.setText(message)
        if hasattr(self, "calibration_report_label"):
            self.calibration_report_label.setText(message)
        self.latest_pose_value.setText(message)
        self.safety_state_value.setText(message)

    def show_calibration_report(self, report, results):
        if hasattr(self, "calibration_report_label"):
            self.calibration_report_label.setText(report)
        self.add_log(report.replace("\n", " | "), "success")
        QMessageBox.information(self, "Self Sync Calibration Report", report)

    def ask_user_obstruction_confirmation(self, servo_name):
        display_name = SERVO_DISPLAY_NAMES.get(servo_name, servo_name)
        box = QMessageBox(self)
        box.setWindowTitle("Obstruction Check")
        box.setIcon(QMessageBox.Question)
        box.setText(f"Did {display_name} move open and close correctly?")
        box.setInformativeText(
            "No physical sensors are installed, so this answer is user feedback, not true force or position sensing."
        )
        yes_btn = box.addButton("Yes", QMessageBox.AcceptRole)
        no_btn = box.addButton("No / Obstructed", QMessageBox.DestructiveRole)
        retry_btn = box.addButton("Retry", QMessageBox.ActionRole)
        skip_btn = box.addButton("Skip", QMessageBox.RejectRole)
        stop_btn = box.addButton("Emergency Stop", QMessageBox.DestructiveRole)
        self.style_button(yes_btn, "primary")
        self.style_button(retry_btn, "ghost")
        self.style_button(skip_btn, "primary")
        self.style_button(no_btn, "danger")
        self.style_button(stop_btn, "danger")
        box.setDefaultButton(yes_btn)
        box.exec_()

        clicked = box.clickedButton()
        if clicked == yes_btn:
            return "yes"
        if clicked == no_btn:
            return "obstructed"
        if clicked == retry_btn:
            return "retry"
        if clicked == skip_btn:
            return "skip"
        if clicked == stop_btn:
            self.emergency_stop()
            return "abort"
        return "unverified"

    def check_obstruction_with_camera(self, servo_name, result):
        self.add_log(
            "Camera obstruction check is not verifiable with the current app camera pipeline; "
            "falling back to user confirmation.",
            "warning",
        )
        return None

    def get_last_servo_angles(self):
        angles = dict(DEFAULT_POSE)
        angles.update(self.servo_safety.last_sent)
        return angles

    def send_calibration_servo_command(self, servo_name, requested_angle):
        return self.send_servo_command(
            "calibration",
            servo_name,
            requested_angle,
            log=False,
            force=False,
            return_info=True,
        )

    def refresh_serial_ports(self, silent=False):
        current = self.serial_port_combo.currentText() if hasattr(self, "serial_port_combo") else ""
        ports = get_available_com_ports()

        self.serial_port_combo.blockSignals(True)
        self.serial_port_combo.clear()
        if ports:
            self.serial_port_combo.addItems(ports)
            if current in ports:
                self.serial_port_combo.setCurrentText(current)
        else:
            self.serial_port_combo.addItem("No ports detected")
        self.serial_port_combo.blockSignals(False)

        if not silent:
            summary = ", ".join(ports) if ports else "none found"
            self.add_log(f"Serial port scan complete: {summary}.", "info")

    def reset_health_display(self):
        self.health_bpm = 0
        self.health_spo2 = 0
        self.finger_present = False
        if hasattr(self, "health_bpm_value"):
            self.health_bpm_value.setText("-- BPM")
            self.health_spo2_value.setText("-- %")
            if self.health_live_enabled:
                self.health_sensor_value.setText("Waiting for the next live sensor report.")
            else:
                self.health_sensor_value.setText("Live health monitor is stopped.")
            self.buzzer_state_value.setText(
                "Buzzer auto mode enabled." if self.buzzer_enabled else "Buzzer muted."
            )

    def is_serial_live(self):
        return bool(self.serial_communicator and self.serial_communicator.is_connected())

    def is_wireless_live(self):
        return bool(self.wifi_communicator and self.wifi_communicator.is_connected())

    def get_requested_control_route(self):
        selected = self.control_route_combo.currentText() if hasattr(self, "control_route_combo") else "Auto"

        if selected == "Wireless":
            return "wifi"
        if selected == "Serial":
            return "serial"
        return None

    def resolve_control_route(self, preferred_route=None):
        serial_live = self.is_serial_live()
        wireless_live = self.is_wireless_live()

        if preferred_route == "wifi":
            if wireless_live:
                return "wifi"
            if serial_live:
                return "serial"
            return None

        if preferred_route == "serial":
            if serial_live:
                return "serial"
            if wireless_live:
                return "wifi"
            return None

        if serial_live:
            return "serial"
        if wireless_live:
            return "wifi"
        return None

    def get_active_control_route(self):
        return self.resolve_control_route(self.get_requested_control_route())

    def get_active_route_label(self):
        route = self.get_active_control_route()
        return self.get_route_label(route)

    def get_route_label(self, route):
        if route == "wifi":
            return "Wireless TCP"
        if route == "serial":
            return "USB Serial"
        return "No Control Link"

    def get_current_manual_pose(self):
        if not self.sliders:
            return self.servo_safety.default_pose_list()
        _, clamped = self.servo_safety.normalize_pose([slider.value() for slider in self.sliders])
        return clamped

    def process_serial_messages(self):
        if not self.serial_communicator or not self.serial_communicator.is_connected():
            return

        for line in self.serial_communicator.read_lines():
            self.handle_serial_line(line)

    def handle_serial_line(self, line):
        if line.startswith("REPORT,"):
            if not self.health_live_enabled:
                return
            parts = line.split(",")
            if len(parts) >= 3:
                try:
                    bpm = int(float(parts[1]))
                    spo2 = int(float(parts[2]))
                except ValueError:
                    return
                self.update_health_display(bpm, spo2)
            return

        if line.startswith("HEALTH,"):
            state = line.split(",", 1)[1].strip().upper()
            enabled = state in {"1", "ON", "LIVE", "START"}
            self.health_live_enabled = enabled
            if enabled:
                self.health_sensor_value.setText("Live health monitor is running.")
            else:
                self.reset_health_display()
            self.update_dashboard()
            return

        if line.startswith("BUZZER,"):
            state = line.split(",", 1)[1].strip().upper()
            enabled = state not in {"0", "OFF", "MUTED"}
            self.buzzer_enabled = enabled
            self.buzzer_state_value.setText(
                "Buzzer auto mode enabled." if enabled else "Buzzer muted."
            )
            self.update_dashboard()
            return

        if line.startswith("WIFI,"):
            parts = line.split(",", 2)
            state = parts[1].strip().upper() if len(parts) > 1 else ""
            ssid = parts[2].strip() if len(parts) > 2 else ""
            if state == "SAVED":
                message = f"WiFi saved for {ssid}. Reboot ESP32 to connect." if ssid else "WiFi credentials saved. Reboot ESP32 to connect."
                self.wifi_feedback_label.setText(message)
                self.add_log(message, "success")
            elif state == "MISSING":
                self.wifi_feedback_label.setText("WiFi SSID was missing. Enter a network name and try again.")
                self.add_log("ESP32 rejected WiFi setup because SSID was missing.", "error")
            elif state == "ERROR":
                self.wifi_feedback_label.setText("ESP32 could not save WiFi credentials.")
                self.add_log("ESP32 could not save WiFi credentials.", "error")
            elif state in {"OFF", "DISABLED"}:
                message = "ESP32 WiFi auto-connect is disabled. Serial-only mode is active."
                self.wifi_feedback_label.setText(message)
                self.wifi_control_feedback_label.setText(message)
                self.serial_helper_label.setText(message)
                self.add_log(message, "warning")
            elif state in {"FAILED", "TIMEOUT"}:
                message = "ESP32 WiFi connection timed out. Serial-only mode is active."
                self.wifi_feedback_label.setText(message)
                self.wifi_control_feedback_label.setText(message)
                self.serial_helper_label.setText(message)
                self.add_log(message, "warning")
            else:
                self.wifi_feedback_label.setText(f"ESP32 WiFi response: {line}")
                self.add_log(f"ESP32 WiFi response: {line}", "info")
            return

        if line == "WIFI_STATUS:":
            self.pending_status_context = "wifi"
            self.sinric_feedback_label.setText("Wi-Fi status from ESP32:")
            self.add_log("ESP32 Wi-Fi status:", "info")
            return

        if line == "SINRIC_STATUS:":
            self.pending_status_context = "sinric"
            self.sinric_feedback_label.setText("Sinric status from ESP32:")
            self.add_log("ESP32 Sinric status:", "info")
            return

        if line.startswith(("enabled=", "runtime=", "connected=", "ip=")):
            context = getattr(self, "pending_status_context", "")
            label = "Sinric" if context == "sinric" else "Wi-Fi" if context == "wifi" else "ESP32"
            current = self.sinric_feedback_label.text() if hasattr(self, "sinric_feedback_label") else ""
            separator = " " if current.endswith(":") else " | "
            self.sinric_feedback_label.setText(f"{current}{separator}{line}")
            self.add_log(f"{label} status: {line}", "info")
            if context == "sinric" and line.strip() == "enabled=0":
                message = "Firmware compiled with ENABLE_SINRIC_PRO=0. Recompile with 1."
                self.sinric_feedback_label.setText(f"{self.sinric_feedback_label.text()} | {message}")
                self.add_log(message, "warning")
            return

        if line.startswith("SINRIC,"):
            state = line.split(",", 1)[1].strip().upper() if "," in line else ""
            if hasattr(self, "sinric_enable_check"):
                previous_block = self.sinric_enable_check.blockSignals(True)
                if state in {"ON", "READY", "CONNECTED"}:
                    self.sinric_enable_check.setChecked(True)
                elif state in {"OFF", "DISABLED_BY_CONFIG", "NOT_READY", "MISSING_SECRETS", "WIFI_OFFLINE"}:
                    self.sinric_enable_check.setChecked(False)
                self.sinric_enable_check.blockSignals(previous_block)
            if state == "DISABLED_BY_CONFIG":
                message = "Firmware compiled with ENABLE_SINRIC_PRO=0. Recompile with 1."
                self.sinric_feedback_label.setText(message)
                self.add_log(f"ESP32 Sinric response: {line} - {message}", "warning")
            else:
                self.sinric_feedback_label.setText(f"ESP32 Sinric response: {line}")
                self.add_log(f"ESP32 Sinric response: {line}", "info")
            return

        if line.startswith("NAME,"):
            parts = line.split(",", 2)
            state = parts[1].strip().upper() if len(parts) > 1 else ""
            name = parts[2].strip() if len(parts) > 2 else ""
            if state == "SAVED" and name:
                self.device_name = name
                self.device_name_input.setText(name)
                message = f"ESP32 renamed to {name}. Reboot ESP32 to apply the hostname."
                self.wifi_feedback_label.setText(message)
                self.add_log(message, "success")
            elif state == "MISSING":
                self.wifi_feedback_label.setText("Enter a device name before renaming the ESP32.")
                self.add_log("ESP32 rename failed because the name was missing.", "error")
            else:
                self.wifi_feedback_label.setText(f"ESP32 rename response: {line}")
                self.add_log(f"ESP32 rename response: {line}", "info")
            return

        if line.startswith("IP Address:"):
            ip_address = line.split(":", 1)[1].strip()
            if ip_address and hasattr(self, "wifi_ip_input"):
                self.wifi_ip_input.setText(ip_address)
                self.wifi_control_feedback_label.setText(f"ESP32 reported IP {ip_address}.")
            self.add_log(f"ESP32: {line}", "info")
            return

        if line.startswith("Device name:"):
            name = line.split(":", 1)[1].strip()
            if name:
                self.device_name = name
                self.device_name_input.setText(name)
            self.add_log(f"ESP32: {line}", "info")
            return

        if line.startswith("REBOOT"):
            self.wifi_feedback_label.setText("ESP32 is rebooting. Reconnect serial after it comes back online.")
            self.add_log("ESP32 reboot requested.", "warning")
            return

        if line:
            self.add_log(f"ESP32: {line}", "info")

    def update_health_display(self, bpm, spo2):
        self.health_bpm = bpm
        self.health_spo2 = spo2
        self.finger_present = bpm > 0 and spo2 > 0

        if self.finger_present:
            self.health_bpm_value.setText(f"{bpm} BPM")
            self.health_spo2_value.setText(f"{spo2} %")
            self.health_sensor_value.setText("Finger detected. MAX30102 is streaming.")
        else:
            self.health_bpm_value.setText("-- BPM")
            self.health_spo2_value.setText("-- %")
            self.health_sensor_value.setText("No finger detected on the sensor.")

        self.update_dashboard()

    def start_health_monitoring(self):
        if not self.serial_communicator or not self.serial_communicator.is_connected():
            QMessageBox.warning(self, "Serial Required", "Connect serial before starting live health values.")
            return

        self.health_live_enabled = True
        self.reset_health_display()
        self.health_sensor_value.setText("Live monitor armed. Waiting for real sensor values.")

        started = self.serial_communicator.send_command("HEALTH,1")
        snapshot = self.serial_communicator.send_command("HEALTH?")

        if started:
            self.add_log("Live health monitor started over serial.", "success")
        else:
            self.add_log("Failed to start live health monitor.", "error")

        if not snapshot:
            self.add_log("Initial health snapshot request failed.", "warning")

        self.update_dashboard()

    def stop_health_monitoring(self):
        if not self.serial_communicator or not self.serial_communicator.is_connected():
            self.health_live_enabled = False
            self.reset_health_display()
            self.update_dashboard()
            return

        stopped = self.serial_communicator.send_command("HEALTH,0")
        self.health_live_enabled = False
        self.reset_health_display()

        if stopped:
            self.add_log("Live health monitor stopped.", "warning")
        else:
            self.add_log("Failed to stop live health monitor cleanly.", "error")

        self.update_dashboard()

    def set_buzzer_enabled(self, enabled, send=False):
        self.buzzer_enabled = enabled
        self.buzzer_state_value.setText(
            "Buzzer auto mode enabled." if enabled else "Buzzer muted."
        )

        if send:
            if not self.serial_communicator or not self.serial_communicator.is_connected():
                QMessageBox.warning(self, "Serial Required", "Connect serial before changing buzzer mode.")
                return

            command = f"BZ,{1 if enabled else 0}"
            if self.serial_communicator.send_command(command):
                self.add_log(
                    f"Buzzer {'enabled' if enabled else 'muted'} over serial.",
                    "success",
                )
            else:
                self.add_log("Failed to change buzzer mode.", "error")

        self.update_dashboard()

    def update_manual_pose_preview(self):
        pose_values = self.get_current_manual_pose() if self.sliders else []
        pose = ", ".join(str(value) for value in pose_values)
        self.manual_pose_label.setText(f"Pose vector: [{pose}]")

    def update_slider_display(self, index, value, label):
        if index >= len(self.slider_value_labels):
            return

        servo_id = self.servo_ids[index]
        servo_name = SERVO_DISPLAY_NAMES[servo_id]
        axis_code = SERVO_AXIS_CODES[servo_id]
        clamped = self.servo_safety.prepare_servo_command(
            servo_id,
            value,
            source="slider_preview",
            force=True,
        ).clamped
        label.setText(f"{clamped} deg")
        self.update_manual_pose_preview()
        self.latest_pose_value.setText(
            f"Manual live pose: [{', '.join(str(value) for value in self.get_current_manual_pose())}]"
        )
        self.manual_axis_feedback_label.setText(
            f"{servo_name} on axis {axis_code} is staged at {clamped} degrees."
        )
        self.safety_state_value.setText("Safety state normal.")

    def set_slider_preset(self, slider, index, target):
        if self.is_calibration_running():
            self.add_log("Slider preset blocked: calibration owns servo control.", "warning")
            return

        servo_id = self.servo_ids[index]
        target = self.servo_safety.prepare_servo_command(
            servo_id,
            target,
            source="slider_preset",
            force=True,
        ).clamped
        slider.setValue(target)
        self.handle_slider_release(index)

    def handle_slider_live_move(self, index, value):
        if index >= len(self.sliders):
            return

        if not self.claim_manual_control("slider"):
            return
        servo_id = self.servo_ids[index]
        self.send_servo_command("slider", servo_id, value, log=False)

    def handle_slider_release(self, index):
        if index >= len(self.sliders):
            return

        servo_id = self.servo_ids[index]
        servo_name = SERVO_DISPLAY_NAMES[servo_id]
        axis_code = SERVO_AXIS_CODES[servo_id]
        value = self.sliders[index].value()

        if not self.claim_manual_control("slider"):
            return
        if self.get_active_control_route():
            sent = self.send_servo_command("slider", servo_id, value, log=False)
            if not sent:
                self.add_log(
                    f"Manual command failed: {servo_name} [{axis_code}] -> {value} degrees.",
                    "error",
                )
                return
            self.add_log(
                f"Manual live command committed over {self.get_active_route_label()}: {servo_name} [{axis_code}] -> {value} degrees.",
                "success",
            )
        else:
            self.add_log(
                f"Manual slider moved for {servo_name}, but no control route is connected yet.",
                "warning",
            )

    def reset_manual_sliders(self):
        if not self.claim_manual_control("reset"):
            return
        for i, slider in enumerate(self.sliders):
            slider.setValue(DEFAULT_POSE[self.servo_ids[i]])
        if self.get_active_control_route():
            self.send_pose_to_active_transport(
                self.get_current_manual_pose(),
                source="manual_reset",
                log=True,
                force=True,
            )
        self.add_log("All manual axes reset to relax state.", "warning")
        self.safety_state_value.setText("Relax pose staged.")

    def claim_manual_control(self, source="slider"):
        if self.is_calibration_running():
            self.add_log(f"Manual {source} blocked: calibration owns servo control.", "warning")
            return False

        stopped_modes = []
        if self.opencv_controller:
            self.stop_opencv()
            stopped_modes.append("vision")
        if self.gesture_controller:
            self.stop_gesture()
            stopped_modes.append("gesture")

        self.active_motion_source = source
        if stopped_modes:
            modes = " and ".join(stopped_modes)
            self.add_log(f"Manual {source} took control; stopped {modes} mode to prevent servo fighting.", "warning")
        return True

    def update_dashboard(self):
        serial_live = self.is_serial_live()
        wireless_live = self.is_wireless_live()
        active_route = self.get_active_control_route()
        active_label = self.get_active_route_label()
        requested_route = self.get_requested_control_route()
        requested_label = self.get_route_label(requested_route)
        opencv_live = self.opencv_controller is not None
        gesture_live = self.gesture_controller is not None
        calibration_live = self.is_calibration_running()

        self.set_status_pill(
            self.serial_status_label,
            "Connected" if serial_live else "Offline",
            "connected" if serial_live else "disconnected",
        )
        if hasattr(self, "wireless_status_label"):
            self.set_status_pill(
                self.wireless_status_label,
                "Connected" if wireless_live else "Offline",
                "connected" if wireless_live else "disconnected",
            )
        self.set_status_pill(
            self.opencv_status_pill,
            "Live" if opencv_live else "Idle",
            "connected" if opencv_live else "warning",
        )
        self.set_status_pill(
            self.gesture_status_pill,
            "Live" if gesture_live else "Idle",
            "connected" if gesture_live else "warning",
        )

        self.set_metric_value(
            self.metric_labels["serial"],
            "Online" if serial_live else "Offline",
            "online" if serial_live else "alert",
        )
        self.set_metric_value(
            self.metric_labels["wifi"],
            "Online" if wireless_live else "Offline",
            "online" if wireless_live else "alert",
        )
        self.set_metric_value(
            self.metric_labels["manual"],
            "Calibrating" if calibration_live else "Armed" if active_route else "Idle",
            "warning" if calibration_live else "accent" if active_route else "alert",
        )
        self.set_metric_value(
            self.metric_labels["vision"],
            "Tracking" if opencv_live else "Idle",
            "warning" if opencv_live else "accent",
        )
        self.set_metric_value(
            self.metric_labels["gesture"],
            "Tracking" if gesture_live else "Idle",
            "warning" if gesture_live else "accent",
        )
        self.set_metric_value(
            self.metric_labels["health"],
            (
                f"{self.health_spo2}% SpO2"
                if self.health_live_enabled and self.finger_present
                else "Waiting"
                if self.health_live_enabled
                else "Standby"
            ),
            "online" if self.health_live_enabled and self.finger_present else "warning" if self.health_live_enabled else "accent",
        )

        if calibration_live:
            self.mode_value_label.setText("Self Sync Calibration")
            self.mode_detail_label.setText("Calibration owns servo control. Other movement modes are locked.")
            self.route_value_label.setText(f"Calibration sequence -> {active_label} -> ESP32")
        elif gesture_live:
            self.mode_value_label.setText("Gesture Pilot")
            self.mode_detail_label.setText(f"Finger and wrist states are streaming over {active_label}.")
            self.route_value_label.setText(f"Camera -> MediaPipe -> {active_label} -> ESP32")
        elif opencv_live:
            self.mode_value_label.setText("Vision Tracking")
            self.mode_detail_label.setText(f"OpenCV is streaming finger states and thumb_rotate state/angle over {active_label}.")
            self.route_value_label.setText(f"Camera -> MediaPipe -> {active_label} -> ESP32")
        elif active_route:
            self.mode_value_label.setText("Manual Live")
            self.mode_detail_label.setText(f"Manual sliders and presets are routed through {active_label}.")
            self.route_value_label.setText(f"GUI sliders and commands -> {active_label} -> ESP32")
        else:
            self.mode_value_label.setText("Standby")
            self.mode_detail_label.setText("Connect serial or wireless to arm live control.")
            self.route_value_label.setText("No active control route yet.")

        if active_route:
            if requested_route and requested_route != active_route:
                self.manual_live_status_label.setText(
                    f"{requested_label} is offline right now, so control is falling back to {active_label}."
                )
            else:
                self.manual_live_status_label.setText(
                    f"Active control route: {active_label}. Auto mode uses USB serial first, then WiFi if serial is offline."
                )
        else:
            self.manual_live_status_label.setText(
                "No active control route. Connect USB serial first, or use WiFi TCP for untethered demos."
            )

        if hasattr(self, "health_live_start_btn"):
            self.health_live_start_btn.setEnabled(serial_live and not self.health_live_enabled)
            self.health_live_stop_btn.setEnabled(serial_live and self.health_live_enabled)

        if hasattr(self, "wifi_save_btn"):
            self.wifi_save_btn.setEnabled(serial_live)
            self.wifi_reboot_btn.setEnabled(serial_live)
            self.wifi_disable_btn.setEnabled(serial_live)
            self.device_rename_btn.setEnabled(serial_live or wireless_live)

        if hasattr(self, "wifi_connect_btn"):
            self.wifi_connect_btn.setEnabled(not wireless_live)
            self.wifi_disconnect_btn.setEnabled(wireless_live)

        if hasattr(self, "sinric_enable_check"):
            status_route_live = serial_live or wireless_live
            self.sinric_enable_check.setEnabled(status_route_live and not calibration_live)
            self.wifi_status_btn.setEnabled(status_route_live)
            self.sinric_status_btn.setEnabled(status_route_live)

        if hasattr(self, "self_sync_calibration_btn"):
            self.self_sync_calibration_btn.setEnabled(serial_live and not calibration_live)
            self.include_normal_thumb_calibration_check.setEnabled(not calibration_live)
            self.include_wrist_elbow_calibration_check.setEnabled(not calibration_live)
            for slider in self.sliders:
                slider.setEnabled(not calibration_live)
        if hasattr(self, "self_sync_calibration_action"):
            self.self_sync_calibration_action.setEnabled(serial_live and not calibration_live)

        if hasattr(self, "start_opencv_btn"):
            self.start_opencv_btn.setEnabled(
                MEDIAPIPE_AVAILABLE and bool(active_route) and not opencv_live and not gesture_live and not calibration_live
            )
            self.stop_opencv_btn.setEnabled(opencv_live and not calibration_live)

        if hasattr(self, "start_gesture_btn"):
            self.start_gesture_btn.setEnabled(
                GESTURE_MEDIAPIPE and bool(active_route) and not gesture_live and not opencv_live and not calibration_live
            )
            self.stop_gesture_btn.setEnabled(gesture_live and not calibration_live)

        if serial_live:
            self.timer.start(1000)
            self.serial_poll_timer.start()
        else:
            self.timer.stop()
            self.serial_poll_timer.stop()

    def set_camera_placeholder(self, label, text):
        label.clear()
        label.setText(text)

    def update_camera_surface(self, label, pixmap):
        if pixmap.isNull():
            return
        scaled = pixmap.scaled(label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        label.setPixmap(scaled)

    def connect_serial(self):
        port = self.serial_port_combo.currentText()
        if not port or port == "No ports detected":
            QMessageBox.warning(self, "Missing Port", "Select a valid COM port first.")
            return

        self.serial_communicator = SerialCommunicator(port)
        self.health_live_enabled = False
        if self.serial_communicator.connect():
            self.servo_safety.reset_tracking()
            self.serial_helper_label.setText(f"Serial line armed on {port} at 115200 baud for prosthetic + health data.")
            self.add_log(f"Serial connected on {port}.", "success")
            self.reset_health_display()
        else:
            self.serial_helper_label.setText("Serial connection failed. Check the cable and COM port.")
            self.add_log(f"Serial connection on {port} failed.", "error")
        self.update_dashboard()

    def disconnect_serial(self):
        if self.serial_communicator:
            self.serial_communicator.disconnect()
            self.serial_communicator = None
            self.add_log("Serial link closed.", "warning")
        self.serial_helper_label.setText("Scan for the ESP32 COM port, then connect to arm the studio.")
        self.health_live_enabled = False
        self.reset_health_display()
        self.update_dashboard()

    def connect_wireless(self):
        ip = self.wifi_ip_input.text().strip()
        port_text = self.wifi_port_input.text().strip() or "8080"

        if not ip:
            QMessageBox.warning(self, "Missing IP", "Enter the ESP32 IP address printed after WiFi connection.")
            return

        try:
            port = int(port_text)
        except ValueError:
            QMessageBox.warning(self, "Invalid Port", "Enter a numeric TCP port.")
            return

        self.wifi_communicator = WiFiCommunicator(ip, port)
        if self.wifi_communicator.connect():
            self.servo_safety.reset_tracking()
            response = self.wifi_communicator.last_response
            if response.startswith("PONG,"):
                parts = response.split(",", 2)
                if len(parts) >= 2 and parts[1]:
                    self.device_name = parts[1]
                    self.device_name_input.setText(parts[1])
            self.wifi_control_feedback_label.setText(f"Wireless control connected to {ip}:{port}.")
            self.add_log(f"Wireless control connected to {ip}:{port}.", "success")
        else:
            self.wifi_communicator = None
            self.wifi_control_feedback_label.setText("Wireless connection failed. Check ESP32 IP, WiFi, and port 8080.")
            self.add_log("Wireless connection failed.", "error")
        self.update_dashboard()

    def disconnect_wireless(self):
        if self.wifi_communicator:
            self.wifi_communicator.disconnect()
            self.wifi_communicator = None
            self.add_log("Wireless control disconnected.", "warning")
        self.wifi_control_feedback_label.setText("Wireless control is offline.")
        self.update_dashboard()

    def check_connections(self):
        if self.serial_communicator and not self.serial_communicator.is_connected():
            self.serial_communicator.disconnect()
            self.serial_communicator = None
            self.serial_helper_label.setText("Serial link dropped. Reconnect to continue hardware control.")
            self.add_log("Serial connection lost.", "error")
            self.health_live_enabled = False
            self.reset_health_display()
            self.update_dashboard()

    def rename_esp32(self):
        name = self.device_name_input.text().strip()

        if not name:
            QMessageBox.warning(self, "Missing Name", "Enter the new ESP32 device name first.")
            return

        if any(ch in name for ch in "\r\n,"):
            QMessageBox.warning(self, "Invalid Name", "The ESP32 name cannot contain commas or new lines.")
            return

        command = f"NAME:{name}"
        if self.serial_communicator and self.serial_communicator.is_connected():
            sent = self.serial_communicator.send_command(command)
            if sent:
                self.wifi_feedback_label.setText(f"Rename request sent for {name}.")
                self.add_log(f"Rename request sent for {name}.", "success")
            else:
                self.wifi_feedback_label.setText("Failed to send rename request over serial.")
                self.add_log("Failed to send rename request over serial.", "error")
            return

        if self.wifi_communicator and self.wifi_communicator.is_connected():
            response = self.wifi_communicator.send_command(command, expect_response=True)
            if response and response.startswith("NAME,SAVED,"):
                saved_name = response.split(",", 2)[2]
                self.device_name = saved_name
                self.device_name_input.setText(saved_name)
                self.wifi_feedback_label.setText(f"ESP32 renamed to {saved_name}. Reboot ESP32 to apply the hostname.")
                self.add_log(f"ESP32 renamed to {saved_name} over wireless.", "success")
            else:
                self.wifi_feedback_label.setText("Wireless rename failed.")
                self.add_log("Wireless rename failed.", "error")
            self.update_dashboard()
            return

        QMessageBox.warning(self, "Connection Required", "Connect serial or wireless before renaming the ESP32.")

    def save_wifi_credentials(self):
        if not self.serial_communicator or not self.serial_communicator.is_connected():
            QMessageBox.warning(self, "Serial Required", "Connect serial before saving WiFi credentials.")
            return

        ssid = self.wifi_ssid_input.text().strip()
        password = self.wifi_password_input.text()

        if not ssid:
            QMessageBox.warning(self, "Missing SSID", "Enter the WiFi network name first.")
            return

        if "\n" in ssid or "\r" in ssid or "\n" in password or "\r" in password:
            QMessageBox.warning(self, "Invalid WiFi Text", "WiFi SSID and password cannot contain new lines.")
            return

        if " PASS:" in ssid:
            QMessageBox.warning(self, "Invalid SSID", 'The SSID cannot contain " PASS:".')
            return

        command = f"SSID:{ssid} PASS:{password}"
        if self.serial_communicator.send_command(command):
            self.wifi_password_input.clear()
            self.wifi_feedback_label.setText(f"WiFi credentials sent for {ssid}. Waiting for ESP32 confirmation.")
            self.add_log(f"WiFi credentials sent for {ssid}. Password was not logged.", "success")
        else:
            self.wifi_feedback_label.setText("Failed to send WiFi credentials over serial.")
            self.add_log("Failed to send WiFi credentials over serial.", "error")

    def disable_esp32_wifi(self):
        if not self.serial_communicator or not self.serial_communicator.is_connected():
            QMessageBox.warning(self, "Serial Required", "Connect serial before disabling WiFi on the ESP32.")
            return

        if self.serial_communicator.send_command("WIFI:OFF"):
            if self.wifi_communicator and self.wifi_communicator.is_connected():
                self.disconnect_wireless()
            message = "WiFi disable request sent. The ESP32 will stay in serial-only mode until WiFi is re-enabled."
            self.wifi_feedback_label.setText(message)
            self.wifi_control_feedback_label.setText("ESP32 WiFi disable request sent over serial.")
            self.serial_helper_label.setText(message)
            self.add_log("ESP32 WiFi disable command sent over serial.", "warning")
        else:
            self.wifi_feedback_label.setText("Failed to send WiFi disable request over serial.")
            self.add_log("Failed to send WiFi disable request over serial.", "error")

    def request_firmware_status(self, command, label):
        if self.serial_communicator and self.serial_communicator.is_connected():
            sent = self.serial_communicator.send_command(command)
            if sent:
                self.sinric_feedback_label.setText(f"{label} status request sent over USB serial.")
                self.add_log(f"{label} status request sent.", "info")
            else:
                self.sinric_feedback_label.setText(f"{label} status request failed over USB serial.")
                self.add_log(f"{label} status request failed.", "error")
            return

        if self.wifi_communicator and self.wifi_communicator.is_connected():
            response = self.wifi_communicator.send_command(command, expect_response=True)
            if response:
                lines = [line.strip() for line in str(response).splitlines() if line.strip()]
                self.sinric_feedback_label.setText(" | ".join(lines))
                for line in lines:
                    self.handle_serial_line(line)
                return
            self.sinric_feedback_label.setText(f"{label} status request failed over wireless.")
            self.add_log(f"{label} status request failed over wireless.", "error")
            return

        QMessageBox.warning(self, "Connection Required", f"Connect serial or wireless before requesting {label} status.")

    def request_wifi_status(self):
        self.request_firmware_status("WIFI_STATUS", "Wi-Fi")

    def request_sinric_status(self):
        self.request_firmware_status("SINRIC_STATUS", "Sinric")

    def set_sinric_runtime_enabled(self, state):
        command = "SINRIC_ON" if state == Qt.Checked else "SINRIC_OFF"
        if self.serial_communicator and self.serial_communicator.is_connected():
            if self.serial_communicator.send_command(command):
                action = "enable" if state == Qt.Checked else "disable"
                self.sinric_feedback_label.setText(f"Sinric {action} request sent over USB serial.")
                self.add_log(
                    f"Sinric {action} request sent. Firmware must be compiled with ENABLE_SINRIC_PRO = 1.",
                    "info",
                )
            else:
                self.sinric_feedback_label.setText("Sinric runtime request failed over USB serial.")
                self.add_log("Sinric runtime request failed over USB serial.", "error")
            return

        if self.wifi_communicator and self.wifi_communicator.is_connected():
            response = self.wifi_communicator.send_command(command, expect_response=True)
            if response:
                lines = [line.strip() for line in str(response).splitlines() if line.strip()]
                self.sinric_feedback_label.setText(" | ".join(lines))
                for line in lines:
                    self.handle_serial_line(line)
                return
            self.sinric_feedback_label.setText("Sinric runtime request failed over wireless.")
            self.add_log("Sinric runtime request failed over wireless.", "error")
            return

        self.sinric_feedback_label.setText("Connect serial or wireless before changing Sinric runtime state.")

    def reboot_esp32(self):
        if not self.serial_communicator or not self.serial_communicator.is_connected():
            QMessageBox.warning(self, "Serial Required", "Connect serial before rebooting the ESP32.")
            return

        if self.serial_communicator.send_command("REBOOT"):
            self.servo_safety.reset_tracking()
            self.wifi_feedback_label.setText("Reboot command sent. The serial link may disconnect briefly.")
            self.add_log("Reboot command sent to ESP32.", "warning")
        else:
            self.wifi_feedback_label.setText("Failed to send reboot command.")
            self.add_log("Failed to send reboot command.", "error")

    def advance_show_mode(self):
        """Advance to the next show mode in the demonstration sequence"""
        # This method handles automatic progression through different show modes
        # Implementation depends on what show modes are available
        pass

    def send_control_command(self, command, source="Control", log=False):
        if self.is_calibration_running() and str(source).lower() not in {"calibration", "emergency"}:
            if log:
                self.add_log(f"{source} command blocked: calibration owns servo control.", "warning")
            print(f"source={source} command={command} sent=blocked:calibration_active")
            return False

        route = self.get_active_control_route()
        if route == "wifi":
            sent = self.wifi_communicator.send_command(command)
        elif route == "serial":
            sent = self.serial_communicator.send_command(command)
        else:
            if log:
                self.add_log(f"{source} command blocked: no active control route.", "error")
            return False

        if sent:
            if log:
                self.add_log(f"{source} command sent over {self.get_active_route_label()}: {command}.", "success")
            return True

        if log:
            self.add_log(f"{source} command failed over {self.get_active_route_label()}: {command}.", "error")
        return False

    def format_servo_send_log(self, safe_command, sent, state=None):
        sent_text = str(sent)
        skipped = sent_text.startswith("skipped:") or not safe_command.should_send
        reason = safe_command.reason or ("duplicate" if skipped else "")
        if skipped and sent_text.startswith("skipped:"):
            sent_text = str(safe_command.clamped)

        suffix = f" command={safe_command.command} skipped={str(skipped).lower()}"
        if skipped and reason:
            suffix += f" reason={reason}"

        if state is None:
            return (
                f"source={safe_command.source} servo={safe_command.servo} "
                f"requested={safe_command.requested} clamped={safe_command.clamped} sent={sent_text}{suffix}"
            )

        return (
            f"source={safe_command.source} servo={safe_command.servo} state={int(bool(state))} "
            f"angle={safe_command.clamped} sent={sent_text} "
            f"requested={safe_command.requested} clamped={safe_command.clamped}{suffix}"
        )

    def record_index_command(self, source):
        now = monotonic()
        self.index_command_times.append(now)
        while self.index_command_times and now - self.index_command_times[0] > 1.0:
            self.index_command_times.popleft()
        cps = len(self.index_command_times)
        print(f"source={source} metric=index_commands_per_second value={cps}")
        if cps > 12 and now - self.last_index_rate_log_ts >= 1.0:
            self.last_index_rate_log_ts = now
            self.add_log(
                f"index_commands_per_second={cps}; duplicate filtering is active, check for mode fighting if the hand is still.",
                "warning",
            )

    def send_servo_command(self, source, servo_name, requested_angle, log=False, force=False, state=None, return_info=False):
        normalized_servo = normalize_servo_name(servo_name)
        if state is not None and normalized_servo:
            live_state = int(bool(state))
            if normalized_servo == "thumb_rotate":
                requested_angle = self.thumb_rotate_angle_from_live(live_state)
            elif normalized_servo in {"thumb", "index", "middle", "ring", "pinky"}:
                requested_angle = 180 if live_state else 0

        try:
            safe_command = self.servo_safety.prepare_servo_command(
                servo_name,
                requested_angle,
                source=source,
                force=force,
            )
        except ValueError as exc:
            self.add_log(str(exc), "error")
            print(f"source={source} error={exc}")
            if return_info:
                return {
                    "ok": False,
                    "error": str(exc),
                    "sent": "error",
                    "sent_command": False,
                    "skipped": False,
                }
            return False

        source_key = str(source).lower()
        if self.is_calibration_running() and source_key not in {"calibration", "emergency"}:
            sent_status = "blocked:calibration_active"
            print(self.format_servo_send_log(safe_command, sent_status, state=state))
            if log:
                self.add_log(f"{source} command blocked: calibration owns servo control.", "warning")
            if return_info:
                return {
                    "ok": False,
                    "safe_command": safe_command,
                    "clamped": safe_command.clamped,
                    "sent": sent_status,
                    "sent_command": False,
                    "skipped": True,
                    "reason": "calibration_active",
                }
            return False

        if not safe_command.should_send:
            sent_status = f"skipped:{safe_command.reason or 'unchanged'}"
            print(self.format_servo_send_log(safe_command, sent_status, state=state))
            if return_info:
                return {
                    "ok": True,
                    "safe_command": safe_command,
                    "clamped": safe_command.clamped,
                    "sent": sent_status,
                    "sent_command": False,
                    "skipped": True,
                    "reason": safe_command.reason or "unchanged",
                }
            return True

        route = self.get_active_control_route()
        if not route:
            if log:
                self.add_log(f"{source} command blocked: no active control route.", "error")
            sent_status = "blocked:no_route"
            print(self.format_servo_send_log(safe_command, sent_status, state=state))
            if return_info:
                return {
                    "ok": False,
                    "safe_command": safe_command,
                    "clamped": safe_command.clamped,
                    "sent": sent_status,
                    "sent_command": False,
                    "skipped": False,
                    "reason": "no_route",
                }
            return False

        sent = self.send_control_command(safe_command.command, source=source, log=False)
        if sent:
            self.servo_safety.record_servo_sent(safe_command)
            if safe_command.servo == "index":
                self.record_index_command(source_key)
            print(self.format_servo_send_log(safe_command, safe_command.clamped, state=state))
            if log:
                self.add_log(self.format_servo_send_log(safe_command, safe_command.clamped, state=state), "success")
            if return_info:
                return {
                    "ok": True,
                    "safe_command": safe_command,
                    "clamped": safe_command.clamped,
                    "sent": safe_command.clamped,
                    "sent_command": True,
                    "skipped": False,
                    "reason": "",
                }
            return True

        print(self.format_servo_send_log(safe_command, "failed", state=state))
        if log:
            self.add_log(f"{source} command failed: {safe_command.command}.", "error")
        if return_info:
            return {
                "ok": False,
                "safe_command": safe_command,
                "clamped": safe_command.clamped,
                "sent": "failed",
                "sent_command": False,
                "skipped": False,
                "reason": "send_failed",
            }
        return False

    def send_servo_angle(self, servo_name, value, source="control", log=False, force=False):
        return self.send_servo_command(source, servo_name, value, log=log, force=force)

    def send_axis_command(self, axis_code, value, source="Manual", log=False):
        servo_name = AXIS_CODE_TO_SERVO.get(str(axis_code).strip().upper())
        if not servo_name:
            if log:
                self.add_log(f"{source} command blocked: unknown axis {axis_code}.", "error")
            return False
        return self.send_servo_command(source, servo_name, value, log=log)

    def print_pose_servo_debug(self, safe_pose):
        for servo, requested, clamped in zip(
            SERVO_ORDER,
            safe_pose.requested_values,
            safe_pose.clamped_values,
        ):
            print(
                f"source={safe_pose.source} servo={servo} "
                f"requested={requested} clamped={clamped} sent={clamped}"
            )

    def thumb_rotate_angle_from_live(self, live_value):
        return 180 if int(bool(live_value)) else 90

    def vision_angle_from_state(self, servo_name, state):
        live = int(bool(state))
        if servo_name == "thumb_rotate":
            return 180 if live else 90
        return 180 if live else 0

    def log_thumb_rotate_live_value(self, live_value, source):
        live = int(bool(live_value))
        return self.thumb_rotate_angle_from_live(live)

    def send_vision_state_command(self, servo_name, state):
        live = int(bool(state))
        normalized_servo = normalize_servo_name(servo_name)
        if normalized_servo not in VISION_SERVOS:
            self.add_log(f"Vision command blocked: {servo_name} is not a vision servo.", "warning")
            print(f"source=vision servo={servo_name} state={live} sent=blocked:not_vision_servo")
            return False

        angle = self.vision_angle_from_state(normalized_servo, live)
        if normalized_servo == "thumb_rotate":
            print(
                "source=vision stage=mapping servo=thumb_rotate "
                f"state={live} angle={angle} mapping=0->90,1->180"
            )
        sent = self.send_servo_command(
            source="vision",
            servo_name=normalized_servo,
            requested_angle=angle,
            state=live,
        )
        if sent:
            self.last_vision_states[normalized_servo] = live
        return sent

    def send_pose_to_active_transport(self, angles, source="control", log=False, force=False):
        if self.is_calibration_running() and str(source).lower() not in {"calibration", "emergency"}:
            if log:
                self.add_log(f"{source} pose blocked: calibration owns servo control.", "warning")
            print(f"source={source} pose sent=blocked:calibration_active")
            return False

        route = self.get_active_control_route()
        safe_pose = self.servo_safety.prepare_pose_command(angles, source=source, force=force)

        if not safe_pose.should_send:
            print(safe_pose.log_line)
            return True

        pose_values = safe_pose.clamped_values

        if route == "wifi":
            sent = self.wifi_communicator.send_angles(pose_values)
        elif route == "serial":
            sent = self.serial_communicator.send_command(f"POSE,{','.join(map(str, pose_values))}")
        else:
            if log:
                self.add_log(f"{source} pose blocked: no active control route.", "error")
            return False

        if not sent:
            if log:
                self.add_log(f"{source} pose failed over {self.get_active_route_label()}.", "error")
            print(
                f"source={source} pose_requested={safe_pose.requested_values} "
                f"pose_clamped={safe_pose.clamped_values} sent=failed"
            )
            return False

        self.servo_safety.record_pose_sent(safe_pose)
        print(safe_pose.log_line)
        if str(source).lower() == "gesture":
            self.print_pose_servo_debug(safe_pose)
        if log:
            pose_text = ", ".join(map(str, pose_values))
            self.add_log(f"{source} pose streamed over {self.get_active_route_label()}: [{pose_text}].", "info")
        return True

    def send_pose_to_all_transports(self, angles, source="control", log=False, force=True):
        if self.is_calibration_running() and str(source).lower() not in {"calibration", "emergency"}:
            if log:
                self.add_log(f"{source} pose blocked: calibration owns servo control.", "warning")
            print(f"source={source} pose sent=blocked:calibration_active")
            return False

        safe_pose = self.servo_safety.prepare_pose_command(angles, source=source, force=force)
        pose_values = safe_pose.clamped_values
        sent_any = False

        if self.serial_communicator and self.serial_communicator.is_connected():
            sent_any = self.serial_communicator.send_command(f"POSE,{','.join(map(str, pose_values))}") or sent_any

        if self.wifi_communicator and self.wifi_communicator.is_connected():
            sent_any = self.wifi_communicator.send_angles(pose_values) or sent_any

        if sent_any:
            self.servo_safety.record_pose_sent(safe_pose)
            print(safe_pose.log_line)
            if log:
                pose_text = ", ".join(map(str, pose_values))
                self.add_log(f"{source} pose sent to every connected route: [{pose_text}].", "warning")
            return True

        print(
            f"source={source} pose_requested={safe_pose.requested_values} "
            f"pose_clamped={safe_pose.clamped_values} sent=blocked:no_route"
        )
        if log:
            self.add_log(f"{source} pose blocked: no connected route.", "error")
        return False

    def send_serial_command(self, command, label=None):
        if self.is_calibration_running():
            self.add_log("Command preset blocked: calibration owns servo control.", "warning")
            return

        if not self.get_active_control_route():
            QMessageBox.warning(self, "Control Link Required", "Connect wireless or serial before sending commands.")
            return

        self.claim_manual_control("command")
        if self.send_control_command(command, source=label or "Command", log=False):
            action_name = label or command
            self.command_feedback_label.setText(f"Last preset fired: {action_name} [{command}] over {self.get_active_route_label()}")
            self.latest_pose_value.setText(f"{self.get_active_route_label()} command sent: {command}")
            self.add_log(f"Command sent over {self.get_active_route_label()}: {command}.", "success")
        else:
            self.add_log(f"Command failed: {command}.", "error")

    def start_opencv(self):
        if self.is_calibration_running():
            QMessageBox.warning(self, "Calibration Active", "Stop Self Sync Calibration before starting vision tracking.")
            return
        if not MEDIAPIPE_AVAILABLE:
            QMessageBox.warning(self, "MediaPipe Missing", "Install MediaPipe to enable OpenCV tracking.")
            return
        if not self.get_active_control_route():
            QMessageBox.warning(self, "Control Link Required", "Connect wireless or serial before starting vision tracking.")
            return
        if self.opencv_controller:
            self.add_log("Vision tracking is already running.", "info")
            return
        if self.gesture_controller:
            self.add_log("Stopping gesture tracking so the camera can switch to vision mode.", "warning")
            self.stop_gesture()

        self.opencv_controller = OpenCVController()
        self.opencv_controller.frame_signal.connect(self.update_camera)
        self.opencv_controller.angles_signal.connect(self.send_auto_angles)
        self.opencv_controller.start()
        self.active_motion_source = "vision"
        self.last_vision_states = {}
        self.opencv_readout_label.setText("Vision tracking is warming up.")
        self.safety_state_value.setText(f"Camera reserved for {self.get_active_route_label()} vision tracking.")
        self.add_log(f"Vision tracking started over {self.get_active_route_label()}.", "success")
        self.update_dashboard()

    def send_auto_angles(self, angles):
        if self.active_motion_source != "vision":
            return

        if not isinstance(angles, dict):
            return

        sent_states = {}
        for servo_name in VISION_SERVOS:
            if servo_name not in angles:
                continue
            state = int(bool(angles[servo_name]))
            if self.last_vision_states.get(servo_name) == state:
                continue
            if self.send_vision_state_command(servo_name, state):
                sent_states[servo_name] = state

        if sent_states:
            state_parts = []
            for servo, state in sent_states.items():
                angle = self.vision_angle_from_state(servo, state)
                if servo == "thumb_rotate":
                    state_parts.append(f"thumb_rotate state={state} angle={angle}")
                else:
                    state_parts.append(f"{servo} state={state} angle={angle}")
            state_text = ", ".join(state_parts)
            self.opencv_readout_label.setText(f"Live {self.get_active_route_label()} vision states: [{state_text}]")
            self.latest_pose_value.setText(f"Vision binary states: [{state_text}]")

            now = monotonic()
            if now - self.last_auto_log_ts >= 1.0:
                self.add_log(f"Vision binary states streamed over {self.get_active_route_label()}: [{state_text}].", "info")
                self.last_auto_log_ts = now

    def stop_opencv(self):
        if self.opencv_controller:
            self.opencv_controller.stop()
            self.opencv_controller = None
            self.set_camera_placeholder(
                self.camera_label,
                "Vision feed is idle.\nConnect wireless or serial and start tracking to stream angles to the ESP32.",
            )
            self.opencv_readout_label.setText("No live pose yet.")
            self.safety_state_value.setText("Camera released from vision tracking.")
            self.add_log("Vision tracking stopped.", "warning")
            if self.active_motion_source == "vision":
                self.active_motion_source = None
        self.update_dashboard()

    def update_camera(self, pixmap):
        self.update_camera_surface(self.camera_label, pixmap)

    def start_gesture(self):
        if self.is_calibration_running():
            QMessageBox.warning(self, "Calibration Active", "Stop Self Sync Calibration before starting gesture tracking.")
            return
        if not GESTURE_MEDIAPIPE:
            QMessageBox.warning(self, "MediaPipe Missing", "Install MediaPipe to enable gesture tracking.")
            return
        if not self.get_active_control_route():
            QMessageBox.warning(self, "Control Link Required", "Connect wireless or serial before starting gesture tracking.")
            return
        if self.gesture_controller:
            self.add_log("Gesture tracking is already running.", "info")
            return
        if self.opencv_controller:
            self.add_log("Stopping vision tracking so the camera can switch to gesture mode.", "warning")
            self.stop_opencv()

        self.gesture_controller = HandGestureController()
        self.gesture_controller.frame_signal.connect(self.update_gesture_camera)
        self.gesture_controller.gesture_signal.connect(self.send_gesture_data)
        self.gesture_controller.start()
        self.active_motion_source = "gesture"
        self.last_gesture_states = {}
        self.gesture_readout_label.setText("Gesture tracking is warming up.")
        self.safety_state_value.setText(f"Camera reserved for {self.get_active_route_label()} gesture control.")
        self.add_log(f"Hand gesture tracking started over {self.get_active_route_label()}.", "success")
        self.update_dashboard()

    def stop_gesture(self):
        if self.gesture_controller:
            self.gesture_controller.stop()
            self.gesture_controller = None
            self.set_camera_placeholder(
                self.gesture_camera_label,
                "Gesture feed is idle.\nConnect wireless or serial and start hand tracking to drive fingers and wrist.",
            )
            self.gesture_readout_label.setText("Awaiting your hand.")
            self.safety_state_value.setText("Camera released from gesture control.")
            self.add_log("Hand gesture tracking stopped.", "warning")
            if self.active_motion_source == "gesture":
                self.active_motion_source = None
            self.last_gesture_states = {}
        self.update_dashboard()

    def update_gesture_camera(self, pixmap):
        self.update_camera_surface(self.gesture_camera_label, pixmap)

    def send_gesture_data(self, gesture_data):
        if not self.get_active_control_route():
            return
        if self.active_motion_source != "gesture":
            return

        thumb_rotate_live = gesture_data.get(
            "thumb_rotate_live",
            1 if gesture_data.get("thumb_bend", gesture_data.get("thumb_rotate", 90)) >= 90 else 0,
        )
        thumb_rotate_angle = self.log_thumb_rotate_live_value(thumb_rotate_live, "gesture")
        thumb_rotate_state = int(bool(thumb_rotate_live))
        print(
            "source=gesture stage=mapping servo=thumb_rotate "
            f"state={thumb_rotate_state} angle={thumb_rotate_angle} mapping=0->90,1->180"
        )
        commands = [
            ("thumb_rotate", thumb_rotate_angle, thumb_rotate_state),
            ("index", 180 if gesture_data["index"] else 0, int(bool(gesture_data["index"]))),
            ("middle", 180 if gesture_data["middle"] else 0, int(bool(gesture_data["middle"]))),
            ("ring", 180 if gesture_data["ring"] else 0, int(bool(gesture_data["ring"]))),
            ("pinky", 180 if gesture_data["pinky"] else 0, int(bool(gesture_data["pinky"]))),
            ("wrist", gesture_data["wrist"], None),
        ]

        for servo_name, angle, state in commands:
            if state is not None and self.last_gesture_states.get(servo_name) == state:
                continue
            if not self.send_servo_command("gesture", servo_name, angle, log=False, state=state):
                return
            if state is not None:
                self.last_gesture_states[servo_name] = state

        readout = (
            f"Thumb signal {gesture_data['thumb_bend']} -> Thumb Rotate {int(bool(thumb_rotate_live))}:{thumb_rotate_angle} | "
            f"Index {gesture_data['index']} | Middle {gesture_data['middle']} | "
            f"Ring {gesture_data['ring']} | Pinky {gesture_data['pinky']} | "
            f"Wrist {gesture_data['wrist']}"
        )
        self.gesture_readout_label.setText(readout)
        self.latest_pose_value.setText(
            f"Gesture payload: thumb_rotate state={int(bool(thumb_rotate_live))} angle={thumb_rotate_angle} "
            f"I{gesture_data['index']} M{gesture_data['middle']} "
            f"R{gesture_data['ring']} K{gesture_data['pinky']} "
            f"W{gesture_data['wrist']}"
        )

        now = monotonic()
        if now - self.last_gesture_log_ts >= 1.0:
            self.add_log(f"Gesture payload streamed over {self.get_active_route_label()}.", "info")
            self.last_gesture_log_ts = now

    def emergency_stop(self):
        calibration_was_active = self.is_calibration_running()
        if calibration_was_active:
            self.calibration_controller.stop_self_sync_calibration("CALIBRATION_ABORTED", show_report=False)

        self.stop_opencv()
        self.stop_gesture()

        self.send_pose_to_all_transports(
            self.servo_safety.default_pose_list(),
            source="emergency",
            log=True,
            force=True,
        )

        if calibration_was_active:
            self.safety_state_value.setText("CALIBRATION_ABORTED. Hand open requested and wrist returned to neutral.")
        else:
            self.safety_state_value.setText("Emergency stop executed. Hand open requested and wrist returned to neutral.")
        self.add_log("Emergency stop executed.", "error")
        self.update_dashboard()

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Escape:
            self.emergency_stop()
            event.accept()
            return
        super().keyPressEvent(event)

    def closeEvent(self, event):
        self.emergency_stop()
        self.disconnect_serial()
        self.disconnect_wireless()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setFont(QFont("Bahnschrift", 10))
    window = MainWindow()
    window.show()
    QTimer.singleShot(350, window.show_startup_calibration_prompt)
    sys.exit(app.exec_())
