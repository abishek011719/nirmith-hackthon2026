import sys
import os
from datetime import datetime
from time import monotonic

# Add parent directory to Python path to enable module imports
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

# Import MediaPipe-powered modules before PyQt on this Windows setup.
from modules.communication import SerialCommunicator, get_available_com_ports
from modules.hand_gesture_control import (
    HandGestureController,
    MEDIAPIPE_AVAILABLE as GESTURE_MEDIAPIPE,
)
from modules.opencv_control import MEDIAPIPE_AVAILABLE, OpenCVController

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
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


class MainWindow(QMainWindow):
    SERIAL_AXIS_CODES = ["T", "I", "M", "R", "K", "W", "O", "E"]

    def __init__(self):
        super().__init__()
        self.servo_names = [
            "Thumb",
            "Index",
            "Middle",
            "Ring",
            "Pinky",
            "Wrist",
            "Thumb Rotate",
            "Elbow"
        ]
        self.serial_communicator = None
        self.opencv_controller = None
        self.gesture_controller = None
        self.metric_labels = {}
        self.slider_value_labels = []
        self.sliders = []
        self.last_auto_log_ts = 0.0
        self.last_gesture_log_ts = 0.0
        self.health_bpm = 0
        self.health_spo2 = 0
        self.finger_present = False
        self.buzzer_enabled = True
        self.health_live_enabled = False
        self.show_mode_active = False
        self.show_mode_step_index = 0
        self.show_mode_cycle_count = 0
        self.show_mode_sequence = [
            {
                "title": "Grand Opening",
                "detail": "Open palm with a centered wrist to welcome the audience.",
                "pose": [0, 0, 0, 0, 0, 90, 90],
                "delay_ms": 700,
            },
            {
                "title": "Thumb Rotation Reveal",
                "detail": "Rotate the thumb platform to show the extra servo channel.",
                "pose": [0, 0, 0, 0, 0, 90, 170],
                "delay_ms": 700,
            },
            {
                "title": "Power Grip",
                "detail": "Close every finger for a confident grasp pose.",
                "pose": [180, 180, 180, 180, 180, 95, 170],
                "delay_ms": 850,
            },
            {
                "title": "Precision Tripod",
                "detail": "Show thumb, index, and middle working together for precision handling.",
                "pose": [180, 180, 180, 0, 0, 105, 160],
                "delay_ms": 800,
            },
            {
                "title": "Point Gesture",
                "detail": "Highlight index isolation while the thumb stays engaged.",
                "pose": [120, 0, 180, 180, 180, 100, 150],
                "delay_ms": 750,
            },
            {
                "title": "Wrist Sweep Left",
                "detail": "Sweep the wrist left for a stage-style presentation motion.",
                "pose": [0, 0, 0, 0, 0, 40, 110],
                "delay_ms": 600,
            },
            {
                "title": "Wrist Sweep Right",
                "detail": "Sweep the wrist right and keep the hand open to feel expressive.",
                "pose": [0, 0, 0, 0, 0, 140, 110],
                "delay_ms": 600,
            },
            {
                "title": "Finger Cascade",
                "detail": "Close fingers in a staged cascade pose for a premium demo look.",
                "pose": [0, 180, 140, 100, 60, 90, 150],
                "delay_ms": 700,
            },
            {
                "title": "Hero Pose",
                "detail": "Finish centered with a strong thumb-rotation showcase.",
                "pose": [90, 35, 35, 35, 35, 90, 170],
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

        self.setWindowTitle("BlackNox Prosthetic + Health Studio")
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
            QTextEdit {
                background: #05030a;
                border: 1px solid #2d1a40;
                border-radius: 16px;
                padding: 10px 12px;
                color: #f0e7ff;
                selection-background-color: #8b5cf6;
            }
            QComboBox:focus,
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

    def build_hero_card(self):
        hero = QFrame()
        hero.setObjectName("HeroCard")
        layout = QHBoxLayout(hero)
        layout.setContentsMargins(28, 28, 28, 28)
        layout.setSpacing(24)

        left = QVBoxLayout()
        left.setSpacing(10)

        eyebrow = QLabel("SERIAL-FIRST PROSTHETIC STUDIO")
        eyebrow.setObjectName("HeroEyebrow")
        title = QLabel("Dark black and purple, tuned for live control")
        title.setObjectName("HeroTitle")
        title.setWordWrap(True)
        subtitle = QLabel(
            "This cockpit is now built around one direct serial link. Manual sliders move the hand in real time, "
            "command presets stay one click away, and camera modes plus health telemetry share the same hardware channel."
        )
        subtitle.setObjectName("HeroSubtitle")
        subtitle.setWordWrap(True)

        tags_layout = QHBoxLayout()
        tags_layout.setSpacing(10)
        tags_layout.addWidget(self.create_tag_pill("Serial 115200"))
        tags_layout.addWidget(self.create_tag_pill("Live Slider Control"))
        tags_layout.addWidget(self.create_tag_pill("Gesture + Vision"))
        tags_layout.addWidget(self.create_tag_pill("7 Servo Axes"))
        tags_layout.addWidget(self.create_tag_pill("SpO2 + Buzzer"))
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
            "Connect the serial line and the studio will arm live manual control immediately."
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
            layout, "Serial Link", "Offline", "The single hardware channel for the whole app."
        )
        self.metric_labels["manual"] = self.create_metric_card(
            layout, "Manual Live", "Idle", "Every slider writes directly to the ESP32."
        )
        self.metric_labels["vision"] = self.create_metric_card(
            layout, "Vision", "Idle", "OpenCV tracking now streams over serial."
        )
        self.metric_labels["gesture"] = self.create_metric_card(
            layout, "Gesture", "Idle", "Finger and wrist tracking over serial."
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
            "Pick the active COM port and connect. Manual sliders, presets, OpenCV, and gesture control all use this one line.",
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

        layout.addLayout(status_row)
        layout.addLayout(port_row)
        layout.addLayout(controls)
        return card

    def build_studio_card(self):
        card, layout = self.create_panel_card(
            "Workflow",
            "Serial Live Notes",
            "Manual control no longer waits for a send button. If you drag a slider while serial is connected, the servo moves immediately.",
        )

        bullets = QLabel(
            "Studio behavior now:\n"
            "- Manual sliders stream direct serial axis commands\n"
            "- OpenCV tracking uses serial instead of WiFi\n"
            "- Gesture control stays on serial\n"
            "- SpO2 and BPM reports come back on the same port\n"
            "- The visual language is black with purple accents"
        )
        bullets.setObjectName("CardDescription")
        bullets.setWordWrap(True)

        self.manual_live_status_label = QLabel("Live slider control activates as soon as the serial link comes online.")
        self.manual_live_status_label.setObjectName("TelemetryValue")
        self.manual_live_status_label.setWordWrap(True)

        layout.addWidget(self.manual_live_status_label)
        layout.addWidget(bullets)
        layout.addStretch()
        return card

    def build_tabs_panel(self):
        card, layout = self.create_panel_card(
            "Control",
            "Operation Deck",
            "Everything below is tuned for serial-first prosthetic testing.",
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
            "Drag any slider and the matching servo command is written instantly over serial. No separate send step."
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

        for index, name in enumerate(self.servo_names):
            slider_card = QFrame()
            slider_card.setObjectName("SliderCard")
            slider_layout = QHBoxLayout(slider_card)
            slider_layout.setContentsMargins(18, 16, 18, 16)
            slider_layout.setSpacing(14)

            label_column = QVBoxLayout()
            label_column.setSpacing(2)
            name_label = QLabel(name)
            name_label.setObjectName("ServoName")
            meta_label = QLabel(f"Axis {self.SERIAL_AXIS_CODES[index]} | Range 0-180 degrees")
            meta_label.setObjectName("ServoMeta")
            label_column.addWidget(name_label)
            label_column.addWidget(meta_label)

            slider = QSlider(Qt.Horizontal)
            slider.setRange(0, 180)
            if name == "Thumb Rotate":
                slider.setRange(90, 180)
                meta_label.setText("Range 90-180 degrees")
            if name in ["Thumb", "Index", "Middle", "Ring", "Pinky"]:
                slider.setValue(0)
            else:
                slider.setValue(90)

            value_label = QLabel("90 deg")
            value_label.setObjectName("ServoValue")
            value_label.setAlignment(Qt.AlignCenter)
            value_label.setMinimumWidth(88)

            slider.valueChanged.connect(
                lambda value, idx=index, lbl=value_label: self.update_slider_display(idx, value, lbl)
            )
            slider.sliderReleased.connect(
                lambda idx=index: self.handle_slider_release(idx)
            )

            presets = QHBoxLayout()
            presets.setSpacing(8)
            if name == "Thumb Rotate":
                preset_angles = [("90", 90), ("135", 135), ("180", 180)]
            else:
                preset_angles = [("0", 0), ("90", 90), ("180", 180)]
            for text, angle in preset_angles:
                preset_btn = QPushButton(text)
                self.style_button(preset_btn, "ghost", compact=True)
                preset_btn.clicked.connect(lambda _, slider_ref=slider, target=angle: slider_ref.setValue(target))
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
            layout.addWidget(slider_card)

        action_row = QHBoxLayout()
        action_row.setSpacing(10)
        neutral_btn = QPushButton("Reset All To Neutral")
        self.style_button(neutral_btn, "primary")
        neutral_btn.clicked.connect(self.reset_manual_sliders)

        open_btn = QPushButton("Open Hand")
        self.style_button(open_btn, "ghost")
        open_btn.clicked.connect(lambda: self.send_serial_command("R", "Open Hand"))

        action_row.addWidget(neutral_btn)
        action_row.addWidget(open_btn)
        action_row.addStretch()
        layout.addLayout(action_row)
        layout.addStretch()
        return tab

    def build_command_tab(self):
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(6, 10, 6, 6)
        layout.setSpacing(14)

        self.command_feedback_label = QLabel("Command presets write directly to the serial line.")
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
            "Vision feed is idle.\nConnect serial and start tracking to stream angles over the hardware line."
        )

        side_card, side_layout = self.create_panel_card(
            "Tracking",
            "OpenCV Over Serial",
            "This mode converts a detected hand into a seven-axis pose and streams it over serial instead of WiFi.",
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
            "- Serial must be connected\n"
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
                "MediaPipe is unavailable.\nUse Python 3.7-3.11 with the required dependencies.",
            )

        return tab

    def build_gesture_tab(self):
        tab = QWidget()
        layout = QHBoxLayout(tab)
        layout.setContentsMargins(6, 10, 6, 6)
        layout.setSpacing(16)

        self.gesture_camera_label = self.create_camera_surface(
            "Gesture feed is idle.\nConnect serial and start hand tracking to drive fingers and wrist."
        )

        side_card, side_layout = self.create_panel_card(
            "Tracking",
            "Gesture Pilot",
            "Track finger states and wrist rotation inside the control zone, then stream them directly over serial.",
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
            "- Connect serial first\n"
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
            "Serial axis commands:\n"
            "- T Thumb, I Index, M Middle, R Ring, K Pinky\n"
            "- W Wrist, O Thumb Rotate, E Elbow\n"
            "- Presets: G, R, T, ER, EH, EF, WR, WH, WF, TO, TC\n"
            "- Health monitor: HEALTH,1 start | HEALTH,0 stop | HEALTH? once\n"
            "- Health reports: REPORT,bpm,spo2 | Buzzer: BZ,1 or BZ,0"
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
        pose = ", ".join(str(slider.value()) for slider in self.sliders) if self.sliders else ""
        self.manual_pose_label.setText(f"Pose vector: [{pose}]")

    def update_slider_display(self, index, value, label):
        if index >= len(self.slider_value_labels):
            return

        servo_name = self.servo_names[index]
        axis_code = self.SERIAL_AXIS_CODES[index]
        label.setText(f"{value} deg")
        self.update_manual_pose_preview()
        self.latest_pose_value.setText(
            f"Manual live pose: [{', '.join(str(slider.value()) for slider in self.sliders)}]"
        )
        self.manual_axis_feedback_label.setText(
            f"{servo_name} on axis {axis_code} is staged at {value} degrees."
        )
        self.safety_state_value.setText("Safety state normal.")

    def handle_slider_release(self, index):
        if index >= len(self.sliders):
            return

        servo_name = self.servo_names[index]
        axis_code = self.SERIAL_AXIS_CODES[index]
        value = self.sliders[index].value()

        if self.serial_communicator and self.serial_communicator.is_connected():
            self.send_axis_command(axis_code, value, source="Manual", log=False)
            self.add_log(
                f"Manual live command committed: {servo_name} [{axis_code}] -> {value} degrees.",
                "success",
            )
        else:
            self.add_log(
                f"Manual slider moved for {servo_name}, but serial is not connected yet.",
                "warning",
            )

    def reset_manual_sliders(self):
        servo_names = ["Thumb", "Index", "Middle", "Ring", "Pinky", "Wrist", "Thumb Rotate", "Elbow"]
        for i, slider in enumerate(self.sliders):
            if servo_names[i] in ["Thumb", "Index", "Middle", "Ring", "Pinky"]:
                slider.setValue(0)
            else:
                slider.setValue(90)
        self.add_log("All manual axes reset to relax state.", "warning")
        self.safety_state_value.setText("Relax pose staged.")

    def update_dashboard(self):
        serial_live = bool(self.serial_communicator and self.serial_communicator.is_connected())
        opencv_live = self.opencv_controller is not None
        gesture_live = self.gesture_controller is not None

        self.set_status_pill(
            self.serial_status_label,
            "Connected" if serial_live else "Offline",
            "connected" if serial_live else "disconnected",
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
            self.metric_labels["manual"],
            "Armed" if serial_live else "Idle",
            "accent" if serial_live else "alert",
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

        if gesture_live:
            self.mode_value_label.setText("Gesture Pilot")
            self.mode_detail_label.setText("Finger and wrist states are streaming over the serial line.")
            self.route_value_label.setText("Camera -> MediaPipe -> Serial -> ESP32")
        elif opencv_live:
            self.mode_value_label.setText("Vision Tracking")
            self.mode_detail_label.setText("OpenCV is shaping a seven-axis pose over the serial line.")
            self.route_value_label.setText("Camera -> MediaPipe -> Serial -> ESP32")
        elif serial_live:
            self.mode_value_label.setText("Manual Live")
            self.mode_detail_label.setText("Every slider move writes immediately to the prosthetic over serial.")
            self.route_value_label.setText("GUI sliders and commands -> Serial -> ESP32")
        else:
            self.mode_value_label.setText("Standby")
            self.mode_detail_label.setText("Connect the serial link to arm live manual control.")
            self.route_value_label.setText("No active control route yet.")

        if serial_live:
            self.manual_live_status_label.setText(
                "Serial is online. Manual sliders are hot, and the same link also carries SpO2 and BPM reports."
            )
        else:
            self.manual_live_status_label.setText(
                "Serial is offline. You can stage values now, but motion begins only after connection."
            )

        if hasattr(self, "health_live_start_btn"):
            self.health_live_start_btn.setEnabled(serial_live and not self.health_live_enabled)
            self.health_live_stop_btn.setEnabled(serial_live and self.health_live_enabled)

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

    def check_connections(self):
        if self.serial_communicator and not self.serial_communicator.is_connected():
            self.serial_communicator.disconnect()
            self.serial_communicator = None
            self.serial_helper_label.setText("Serial link dropped. Reconnect to continue hardware control.")
            self.add_log("Serial connection lost.", "error")
            self.health_live_enabled = False
            self.reset_health_display()
            self.update_dashboard()

    def advance_show_mode(self):
        """Advance to the next show mode in the demonstration sequence"""
        # This method handles automatic progression through different show modes
        # Implementation depends on what show modes are available
        pass

    def send_axis_command(self, axis_code, value, source="Manual", log=False):
        if not self.serial_communicator or not self.serial_communicator.is_connected():
            return False

        if self.serial_communicator.send_command(f"{axis_code},{value}"):
            if log:
                self.add_log(f"{source} axis command sent: {axis_code},{value}.", "success")
            return True

        if log:
            self.add_log(f"{source} axis command failed: {axis_code},{value}.", "error")
        return False

    def send_pose_over_serial(self, angles, source="Vision", log=False):
        for axis_code, value in zip(self.SERIAL_AXIS_CODES, angles):
            if not self.send_axis_command(axis_code, value, source=source, log=False):
                return False

        if log:
            pose_text = ", ".join(map(str, angles))
            self.add_log(f"{source} pose streamed over serial: [{pose_text}].", "info")
        return True

    def send_serial_command(self, command, label=None):
        if not self.serial_communicator:
            QMessageBox.warning(self, "Serial Required", "Connect serial before sending commands.")
            return

        if self.serial_communicator.send_command(command):
            action_name = label or command
            self.command_feedback_label.setText(f"Last preset fired: {action_name} [{command}]")
            self.latest_pose_value.setText(f"Serial command sent: {command}")
            self.add_log(f"Serial command sent: {command}.", "success")
        else:
            self.add_log(f"Serial command failed: {command}.", "error")

    def start_opencv(self):
        if not MEDIAPIPE_AVAILABLE:
            QMessageBox.warning(self, "MediaPipe Missing", "Install MediaPipe to enable OpenCV tracking.")
            return
        if not self.serial_communicator:
            QMessageBox.warning(self, "Serial Required", "Connect serial before starting vision tracking.")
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
        self.opencv_readout_label.setText("Vision tracking is warming up.")
        self.safety_state_value.setText("Camera reserved for serial vision tracking.")
        self.add_log("Vision tracking started.", "success")
        self.update_dashboard()

    def send_auto_angles(self, angles):
        print(f"OpenCV sending angles: {angles}")  # Debug output
        if self.send_pose_over_serial(angles, source="Vision", log=False):
            pose_text = ", ".join(map(str, angles))
            self.opencv_readout_label.setText(f"Live serial pose: [{pose_text}]")
            self.latest_pose_value.setText(f"Vision pose: [{pose_text}]")

            now = monotonic()
            if now - self.last_auto_log_ts >= 1.0:
                self.add_log(f"Vision pose streamed over serial: [{pose_text}].", "info")
                self.last_auto_log_ts = now

    def stop_opencv(self):
        if self.opencv_controller:
            self.opencv_controller.stop()
            self.opencv_controller = None
            self.set_camera_placeholder(
                self.camera_label,
                "Vision feed is idle.\nConnect serial and start tracking to stream angles over the hardware line.",
            )
            self.opencv_readout_label.setText("No live pose yet.")
            self.safety_state_value.setText("Camera released from vision tracking.")
            self.add_log("Vision tracking stopped.", "warning")
        self.update_dashboard()

    def update_camera(self, pixmap):
        self.update_camera_surface(self.camera_label, pixmap)

    def start_gesture(self):
        if not GESTURE_MEDIAPIPE:
            QMessageBox.warning(self, "MediaPipe Missing", "Install MediaPipe to enable gesture tracking.")
            return
        if not self.serial_communicator:
            QMessageBox.warning(self, "Serial Required", "Connect serial before starting gesture tracking.")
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
        self.gesture_readout_label.setText("Gesture tracking is warming up.")
        self.safety_state_value.setText("Camera reserved for gesture control.")
        self.add_log("Hand gesture tracking started.", "success")
        self.update_dashboard()

    def stop_gesture(self):
        if self.gesture_controller:
            self.gesture_controller.stop()
            self.gesture_controller = None
            self.set_camera_placeholder(
                self.gesture_camera_label,
                "Gesture feed is idle.\nConnect serial and start hand tracking to drive fingers and wrist.",
            )
            self.gesture_readout_label.setText("Awaiting your hand.")
            self.safety_state_value.setText("Camera released from gesture control.")
            self.add_log("Hand gesture tracking stopped.", "warning")
        self.update_dashboard()

    def update_gesture_camera(self, pixmap):
        self.update_camera_surface(self.gesture_camera_label, pixmap)

    def send_gesture_data(self, gesture_data):
        if not self.serial_communicator:
            return

        commands = [
            f"T,{gesture_data['thumb_bend']}",
            f"I,{gesture_data['index']}",
            f"M,{gesture_data['middle']}",
            f"R,{gesture_data['ring']}",
            f"K,{gesture_data['pinky']}",
            f"O,{gesture_data['thumb_rotate']}",
            f"W,{gesture_data['wrist']}",
        ]

        for cmd in commands:
            self.serial_communicator.send_command(cmd)

        readout = (
            f"Thumb {gesture_data['thumb_bend']} | Thumb Rotate {gesture_data['thumb_rotate']} | "
            f"Index {gesture_data['index']} | Middle {gesture_data['middle']} | "
            f"Ring {gesture_data['ring']} | Pinky {gesture_data['pinky']} | "
            f"Wrist {gesture_data['wrist']}"
        )
        self.gesture_readout_label.setText(readout)
        self.latest_pose_value.setText(
            f"Gesture payload: T{gesture_data['thumb_bend']} O{gesture_data['thumb_rotate']} "
            f"I{gesture_data['index']} M{gesture_data['middle']} "
            f"R{gesture_data['ring']} K{gesture_data['pinky']} "
            f"W{gesture_data['wrist']}"
        )

        now = monotonic()
        if now - self.last_gesture_log_ts >= 1.0:
            self.add_log("Gesture payload streamed over serial.", "info")
            self.last_gesture_log_ts = now

    def emergency_stop(self):
        self.stop_opencv()
        self.stop_gesture()

        if self.serial_communicator and self.serial_communicator.is_connected():
            self.serial_communicator.send_command("R")
            self.serial_communicator.send_command("W,90")
            self.serial_communicator.send_command("O,90")

        self.safety_state_value.setText("Emergency stop executed. Hand open requested and wrist returned to neutral.")
        self.add_log("Emergency stop executed.", "error")
        self.update_dashboard()

    def closeEvent(self, event):
        self.emergency_stop()
        self.disconnect_serial()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setFont(QFont("Bahnschrift", 10))
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
