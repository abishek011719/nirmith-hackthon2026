# Prosthetic Hand Control System

A complete production-ready desktop software + ESP32 firmware for controlling a 6-servo prosthetic hand with premium UI, dual communication modes, real-time hand gesture tracking, and Blynk IoT integration.

## Features

- **ESP32 Firmware**: WiFi TCP server + Serial command support, servo control, timeout safety
- **Desktop GUI**: Premium black/purple themed PyQt5 interface with dual connection modes
- **Dual Communication**: WiFi (angle data) + Serial (hand gesture commands)
- **Hand Gesture Tracking**: Real-time MediaPipe-based finger and wrist tracking via webcam
- **Real-time Control**: Continuous servo updates over WiFi TCP and Serial
- **Command Mode**: Direct serial commands for hand, elbow, wrist, thumb controls
- **Multi-modal Input**: Manual sliders, live camera gesture tracking, command buttons
- **COM Port Detection**: Automatic detection of available serial ports
- **Robust Communication**: Threaded operations, connection monitoring, error handling
- **Safety Features**: Emergency stop, timeout protection, neutral positioning
- **Blynk IoT Integration**: Real-time SpO2 and heart rate monitoring via Blynk app
- **Health Monitoring**: MAX30105 sensor integration with buzzer alerts

## Hardware Requirements

- ESP32 board with additional pins for elbow (33) and thumb rotate (32)
- 8 servo motors: 6 for hand + 2 additional
- LED on pin 2 for status indication
- MAX30105 pulse oximeter sensor (I2C: SDA=21, SCL=22)
- Buzzer on pin 19 for health alerts
- Webcam for hand gesture tracking
- USB cable for serial communication

## Software Requirements

- Python 3.7+
- Arduino IDE for ESP32
- Required Python packages (see requirements.txt)
- Webcam with good lighting for accurate hand tracking
- Blynk app for mobile health monitoring

## Arduino Libraries Required

Install these in Arduino IDE:
- ESP32Servo
- MAX30105
- Blynk (for IoT integration)

## Installation

1. **Install Python Dependencies**:
   ```
   pip install -r requirements.txt
   ```

2. **ESP32 Setup**:
   - Install required Arduino libraries (ESP32Servo, MAX30105, Blynk)
   - Upload `esp32_code.ino` to your ESP32
   - On first boot, ESP32 creates AP "Hamara_Hand_Setup" for WiFi setup
   - Connect additional servos to pins 32 (thumb rotate) and 33 (elbow)
   - Connect MAX30105 sensor to I2C pins (SDA=21, SCL=22)

3. **Blynk Setup** (Optional):
   - Create Blynk account and new project
   - Copy template ID and auth token to ESP32 code
   - Set up Blynk dashboard with:
     - V1: Heart Rate (Gauge)
     - V2: SpO2 (Gauge)
     - V3: Manual Buzzer Control (Button)
     - V4: Finger Detection Status (LED)

4. **Run the Application**:
   ```
   python main.py
   ```

## Blynk Integration

To enable Blynk monitoring:

1. Send serial command: `BLYNK:YourWiFiSSID:YourWiFiPassword`
2. Reboot ESP32
3. Health data will appear in Blynk app automatically

## Usage

1. **Serial Connection**: Connect ESP32 via USB, select COM port in GUI
2. **WiFi Setup**: Use ESP32 AP mode or serial commands to configure WiFi
3. **Manual Control**: Use sliders to control individual servos
4. **Gesture Tracking**: Start vision tracking for hand gesture control
5. **Health Monitoring**: View SpO2 and heart rate in Blynk app

## Usage

### Connection Setup

1. **WiFi Setup**:
   - ESP32 starts in AP mode: "Hamara_Hand_Setup"
   - Use GUI Serial section to send WiFi credentials: `SSID:your_ssid PASS:your_pass`
   - ESP32 connects to WiFi and shows IP

2. **GUI Connections**:
   - **WiFi**: Enter ESP32 IP, click "Connect WiFi" for angle control
   - **Serial**: Select COM port, click "Connect Serial" for command/gesture control

### Control Modes

1. **Manual Control**: Use sliders to set servo angles (0-180°), send via WiFi

2. **Command Control**: Use buttons for predefined actions:
   - **Hand**: Grab (G), Open Hand (R), Tripod Grip (T)
   - **Elbow**: Rest (ER), Half (EH), Full (EF)
   - **Wrist**: Rest (WR), Half (WH), Full (WF)
   - **Thumb**: Open (TO), Close (TC)

3. **Hand Gesture Control**: Real-time hand tracking
   - Position hand in the yellow zone on camera
   - Thumb: Open (right) or Close (left based on x-position)
   - Fingers: Open (tip below PIP) or Closed (tip above PIP)
   - Wrist: Angle tracked smoothly (0-180°)
   - Automatic smoothing and noise filtering
   - ~20 FPS real-time control

4. **OpenCV Control**: Alternative camera gesture tracking

## Communication Protocols

- **WiFi TCP**: Port 8080, data format `<angle1,angle2,angle3,angle4,angle5,angle6>`
- **Serial**: 115200 baud
  - Finger commands: `I,value\n` `M,value\n` `R,value\n` `K,value\n`
  - Thumb/Wrist: `O,value\n` `W,value\n`
  - Predefined: `G\n` (grab), `R\n` (open), `T\n` (tripod)

## Hand Gesture Recognition

### Finger Detection
- **Index/Middle/Ring/Pinky**: Binary (0=open, 1=closed)
- Detection: Compares tip position to PIP joint
- **Thumb**: Binary (0=closed, 1=open)
- Detection: X-axis position relative to wrist

### Wrist Angle
- Calculated from wrist-to-index-base angle
- Range: -40° to +40° → Mapped to 0-180°
- Smoothing: 85% previous + 15% current (reduce jitter)

### Control Zone
- Visible as yellow rectangle on camera
- Red border: Hand outside zone (ignored)
- Green text: Hand tracking active
- Yellow zone edges at 20%-80% of frame

## UI Features

- **Premium Theme**: Black background with purple accents
- **Dual Connections**: Separate WiFi and Serial status indicators
- **COM Port Detection**: Dropdown shows available serial ports
- **Live Camera Feed**: Real-time gesture visualization
- **Tabbed Interface**: Organized control modes
- **Real-time Logs**: Activity monitoring
- **Emergency Stop**: Instant safety shutdown

## Troubleshooting

- Ensure ESP32 is on the same network for WiFi
- Check serial port selection for gesture commands
- Verify camera is working and positioned correctly
- Ensure good lighting for accurate hand detection
- Check logs in the GUI for errors
- MediaPipe issues: Use Python 3.7-3.11
- Hand not detected: Position hand in yellow zone with good lighting

## File Structure

- `main.py`: Main GUI application with premium theme
- `communication.py`: WiFi and Serial communication handlers
- `wifi_manager.py`: Serial WiFi credential setup
- `hand_gesture_control.py`: MediaPipe hand gesture tracking (YOUR CODE)
- `opencv_control.py`: Alternative gesture control
- `esp32_code.ino`: ESP32 firmware with dual communication
- `requirements.txt`: Python dependencies

## Technical Details

- **Servo Mapping**: Thumb(13), Index(12), Middle(14), Ring(27), Pinky(26), Wrist(25), ThumbRotate(32), Elbow(33)
- **Command Format**: Serial commands like `I,1\n`, `W,90\n`
- **Gesture Update Rate**: ~20 FPS
- **Timeout**: 5 seconds of no WiFi data resets servos to neutral
- **Theme**: Custom QSS styling for premium look
- **Threading**: Non-blocking UI with background communication
- **Smoothing**: Exponential moving average for wrist angle (85/15 weighted)

## License

This project is for educational and research purposes.# Prosthetic Hand Control System

A complete production-ready desktop software + ESP32 firmware for controlling a 6-servo prosthetic hand with premium UI and dual communication modes.

## Features

- **ESP32 Firmware**: WiFi TCP server + Serial command support, servo control, timeout safety
- **Desktop GUI**: Premium black/purple themed PyQt5 interface with dual connection modes
- **Dual Communication**: WiFi (angle data) + Serial (commands)
- **Real-time Control**: Continuous servo updates over WiFi TCP
- **Command Mode**: Direct serial commands for hand, elbow, wrist, thumb controls
- **Multi-modal Input**: Manual sliders, camera gesture tracking, voice commands, command buttons
- **COM Port Detection**: Automatic detection of available serial ports
- **Robust Communication**: Threaded operations, connection monitoring, error handling
- **Safety Features**: Emergency stop, timeout protection, neutral positioning

## Hardware Requirements

- ESP32 board with additional pins for elbow (33) and thumb rotate (32)
- 8 servo motors: 6 for hand + 2 additional
- LED on pin 2 for status indication
- Webcam for OpenCV mode
- Microphone for voice control

## Software Requirements

- Python 3.7+
- Arduino IDE for ESP32
- Required Python packages (see requirements.txt)
- **Note**: Voice control requires working microphone and PyAudio

## Installation

1. **Install Python Dependencies**:
   ```
   pip install -r requirements.txt
   ```

2. **ESP32 Setup**:
   - Install ESP32Servo library in Arduino IDE
   - Upload `esp32_code.ino` to your ESP32
   - On first boot, ESP32 creates AP "Hamara_Hand_Setup" for WiFi setup
   - Connect additional servos to pins 32 (thumb rotate) and 33 (elbow)

3. **Run the Application**:
   ```
   python main.py
   ```

## Usage

### Connection Setup

1. **WiFi Setup**:
   - ESP32 starts in AP mode: "Hamara_Hand_Setup"
   - Use GUI Serial section to send WiFi credentials: `SSID:your_ssid PASS:your_pass`
   - ESP32 connects to WiFi and shows IP

2. **GUI Connections**:
   - **WiFi**: Enter ESP32 IP, click "Connect WiFi" for angle control
   - **Serial**: Select COM port, click "Connect Serial" for command control

### Control Modes

1. **Manual Control**: Use sliders to set servo angles (0-180°), send via WiFi

2. **Command Control**: Use buttons for predefined actions:
   - **Hand**: Grab (G), Open (R), Tripod (T)
   - **Elbow**: Rest (ER), Half (EH), Full (EF)
   - **Wrist**: Rest (WR), Half (WH), Full (WF)
   - **Thumb**: Open (TO), Close (TC)

3. **OpenCV Control**: Camera gesture tracking (if MediaPipe available)

4. **Voice Control**: Speech commands: "open hand", "close hand", "grip", "relax"

## Communication Protocols

- **WiFi TCP**: Port 8080, data format `<angle1,angle2,angle3,angle4,angle5,angle6>`
- **Serial**: 115200 baud, commands like "G\n", "R\n", etc.

## UI Features

- **Premium Theme**: Black background with purple accents
- **Dual Connections**: Separate WiFi and Serial status indicators
- **COM Port Detection**: Dropdown shows available serial ports
- **Tabbed Interface**: Organized control modes
- **Real-time Logs**: Activity monitoring
- **Emergency Stop**: Instant safety shutdown

## Troubleshooting

- Ensure ESP32 is on the same network for WiFi
- Check serial port selection for commands
- Verify camera/microphone permissions
- Check logs in the GUI for errors
- MediaPipe issues: Use Python 3.7-3.11
- Audio issues: Ensure microphone is working and PyAudio is installed

## File Structure

- `main.py`: Main GUI application with premium theme
- `communication.py`: WiFi and Serial communication handlers
- `wifi_manager.py`: Serial WiFi credential setup
- `opencv_control.py`: Hand tracking (optional)
- `voice_control.py`: Speech recognition
- `esp32_code.ino`: ESP32 firmware with dual communication
- `requirements.txt`: Python dependencies

## Technical Details

- **Servo Mapping**: Thumb(13), Index(12), Middle(14), Ring(27), Pinky(26), Wrist(25), ThumbRotate(32), Elbow(33)
- **Command Format**: Single letters (G, R, T, ER, EH, EF, WR, WH, WF, TO, TC)
- **Timeout**: 5 seconds of no WiFi data resets servos to neutral
- **Theme**: Custom QSS styling for premium look
- **Threading**: Non-blocking UI with background communication

## License

This project is for educational and research purposes.