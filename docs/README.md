# Prosthetic Hand Control System

A desktop software + ESP32 firmware stack for prosthetic hand control, USB setup, wireless IoT control, camera tracking, and health telemetry.

Software made by Abishek M.

## Features

- ESP32 firmware with USB serial setup, serial-primary servo control, WiFi TCP control, and timeout safety
- PyQt5 desktop studio with black/purple UI
- ESP32 WiFi credentials saved from the software, without editing firmware every time
- ESP32 device name/hostname saved from the software
- Serial-first control for manual sliders, command presets, OpenCV tracking, and gesture tracking, with optional WiFi TCP control
- Serial health telemetry for MAX30105/MAX30102-style sensor reporting and buzzer mode
- MediaPipe camera tracking for OpenCV and gesture modes

## Hardware

- ESP32 board
- 8 servo motors: thumb, index, middle, ring, pinky, wrist, thumb rotate, elbow
- MAX30105/MAX30102 pulse sensor on I2C: SDA=21, SCL=22
- Buzzer on pin 19
- Webcam for hand tracking
- USB cable for setup and serial telemetry

## Install

1. Install Python dependencies:
   ```bash
   pip install -r requirements.txt
   ```
2. Upload `firmware/esp32_code.ino` to the ESP32.
3. Run the app:
   ```bash
   python app/main.py
   ```

## WiFi And Rename Flow

1. Connect the ESP32 over USB serial.
2. In the Serial Link card, enter WiFi SSID/password.
3. Click **Save WiFi To ESP32**.
4. Optionally enter an ESP32 name and click **Rename ESP32**.
5. Click **Reboot ESP32**.
6. After reboot, read the ESP32 IP from the app log or serial output.
7. In Wireless IoT Control, enter that IP and connect on TCP port `8080`.

## Control Routes

- **Auto**: Uses USB serial when connected, otherwise WiFi TCP.
- **Wireless**: Uses WiFi TCP only.
- **Serial**: Uses USB serial only.

Health monitoring commands still use USB serial.
If the ESP32 keeps trying to join a network you do not have, use the serial command `WIFI:OFF` or the app's Disable WiFi button. The firmware will stay in serial-only mode until WiFi is re-enabled by saving credentials again.

## Protocol

- USB baud: `115200`
- WiFi TCP port: `8080`
- Full pose packet: `<T,I,M,R,K,W,O,E>`
- Serial full pose: `POSE,T,I,M,R,K,W,O,E`
- Servo commands: `thumb,value`, `index,value`, `middle,value`, `ring,value`, `pinky,value`, `wrist,value`, `thumb_rotate,value`, `elbow,value`
- Legacy axis aliases still work: `T,value`, `I,value`, `M,value`, `R,value`, `K,value`, `W,value`, `O,value`, `E,value`
- Presets: `G`, `R`, `T`, `ER`, `EH`, `EF`, `WR`, `WH`, `WF`, `TO`, `TC`
- WiFi setup: `SSID:your_ssid PASS:your_password`
- Disable WiFi auto-connect: `WIFI:OFF`
- Rename ESP32: `NAME:your_device_name`
- Reboot ESP32: `REBOOT`

## Active Firmware Pins

- Thumb: 27
- Index: 32
- Middle: 14
- Ring: 12
- Pinky: 13
- Wrist: 26
- Thumb rotate: 33
- Elbow: 25
- I2C SDA/SCL: 21/22
- Buzzer: 19

## Notes

- OpenCV and gesture modes can run over wireless after the ESP32 is connected to WiFi.
- The desktop app uses serial for first-time WiFi setup and for health telemetry.
- Blynk credentials are still configured separately with `BLYNK:ssid:password`.
- `thumb_rotate` is clamped to `90-180` in Python and again in ESP32 firmware.

## License

Educational and research use.
