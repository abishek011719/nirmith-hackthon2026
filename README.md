# BlackNox Prosthetic + Health Studio

Desktop software and ESP32 firmware for prosthetic hand control, health telemetry, serial-primary control, and optional wireless IoT control.

Software made by Abishek M.

## Quick Start

1. Install Python dependencies:
   ```bash
   pip install -r requirements.txt
   ```
2. Upload `firmware/esp32_code.ino` once to the ESP32.
3. Run the app:
   ```bash
   python app/main.py
   ```
4. Connect USB serial and control the hand directly. WiFi setup is optional for untethered demos.
   If WiFi is unavailable, use the Disable WiFi button in the app to keep the ESP32 in serial-only mode.

Serial is the primary control route. Wireless control uses TCP port `8080` and remains available for manual sliders, presets, OpenCV vision tracking, and gesture tracking.

Safety note: `thumb_rotate` is clamped to `90-180` in both Python and ESP32 firmware.
