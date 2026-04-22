import serial
import time

class WiFiManager:
    def __init__(self, port='COM3', baudrate=115200):
        self.port = port
        self.baudrate = baudrate

    def send_credentials(self, ssid, password):
        try:
            ser = serial.Serial(self.port, self.baudrate, timeout=1)
            time.sleep(2)  # Wait for ESP32 to be ready
            command = f"SSID:{ssid} PASS:{password}\n"
            ser.write(command.encode())
            response = ser.read(100).decode()
            ser.close()
            return "Credentials saved" in response
        except Exception as e:
            print(f"Serial error: {e}")
            return False