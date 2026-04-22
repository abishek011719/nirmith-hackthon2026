import socket
import threading
import time
import serial
import serial.tools.list_ports

class WiFiCommunicator:
    def __init__(self, ip, port=8080):
        self.ip = ip
        self.port = port
        self.sock = None
        self.connected = False
        self.lock = threading.Lock()

    def connect(self):
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(5)
            self.sock.connect((self.ip, self.port))
            self.connected = True
            return True
        except Exception as e:
            print(f"Connection failed: {e}")
            return False

    def disconnect(self):
        with self.lock:
            if self.sock:
                self.sock.close()
                self.sock = None
            self.connected = False

    def send_angles(self, angles):
        if not self.connected:
            return False
        data = f"<{','.join(map(str, angles))}>\n"
        try:
            with self.lock:
                self.sock.sendall(data.encode())
            return True
        except Exception as e:
            print(f"Send failed: {e}")
            self.connected = False
            return False

    def is_connected(self):
        return self.connected

class SerialCommunicator:
    def __init__(self, port, baudrate=115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.connected = False
        self.lock = threading.Lock()
        self.read_buffer = ""

    def connect(self):
        try:
            self.ser = serial.Serial(
                self.port,
                self.baudrate,
                timeout=0,
                write_timeout=1,
            )
            time.sleep(2)  # Wait for connection
            self.connected = True
            self.read_buffer = ""
            return True
        except Exception as e:
            print(f"Serial connection failed: {e}")
            return False

    def disconnect(self):
        with self.lock:
            if self.ser:
                self.ser.close()
                self.ser = None
        self.connected = False
        self.read_buffer = ""

    def send_command(self, command):
        if not self.connected or not self.ser:
            return False
        try:
            with self.lock:
                self.ser.write(f"{command}\n".encode())
            return True
        except Exception as e:
            print(f"Serial send failed: {e}")
            self.connected = False
            return False

    def read_lines(self):
        if not self.connected or not self.ser:
            return []

        try:
            with self.lock:
                waiting = self.ser.in_waiting
                if waiting:
                    self.read_buffer += self.ser.read(waiting).decode(errors="ignore")
        except Exception as e:
            print(f"Serial read failed: {e}")
            self.connected = False
            return []

        if "\n" not in self.read_buffer:
            return []

        parts = self.read_buffer.split("\n")
        self.read_buffer = parts[-1]
        return [line.strip() for line in parts[:-1] if line.strip()]

    def is_connected(self):
        return self.connected

def get_available_com_ports():
    ports = serial.tools.list_ports.comports()
    return [port.device for port in ports]
