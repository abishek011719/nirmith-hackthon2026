import socket
import threading
import time
import serial
import serial.tools.list_ports

class WiFiCommunicator:
    def __init__(self, ip, port=8080):
        self.ip = ip
        self.port = port
        self.connected = False
        self.lock = threading.Lock()
        self.last_response = ""

    def connect(self):
        response = self.send_command("PING", expect_response=True, mark_disconnected=False)
        if response:
            self.connected = True
            self.last_response = response
            return True
        self.connected = False
        return False

    def disconnect(self):
        self.connected = False

    def _send_line(self, line, expect_response=False):
        try:
            with self.lock:
                with socket.create_connection((self.ip, self.port), timeout=3) as sock:
                    sock.settimeout(3)
                    sock.sendall(f"{line}\n".encode())
                    if expect_response:
                        return sock.recv(256).decode(errors="ignore").strip()
                    return True
        except Exception as e:
            print(f"WiFi send failed: {e}")
            return False

    def send_angles(self, angles):
        return self.send_command(f"<{','.join(map(str, angles))}>")

    def send_command(self, command, expect_response=False, mark_disconnected=True):
        if not self.connected and mark_disconnected:
            return False

        response = self._send_line(command, expect_response=expect_response)
        if response:
            self.last_response = response if isinstance(response, str) else self.last_response
            return response
        if response is True:
            return True

        if mark_disconnected:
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
                self.ser.flush()
                time.sleep(0.003)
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
