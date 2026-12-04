"""Arduino über USB (seriell). Passender Sketch: robotik/arduino/makeathon_arduino/makeathon_arduino.ino

    from ur import Arduino
    with Arduino() as a:                 # Port wird automatisch gesucht (oder Arduino("COM5"))
        a.set_pin(7, True)               # digitaler Ausgang (z. B. Relais für Elektromagnet)
        a.get_pin(2)                     # digitaler Eingang -> True/False
        a.get_analog(0)                  # Analogeingang A0 -> 0..1023
        a.ask("PING")                    # beliebiger Befehl -> Antwortzeile ("PONG")

Protokoll: eine Textzeile pro Befehl, der Arduino antwortet mit genau einer Zeile.
Eigene Befehle: im Sketch ergänzen und mit a.ask("MEIN_BEFEHL 1 2") aufrufen.
"""


class Arduino:
    def __init__(self, port=None, baud=115200, timeout=2.0):
        try:
            import serial
        except ImportError:
            raise ImportError("pyserial fehlt: .venv\\Scripts\\python -m pip install pyserial") from None
        self.port = port or self.find_port()
        # serial_for_url kann auch Test-Ports wie "loop://"
        self.ser = serial.serial_for_url(self.port, baudrate=baud, timeout=timeout)
        if not self.port.startswith("loop://"):
            import time
            time.sleep(2.0)  # Arduino startet beim Öffnen des Ports neu
            self.ser.reset_input_buffer()
        print(f"Arduino verbunden an {self.port}")

    @staticmethod
    def list_ports():
        from serial.tools import list_ports
        return [(p.device, p.description) for p in list_ports.comports()]

    @classmethod
    def find_port(cls):
        ports = cls.list_ports()
        for device, desc in ports:
            if any(k in desc for k in ("Arduino", "CH340", "USB-SERIAL", "USB Serial", "CP210")):
                return device
        if len(ports) == 1:
            return ports[0][0]
        raise RuntimeError(f"Arduino nicht eindeutig gefunden, Port angeben, z. B. Arduino('COM5'). "
                           f"Gefundene Ports: {ports or 'keine'}")

    # --- Grundfunktionen ----------------------------------------------------
    def send(self, line):
        self.ser.write((line.strip() + "\n").encode())

    def read_line(self):
        """Eine Zeile lesen ('' bei Timeout)."""
        return self.ser.readline().decode(errors="replace").strip()

    def ask(self, line):
        """Befehl senden und Antwortzeile zurückgeben."""
        self.ser.reset_input_buffer()
        self.send(line)
        reply = self.read_line()
        if not reply:
            raise TimeoutError(f"Arduino antwortet nicht auf '{line}'")
        if reply.startswith("ERR"):
            raise RuntimeError(f"Arduino: {reply}")
        return reply

    # --- Komfort (passend zum Beispiel-Sketch) ------------------------------
    def set_pin(self, pin, on):
        self.ask(f"OUT {pin} {1 if on else 0}")

    def get_pin(self, pin):
        return self.ask(f"IN {pin}") == "1"

    def get_analog(self, pin):
        return int(self.ask(f"AIN {pin}"))

    def disconnect(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.disconnect()
