"""Greifer – alle haben dieselbe Schnittstelle: open(), close(), position(percent).

Neuen Greifer ergänzen: Klasse mit open()/close() schreiben und in create_gripper() eintragen.
"""
import socket
import time


class Gripper:
    def open(self):
        raise NotImplementedError

    def close(self):
        raise NotImplementedError

    def position(self, percent):
        """0 = ganz auf, 100 = ganz zu. Nur bei Greifern mit Positionsregelung."""
        raise NotImplementedError(f"{type(self).__name__} kann keine Zwischenpositionen")

    def disconnect(self):
        pass


class DummyGripper(Gripper):
    """Für die Simulation: tut nichts außer Ausgabe."""

    def open(self):
        print("  [Greifer] auf")

    def close(self):
        print("  [Greifer] zu")

    def position(self, percent):
        print(f"  [Greifer] Position {percent} %")


class RobotiqGripper(Gripper):
    """Robotiq 2F-85/2F-140/Hand-E. Voraussetzung: Robotiq-URCap ist am Roboter installiert
    (stellt Port 63352 bereit)."""

    PORT = 63352

    def __init__(self, ip, speed=150, force=100):
        self.sock = socket.create_connection((ip, self.PORT), timeout=5)
        self.speed, self.force = speed, force
        if self._get("STA") != 3:
            print("  [Robotiq] aktiviere ...")
            self._set(ACT=0)
            self._set(ACT=1)
            for _ in range(100):
                if self._get("STA") == 3:
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("Robotiq-Greifer ließ sich nicht aktivieren")

    def _cmd(self, text):
        self.sock.sendall((text + "\n").encode())
        return self.sock.recv(1024).decode().strip()

    def _set(self, **values):
        for k, v in values.items():
            if self._cmd(f"SET {k} {v}") != "ack":
                raise RuntimeError(f"Robotiq hat 'SET {k} {v}' nicht bestätigt")

    def _get(self, var):
        return int(self._cmd(f"GET {var}").split()[1])

    def _move(self, pos_0_255):
        self._set(POS=pos_0_255, SPE=self.speed, FOR=self.force, GTO=1)
        time.sleep(0.05)
        # OBJ: 0 = fährt noch, 1/2 = Objekt gegriffen, 3 = Ziel erreicht ohne Objekt
        for _ in range(100):
            obj = self._get("OBJ")
            if obj != 0:
                return obj in (1, 2)
            time.sleep(0.05)
        raise RuntimeError("Robotiq-Bewegung nicht fertig geworden")

    def open(self):
        print("  [Robotiq] auf")
        self._move(0)

    def close(self):
        """Gibt True zurück, wenn ein Objekt gegriffen wurde."""
        gripped = self._move(255)
        print(f"  [Robotiq] zu ({'Objekt gegriffen' if gripped else 'nichts gegriffen'})")
        return gripped

    def position(self, percent):
        print(f"  [Robotiq] Position {percent} %")
        return self._move(round(percent * 2.55))

    def disconnect(self):
        self.sock.close()


class IOGripper(Gripper):
    """Greifer über digitale Ausgänge: Magnetgreifer, Pneumatik, Zimmer mit IO-Ansteuerung."""

    def __init__(self, rtde_io, tool_output=True, pin=0, closed_is_on=True, second_pin=None, switch_time_s=0.3):
        self.io = rtde_io
        self.tool, self.pin, self.closed_is_on = tool_output, pin, closed_is_on
        self.second_pin, self.switch_time = second_pin, switch_time_s

    def _write(self, pin, value):
        if self.tool:
            self.io.setToolDigitalOut(pin, value)
        else:
            self.io.setStandardDigitalOut(pin, value)

    def _switch(self, closed):
        self._write(self.pin, closed == self.closed_is_on)
        if self.second_pin is not None:
            self._write(self.second_pin, closed != self.closed_is_on)
        time.sleep(self.switch_time)

    def open(self):
        print(f"  [IO-Greifer] auf (Pin {self.pin})")
        self._switch(False)

    def close(self):
        print(f"  [IO-Greifer] zu (Pin {self.pin})")
        self._switch(True)


class InterpreterGripper(Gripper):
    """Robotiq über das Pendant-Programm im Interpreter-Modus (PolyScope X: Knoten „Gripper Activate“ macht
    rq_open_and_wait/rq_close_and_wait bekannt). In der Simulation sind das Attrappen mit textmsg.
    senden: Funktion, die eine URScript-Zeile an den Interpreter schickt. Das Warten macht InterpreterRobot."""

    def __init__(self, senden, sim=False):
        self.senden, self.sim = senden, sim

    def open(self):
        print("  [Greifer] auf" + (" (Sim)" if self.sim else ""))
        self.senden("rq_open_and_wait()")

    def close(self):
        print("  [Greifer] zu" + (" (Sim)" if self.sim else ""))
        self.senden("rq_close_and_wait()")

    @staticmethod
    def positions_befehl(prozent, vorlage=None):
        """URScript-Zeile für 'prozent' geschlossen nach config.GREIFER_POSITION_BEFEHL (oder vorlage)."""
        import config
        vorlage = vorlage or config.GREIFER_POSITION_BEFEHL
        if not vorlage:
            raise RuntimeError("config.GREIFER_POSITION_BEFEHL ist nicht gesetzt – erst "
                               "robotik/tests/greifer_position_test.py ausführen.")
        p = max(0.0, min(100.0, float(prozent)))
        return vorlage.format(p=round(p), pos=round(p * 2.55), mm=round(config.GREIFER_HUB_MM * (1 - p / 100), 1))

    def move_prozent(self, prozent):
        print(f"  [Greifer] {prozent:.0f} % zu" + (" (Sim)" if self.sim else ""))
        self.senden("textmsg(\"Greifer Teilweg (Sim)\")" if self.sim else self.positions_befehl(prozent))


# Zimmer-Greifer mit eigenem URCap: dort meist über URScript-Funktionen oder Modbus.
# Vor Ort Doku des URCaps prüfen und hier als eigene Klasse ergänzen.


def create_gripper(kind, ip, get_rtde_io):
    """kind: "dummy" | "robotiq" | "io".  get_rtde_io: Funktion, die das RTDEIOInterface liefert."""
    import config

    if kind == "dummy":
        return DummyGripper()
    if kind == "robotiq":
        return RobotiqGripper(ip, **config.ROBOTIQ)
    if kind == "io":
        return IOGripper(get_rtde_io(), **config.IO_GRIPPER)
    raise ValueError(f"Unbekannter Greifer '{kind}' (erlaubt: dummy, robotiq, io)")
