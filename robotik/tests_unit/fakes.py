"""Test-Attrappen für Interpreter und RTDE-Empfang."""
import re
import socket
import threading

import numpy as np


class FakeRR:
    """Wie RTDEReceiveInterface: Gelenke, TCP-Geschwindigkeit, Ausgangsregister."""

    def __init__(self, q):
        self.q = np.array(q, float)
        self.register = {}
        self.abrufe = 0
        self.tcp_pose = [0.0] * 6         # wie getActualTCPPose: m + Rotationsvektor
        self.safety_mode, self.runtime_state, self.verbunden, self.schutzstopp = 1, 2, True, False

    def getActualQ(self):
        self.abrufe += 1
        return list(self.q)

    def getActualTCPSpeed(self):
        return [0.0] * 6

    def getActualTCPPose(self):
        return list(self.tcp_pose)

    def getSafetyMode(self):
        return self.safety_mode

    def getRuntimeState(self):
        return self.runtime_state

    def isConnected(self):
        return self.verbunden

    def isProtectiveStopped(self):
        return self.schutzstopp

    def getOutputIntRegister(self, nr):
        self.abrufe += 1
        return self.register.get(nr, 0)

    def disconnect(self):
        pass


class FakeInterpreter:
    """Merkt sich die gesendeten Zeilen. Führt movej und das Quittungsregister am FakeRR aus
    (nach 'verzoegerung' Registerabfragen), außer bewegt_sich=False."""

    def __init__(self, rr=None, bewegt_sich=True, verzoegerung=2):
        self.rr, self.bewegt_sich, self.verzoegerung = rr, bewegt_sich, verzoegerung
        self.gesendet = []
        self.unterbrechen_bei = None      # z. B. "movej": Strg+C beim Senden dieser Zeile

    def senden(self, zeile, timeout=30):
        self.gesendet.append(zeile)
        if self.unterbrechen_bei and zeile.startswith(self.unterbrechen_bei):
            raise KeyboardInterrupt
        if self.rr is not None and self.bewegt_sich:
            m = re.match(r"movej\(\[([^\]]+)\]", zeile)
            if m:
                self.rr.q = np.array([float(v) for v in m.group(1).split(",")])
            m = re.match(r"movel\(p\[([^\]]+)\]", zeile)
            if m:
                self.rr.tcp_pose = [float(v) for v in m.group(1).split(",")]
            m = re.match(r"write_output_integer_register\((\d+), (-?\d+)\)", zeile)
            if m:
                self.rr.register[int(m.group(1))] = int(m.group(2))
        return f"ack: {len(self.gesendet)}: {zeile}"

    def schliessen(self):
        pass


class FakeRobot:
    """Protokolliert Fahrten und Greiferbefehle; kommt an, außer bleibt_bei ist gesetzt."""

    def __init__(self, q, bleibt_bei=None):
        self.q = np.array(q, float)
        self.bleibt_bei = bleibt_bei
        self.fahrten = []

    def joints(self):
        return list(np.degrees(self.q))

    def move_j_rad(self, q, speed=None):
        self.fahrten.append(("move_j_rad", np.array(q)))
        self.q = np.array(self.bleibt_bei if self.bleibt_bei is not None else q, float)

    def move_l_matrix(self, T, speed=None):
        self.fahrten.append(("move_l_matrix", np.array(T)))

    def greifer_zu(self):
        self.fahrten.append(("greifer_zu", None))

    def greifer_auf(self):
        self.fahrten.append(("greifer_auf", None))

    def aufraeumen(self):
        self.fahrten.append(("aufraeumen", None))


class FakeServer:
    """TCP-Server auf einem freien Port: beantwortet jede Zeile mit self.antwort."""

    def __init__(self):
        self.antwort = "ack: 1: ok"
        self.sock = socket.socket()
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(1)
        self.port = self.sock.getsockname()[1]
        self.verbindung = None
        threading.Thread(target=self._laufen, daemon=True).start()

    def _laufen(self):
        try:
            self.verbindung, _ = self.sock.accept()
            puffer = b""
            while True:
                daten = self.verbindung.recv(4096)
                if not daten:
                    return
                puffer += daten
                while b"\n" in puffer:
                    _, puffer = puffer.split(b"\n", 1)
                    self.verbindung.sendall((self.antwort + "\n").encode())
        except OSError:
            return

    def schliessen(self):
        if self.verbindung is not None:
            self.verbindung.close()
        self.sock.close()
