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

    def getActualQ(self):
        self.abrufe += 1
        return list(self.q)

    def getActualTCPSpeed(self):
        return [0.0] * 6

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

    def senden(self, zeile, timeout=30):
        self.gesendet.append(zeile)
        if self.rr is not None and self.bewegt_sich:
            m = re.match(r"movej\(\[([^\]]+)\]", zeile)
            if m:
                self.rr.q = np.array([float(v) for v in m.group(1).split(",")])
            m = re.match(r"write_output_integer_register\((\d+), (-?\d+)\)", zeile)
            if m:
                self.rr.register[int(m.group(1))] = int(m.group(2))
        return f"ack: {len(self.gesendet)}: {zeile}"

    def schliessen(self):
        pass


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
