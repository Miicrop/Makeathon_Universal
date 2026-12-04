"""PolyScopeBridge – Python spricht mit einem Programm, das am Pendant läuft.

Für den Fall: Der Roboter wird in PolyScope programmiert, Python liefert Infos (z. B. Vision).
Die Bridge steuert den Roboter NICHT (sonst würde das PolyScope-Programm beendet), sie
liest/schreibt nur Register und I/Os.

    from ur.bridge import PolyScopeBridge
    with PolyScopeBridge() as b:
        b.send_int(1, 1)          # PolyScope: read_input_integer_register(19)
        b.send_float(0, 123.4)    # PolyScope: read_input_float_register(18)
        b.read_int(0)             # PolyScope: write_output_integer_register(12, ...)

Fertiges Frage-Antwort-Muster: serve() bzw. programme/beispiel_polyscope_vision.py
"""
import time

from rtde_receive import RTDEReceiveInterface

from .robot import resolve_ip
from .robot_io import RobotIO


class PolyScopeBridge(RobotIO):
    def __init__(self, target=None):
        self.ip = resolve_ip(target)
        print(f"Bridge: verbinde mit {self.ip} (nur Register/I/O, keine Bewegung) ...")
        self.rr = RTDEReceiveInterface(self.ip)
        self._io = None
        self._get_io()
        print("Bridge verbunden.")

    def _get_io(self):
        if self._io is None:
            from rtde_io import RTDEIOInterface
            self._io = RTDEIOInterface(self.ip)
        return self._io

    def disconnect(self):
        for step in (self._io.disconnect, self.rr.disconnect):
            try:
                step()
            except Exception:
                pass

    def __enter__(self):
        return self

    def __exit__(self, typ, value, tb):
        if typ is KeyboardInterrupt:
            print("\nBridge beendet (Strg+C).")
        self.disconnect()
        return typ is KeyboardInterrupt

    def serve(self, handler):
        """Beantwortet Anfragen eines PolyScope-Programms, endlos (Strg+C beendet).

        Ablauf (Handshake über Slot 0 in beide Richtungen):
          PolyScope: write_output_integer_register(12, 1)        -> "Anfrage"
          Python:    ergebnis = handler(); Werte senden; send_int(0, 1)  -> "fertig"
          PolyScope: wartet auf read_input_integer_register(18) == 1, liest Werte,
                     write_output_integer_register(12, 0)
          Python:    send_int(0, 0)                              -> bereit für nächste Anfrage

        handler() gibt ein dict zurück, z. B. {"ints": [1], "floats": [x, y, z]}:
          ints   -> slots 1..4  (PolyScope: read_input_integer_register(19..22))
          floats -> slots 0..4  (PolyScope: read_input_float_register(18..22))
        """
        self.send_int(0, 0)
        print("Warte auf Anfragen von PolyScope ... (Strg+C beendet)")
        while True:
            self.wait_for_int(0, 1)
            result = handler() or {}
            for i, v in enumerate(result.get("ints", [])):
                self.send_int(1 + i, v)
            for i, v in enumerate(result.get("floats", [])):
                self.send_float(i, v)
            self.send_int(0, 1)
            print(f"  Anfrage beantwortet: {result}")
            self.wait_for_int(0, 0)
            self.send_int(0, 0)
            time.sleep(0.01)
