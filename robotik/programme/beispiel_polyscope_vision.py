"""Beispiel: Roboter wird am Pendant (PolyScope) programmiert, Python liefert die Vision-Infos.

1. Dieses Skript mit ▶ starten (läuft dauerhaft, Strg+C beendet).
2. Am Pendant das Programm starten, das Infos anfragt – Vorlage: robotik/polyscope/vision_anfrage.script

Pro Anfrage schaut die Kamera auf alle Slots und schickt je Slot eine Zahl an PolyScope:
    read_input_integer_register(19..22) = Slot 1..4
    0 = leer, 1 = Pluspol zur Kamera (bzw. plus links/oben), 2 = Minuspol zur Kamera (bzw. plus rechts/unten),
    -1 = unsicher
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # Projektordner (für vision/)
from ur import PolyScopeBridge  # noqa: E402

USE_VISION = True   # False = Testwerte ohne Kamera


def main():
    if USE_VISION:
        from vision.erkennen import Vision      # zuerst: macht vision/ importierbar
        from ausschnitte import CODES
        vision = Vision()

        def vision_auswerten():
            result = vision.lese()
            print("  Kamera:", {nr: e for nr, (e, _) in result.items()})
            return {"ints": [CODES[e] for _, (e, _) in sorted(result.items())]}
    else:
        def vision_auswerten():
            return {"ints": [1, 2, 0, 1]}

    with PolyScopeBridge() as b:
        b.serve(vision_auswerten)


if __name__ == "__main__":
    main()
