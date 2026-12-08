"""Beispiel: Roboter wird am Pendant (PolyScope) programmiert, Python liefert die Vision-Infos.

1. Dieses Skript mit ▶ starten (läuft dauerhaft, Strg+C beendet).
2. Am Pendant das Programm starten, das Infos anfragt – Vorlage: robotik/polyscope/vision_anfrage.script

Pro Anfrage ruft die Bridge vision_auswerten() auf und schickt die Zahlen an PolyScope
(read_input_integer_register(19..22)). Aktuell feste Testwerte – hier kommt später die Teile-Erkennung
aus vision/erkennen.py (Vision.finde_teile) hin.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
from ur import PolyScopeBridge  # noqa: E402


def vision_auswerten():
    return {"ints": [1, 2, 0, 1]}   # Testwerte


def main():

    with PolyScopeBridge() as b:
        b.serve(vision_auswerten)


if __name__ == "__main__":
    main()
