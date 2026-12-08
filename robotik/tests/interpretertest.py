"""Interpreter-Test: Kann Python den Roboter über den Interpreter-Modus bewegen und greifen?

Echter Roboter (PolyScope X), Vorbereitung am Pendant – neues Programm:
  1. Knoten „Gripper Activate“ vom Robotiq-URCap (macht rq_open_and_wait/rq_close_and_wait bekannt)
  2. darunter Script-Knoten:   interpreter_mode()
  3. Programm starten. Kein Remote-Modus nötig.
Simulation: Python startet das Programm selbst (mit Greifer-Attrappen).

Start (im Projektordner):
    .\\.venv\\Scripts\\python robotik\\tests\\interpretertest.py sim
    .\\.venv\\Scripts\\python robotik\\tests\\interpretertest.py real

Ablauf: verbinden, TCP setzen, Position zeigen, 20 mm hoch und zurück, Greifer auf/zu, aufräumen.
Bewegt wird nur nach Bestätigung, langsam. Not-Aus in Reichweite, Arbeitsraum frei!
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
from ur.interpreter import InterpreterFehler, InterpreterRobot  # noqa: E402

HUB_MM = 20


def frage(text):
    return input(f"{text} [Enter = ja, n = nein] ").strip().lower() != "n"


def main():
    try:
        r = InterpreterRobot()
    except InterpreterFehler as e:
        print(f"FEHLGESCHLAGEN: {e}")
        return
    with r:
        r.speed(0.1)
        r.show()
        from ur.kinematik import fk
        abw = abs(fk(r.rr.getActualQ(), r.tcp)[:3, 3] - r.T_tcp()[:3, 3]).max()
        print(f"  Nenn-Kinematik vs. Controller: {abw:.2f} mm (mehr als ~2 mm = Roboter-Kalibrierung weicht ab; "
              "Träger dann unbedingt mit einlernen.py bei gleichem TCP einlernen)")
        if frage(f"\n{HUB_MM} mm hoch und zurück fahren?"):
            start = r.T_tcp()
            r.up(HUB_MM)
            r.down(HUB_MM)
            rest = abs(r.T_tcp()[:3, 3] - start[:3, 3]).max()
            print(f"  zurück, Abweichung {rest:.2f} mm")
        if frage("\nGreifer öffnen und schließen? (Finger weg!)"):
            r.greifer_auf()
            r.greifer_zu()
            r.greifer_auf()
        r.aufraeumen()
        print("\nTEST ERFOLGREICH: Interpreter-Steuerung funktioniert.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
