"""Welcher Robotiq-Befehl fährt den Hand-E über den Interpreter auf eine Zwischenstellung (z. B. 40 % zu)?

Probiert nacheinander mögliche URCap-Befehle. Vor jedem Versuch wird der Greifer geöffnet. Ihr sagt, ob er
auf ungefähr die gewünschte Stellung gefahren ist. Der passende Befehl wird als Zeile für config.py ausgegeben.

Vorbereitung: Pendant-Programm mit "Gripper Activate" + interpreter_mode() läuft. Nichts zwischen den Backen!
Start (im Projektordner):
    .\\.venv\\Scripts\\python robotik\\tests\\greifer_position_test.py real [prozent]
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # robotik/
import config  # noqa: E402
from ur.gripper import InterpreterGripper  # noqa: E402
from ur.interpreter import Interpreter, InterpreterFehler  # noqa: E402
from ur.robot import resolve_ip  # noqa: E402

# Vorlagen: p = Prozent geschlossen (0 = offen, 100 = zu), pos = 0..255, mm = Öffnung in mm
KANDIDATEN = [
    "rq_move_and_wait({pos})",
    "rq_move_and_wait_mm({mm})",
    "rq_move_and_wait_norm({p})",
    "rq_move_and_wait({pos}, \"1\")",
    "rq_move_and_wait_mm({mm}, \"1\")",
]


def main():
    prozent = next((float(a) for a in sys.argv[1:] if a.replace(".", "").isdigit()),
                   100.0 * (1 - config.NACHGRIFF_OEFFNUNG_MM / config.GREIFER_HUB_MM))
    ip = resolve_ip()
    print(f"Interpreter {ip}: Zwischenstellung {prozent:.0f} % zu "
          f"(≈ {config.GREIFER_HUB_MM * (1 - prozent / 100):.0f} mm Öffnung). NICHTS zwischen die Backen!")
    it = Interpreter(ip)
    gefunden = None
    try:
        for vorlage in KANDIDATEN:
            zeile = InterpreterGripper.positions_befehl(prozent, vorlage)
            if input(f"\nNächster Versuch: {zeile}   (Enter = probieren, s = überspringen, q = Ende) > "
                     ).strip().lower() == "q":
                break
            try:
                it.senden("rq_open_and_wait()")
            except InterpreterFehler as e:
                print(f"  Öffnen fehlgeschlagen: {e}")
                break
            try:
                antwort = it.senden(zeile)
                print(f"  -> {antwort}")
            except InterpreterFehler as e:
                print(f"  -> abgelehnt: {e}")
                continue
            a = input(f"  Ist der Greifer auf ca. {prozent:.0f} % zugefahren?  (j = ja, n = nein, "
                      "g = ganz zu, o = gar nicht bewegt) > ").strip().lower()
            if a == "j":
                gefunden = vorlage
                break
        try:
            it.senden("rq_open_and_wait()")
        except InterpreterFehler:
            pass
    finally:
        it.schliessen()
    if gefunden:
        print(f"\nGEFUNDEN. In robotik/config.py eintragen:\n    GREIFER_POSITION_BEFEHL = {gefunden!r}")
    else:
        print("\nKein Befehl hat funktioniert. Ausgabe bitte an Claude schicken.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
