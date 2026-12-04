"""Beispiel: 18650-Zellen aus 4 Slots aufnehmen und in die Schächte eines Ladegeräts setzen.

Benötigte Posen in poses.json (mit teach.py einlernen):
  home, above_battery (über Slot 1), above_charger (über dem ersten Schacht)
Weitere Slots/Schächte werden per Versatz im Code berechnet – kein Einlernen nötig.

Mit USE_VISION = True schaut vorher die Kamera auf alle Slots (vision/erkennen.py):
leere Slots werden übersprungen, bei "unsicher" bricht das Programm ab.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # Projektordner (für vision/)
from ur import Robot  # noqa: E402

COUNT = 4
BATTERY_PITCH_MM = 25   # Abstand der Slots in y-Richtung
CHARGER_PITCH_MM = 22   # Abstand der Ladeschächte in y-Richtung
DIP_MM = 60             # wie weit von der "above"-Pose nach unten gefahren wird

USE_VISION = False
FLIP_IF = "minus"  # bei welchem Kamera-Ergebnis die Zelle gedreht werden muss (je nach Aufbau,
                   # z. B. "minus" = Minuspol zeigt zur Kamera, oder "plus_rechts" bei Queransicht)


def read_slots():
    """-> {slot_nummer: ergebnis}, z. B. {1: "plus_links", 2: "leer", ...}"""
    if not USE_VISION:
        return {i + 1: "plus" for i in range(COUNT)}  # ohne Kamera: alle richtig herum
    from vision.erkennen import Vision
    with Vision() as v:
        result = {nr: e for nr, (e, _) in v.lese().items()}
    print("Kamera:", result)
    if "unsicher" in result.values():
        raise SystemExit("Kamera ist sich bei mindestens einem Slot unsicher – Abbruch.")
    return result


slots = read_slots()

with Robot() as r:
    r.gripper.open()
    r.move_j("home")

    for i in range(COUNT):
        state = slots[i + 1]
        print(f"--- Slot {i + 1}/{COUNT}: {state} ---")
        if state == "leer":
            continue
        # aufnehmen
        r.move_l("above_battery", dy=i * BATTERY_PITCH_MM)
        r.down(DIP_MM)
        r.gripper.close()
        r.up(DIP_MM)

        if state == FLIP_IF:
            print("  (hier später: Zelle umdrehen, z. B. r.move_joint(5, 180))")

        # ablegen
        r.move_l("above_charger", dy=i * CHARGER_PITCH_MM)
        r.down(DIP_MM)
        r.gripper.open()
        r.up(DIP_MM)

    r.move_j("home")
    print("Fertig ✔")
