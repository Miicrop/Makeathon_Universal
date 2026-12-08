"""Beispiel: 18650-Zellen aus 4 Slots aufnehmen und in die Schächte eines Ladegeräts setzen.

Benötigte Posen in poses.json (mit teach.py einlernen):
  home, above_battery (über Slot 1), above_charger (über dem ersten Schacht)
Weitere Slots/Schächte werden per Versatz im Code berechnet – kein Einlernen nötig.

Ohne Kamera: alle Slots gelten als belegt und richtig herum (read_slots unten).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
from ur import Robot  # noqa: E402

COUNT = 4
BATTERY_PITCH_MM = 25   # Abstand der Slots in y-Richtung
CHARGER_PITCH_MM = 22   # Abstand der Ladeschächte in y-Richtung
DIP_MM = 60             # wie weit von der "above"-Pose nach unten gefahren wird

FLIP_IF = "minus"  # bei welchem Ergebnis die Zelle gedreht werden muss


def read_slots():
    """-> {slot_nummer: ergebnis}, z. B. {1: "plus", 2: "leer", ...} (feste Testwerte)"""
    return {i + 1: "plus" for i in range(COUNT)}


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
