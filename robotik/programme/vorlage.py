"""Vorlage: Datei kopieren, umbenennen, Schritte eintragen, mit ▶ in VS Code starten.
Sim oder echter Roboter: config.py -> TARGET.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
from ur import Robot  # noqa: E402

with Robot() as r:
    r.move_j("home")
    # --- hier die Schritte ---
    # r.move_j("above_part")
    # r.down(50)
    # r.gripper.close()
    # r.up(50)
    # r.move_l([-300, 200, 150, 180, 0, 0])
    r.move_j("home")
