"""Verbindungstest für UR-Roboter / URSim. Mit ▶ in VS Code starten.

Sim: liest und fährt 5 cm hoch/zurück.
Echt (config.TARGET = "real"): nur lesen – zum Bewegen MOVE_ON_REAL = True setzen.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
from ur import Robot  # noqa: E402

MOVE_ON_REAL = False

with Robot() as r:
    print("PolyScope-Version:", r.dash.polyscopeVersion())
    print("Robotermodus:     ", r.dash.robotmode())
    print("Safety:           ", r.dash.safetystatus())
    r.show()

    if r.is_sim or MOVE_ON_REAL or "--move" in sys.argv:
        start = r.pose()
        r.up(50)
        r.move_l(start)
        print("Test erfolgreich ✔")
    else:
        print("Nur Lesetest (zum Bewegen MOVE_ON_REAL = True setzen).")
