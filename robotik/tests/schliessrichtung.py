"""Schließrichtung des Greifers messen -> Drehung rz für config.GREIFER_TCP.

Bewegt den Roboter NICHT, liest nur (RTDE). Gejoggt wird am Pendant.

Idee: Zwei Punkte entlang der Schließrichtung anfahren, ohne die Orientierung zu ändern. Die Verschiebung
dazwischen, umgerechnet ins Flansch-Koordinatensystem, ist die Schließrichtung. Die Montage des Roboters
(schräg) spielt keine Rolle, gerechnet wird relativ zum Flansch.

Vorgehen:
  1. Lineal/gerade Kante auf den Tisch legen und von oben **parallel zur Schließrichtung** ausrichten
     (Backen auf/zu fahren lassen und das Lineal danach drehen).
  2. Greifer senkrecht nach unten, eine Fingerspitze knapp über das eine Ende des Lineals -> Enter.
  3. Am Pendant NUR VERSCHIEBEN (Base X/Y/Z, keine Drehung!), dieselbe Fingerspitze über das andere
     Ende (mind. 100 mm weiter) -> Enter.
  Alternativ ohne Lineal: Punkt 1 = linke Fingerspitze auf einer Markierung, Punkt 2 = rechte
  Fingerspitze auf derselben Markierung (ungenauer, Abstand nur Backenöffnung).

Start (im Projektordner):
    .\\.venv\\Scripts\\python robotik\\tests\\schliessrichtung.py real
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
from ur.kinematik import fk  # noqa: E402
from ur.robot import resolve_ip  # noqa: E402


def messen(rr, text):
    input(f"\n{text}  [Enter]")
    q = rr.getActualQ()
    p = np.array(rr.getActualTCPPose()[:3]) * 1000
    print(f"  Position {np.round(p, 1)} mm")
    return np.array(q), p


def main():
    from rtde_receive import RTDEReceiveInterface
    ip = resolve_ip()
    rr = RTDEReceiveInterface(ip)
    print(f"Verbunden mit {ip} (nur lesen).")
    q1, p1 = messen(rr, "Punkt 1: Fingerspitze am ersten Ende")
    q2, p2 = messen(rr, "Punkt 2: nur verschoben, dieselbe Fingerspitze am anderen Ende")
    rr.disconnect()

    R1, R2 = fk(q1)[:3, :3], fk(q2)[:3, :3]
    drehung = np.degrees(np.arccos(np.clip((np.trace(R1.T @ R2) - 1) / 2, -1, 1)))
    d_base = p2 - p1
    abstand = np.linalg.norm(d_base)
    if drehung > 5.0:
        print(f"\nFEHLER: Orientierung hat sich um {drehung:.1f}° geändert – nur verschieben, nicht drehen "
              "(am Pendant mit den Pfeilen linear joggen, nicht per Hand führen).")
        return
    if abstand < 30:
        print(f"\nFEHLER: Punkte nur {abstand:.0f} mm auseinander – weiter auseinander messen.")
        return

    # Verschiebung im Flansch-System, einmal mit Orientierung 1 und einmal mit 2 gerechnet
    winkel = []
    for R in (R1, R2):
        d = R.T @ d_base
        winkel.append(np.degrees(np.arctan2(d[1], d[0])))
    if abs(d[2]) > 0.2 * abstand:
        print(f"  Hinweis: {d[2]:.0f} mm entlang der Werkzeugachse – Punkte nicht auf gleicher Höhe? "
              "Wird ignoriert.")
    spanne = abs((winkel[1] - winkel[0] + 180) % 360 - 180)
    phi = winkel[0] + ((winkel[1] - winkel[0] + 180) % 360 - 180) / 2   # Mittelwert, Schließrichtung
    rz = (phi - 90 + 90) % 180 - 90             # TCP-Y soll entlang der Schließrichtung liegen
    print(f"\nAbstand {abstand:.0f} mm, Orientierung um {drehung:.1f}° verändert")
    print(f"Schließrichtung {phi:.1f}° zur Flansch-X-Achse (Unsicherheit ±{spanne / 2:.1f}°)")
    print(f"=> TCP-Drehung rz = {rz:.1f}°  = {np.radians(rz):.6f} rad")
    print(f"   config.py:  GREIFER_TCP = [0, 0, <z>, 0, 0, {np.radians(rz):.6f}]")
    print("   Am Pendant denselben TCP anlegen (RZ in Grad bzw. als Rotationsvektor 0, 0, rz).")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
