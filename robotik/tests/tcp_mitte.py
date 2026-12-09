"""TCP x/y (Backenmitte) messen: dasselbe festsitzende Teil zweimal greifen, dazwischen Greifer um 180° drehen.

Bewegt den Roboter NICHT, liest nur (RTDE). Gejoggt und gegriffen wird am Pendant.

Idee: Die Backen zentrieren den Balg in Schließrichtung. Sitzt das Teil fest (z. B. auf dem Dorn des Trägers),
liegt die echte Backenmitte bei beiden Griffen am selben Punkt. Aus den zwei Flanschposen folgt die Lage
dieses Punkts im Flansch-System: (R1 - R2) t = p2 - p1. TCP-z bleibt wie in config.GREIFER_TCP.
Quer zum Teil (Schließrichtung) ist das Ergebnis auf ~1-2 mm genau, entlang der Teilachse ungenauer
(die Backe kann dort verrutschen).

Vorgehen:
  1. Teil fest auf den Träger stecken.
  2. Greifer offen hinjoggen, Backen um den Balg, Greifer schließen -> Enter (Pose 1)
  3. Greifer öffnen, wegfahren, Handgelenk 3 um ~180° drehen, wieder hin, schließen -> Enter (Pose 2)
  Optional weitere Griffe (z. B. 90°), jeder verbessert die Rechnung.

Start (im Projektordner):
    .\\.venv\\Scripts\\python robotik\\tests\\tcp_mitte.py real
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/
import config  # noqa: E402
from ur.kinematik import fk  # noqa: E402
from ur.robot import resolve_ip  # noqa: E402


def tcp_aus_griffen(flansche, tcp_z):
    """flansche: Liste 4x4 (Flansch in Base, mm). (tx, ty) im Flansch-System, Rest-Streuung mm je Griff."""
    A, b = [], []
    for i in range(len(flansche)):
        for j in range(i + 1, len(flansche)):
            Ri, Rj = flansche[i][:3, :3], flansche[j][:3, :3]
            pi, pj = flansche[i][:3, 3], flansche[j][:3, 3]
            D = Ri - Rj
            A.append(D[:, :2])
            b.append(pj - pi - D[:, 2] * tcp_z)
    A, b = np.vstack(A), np.concatenate(b)
    txy = np.linalg.lstsq(A, b, rcond=None)[0]
    t = np.array([txy[0], txy[1], tcp_z, 1.0])
    punkte = np.array([(F @ t)[:3] for F in flansche])
    streuung = np.linalg.norm(punkte - punkte.mean(axis=0), axis=1)
    return txy, punkte, streuung


def main():
    from rtde_receive import RTDEReceiveInterface
    tcp_z = config.GREIFER_TCP[2]
    rr = RTDEReceiveInterface(resolve_ip())
    print(f"Verbunden (nur lesen). TCP-z bleibt {tcp_z} mm.")
    flansche = []
    while True:
        n = len(flansche) + 1
        hinweis = "" if n == 1 else ("Greifer um ~180° gedreht, " if n == 2 else "weiterer Griff (leer+Enter = fertig), ")
        a = input(f"\nGriff {n}: {hinweis}Backen geschlossen um den Balg -> Enter"
                  f"{'  (f = fertig)' if n > 2 else ''} > ").strip().lower()
        if a == "f" and n > 2:
            break
        q = rr.getActualQ()
        F = fk(q)
        flansche.append(F)
        print(f"  Flansch {np.round(F[:3, 3], 1)} mm, Handgelenk 3 {np.degrees(q[5]):.1f}°")
        if n >= 2:
            drehung = np.degrees(np.arccos(np.clip((np.trace(flansche[0][:3, :3].T @ F[:3, :3]) - 1) / 2, -1, 1)))
            print(f"  Drehung gegenüber Griff 1: {drehung:.0f}°")
            if n == 2 and drehung < 90:
                print("  Hinweis: weniger als 90° gedreht – Ergebnis ungenau. Besser ~180°.")
    rr.disconnect()

    txy, punkte, streuung = tcp_aus_griffen(flansche, tcp_z)
    alt = config.GREIFER_TCP
    print(f"\nBackenmitte im Flansch-System: x = {txy[0]:.1f} mm, y = {txy[1]:.1f} mm  (bisher {alt[0]}, {alt[1]})")
    print(f"Punkt in Base je Griff: {np.round(punkte, 1).tolist()}")
    print(f"Streuung je Griff: {np.round(streuung, 1).tolist()} mm (mit 2 Griffen immer gleich verteilt)")
    print(f"\n=> config.py:  GREIFER_TCP = [{txy[0]:.1f}, {txy[1]:.1f}, {alt[2]}, {alt[3]}, {alt[4]}, {alt[5]}]")
    print("   Am Pendant denselben TCP eintragen (x, y in mm).")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
