"""Kalibrierung über Handgriffe nachbessern: Teile in der Kiste von Hand richtig greifen, mit der Erkennung vergleichen.

Bewegt den Roboter NICHT, liest nur (RTDE) und nutzt die Kamera. Gefahren und gegriffen wird am Pendant.

Ablauf:
  1. Roboter am Pendant in die Fotopose (Wegpunkt mit festen Gelenkwinkeln) -> Enter: Foto, Teile nummeriert
  2. Teilnummer eingeben, am Pendant hinfahren und das Teil RICHTIG greifen:
     Backen mittig um den Balg, Backenmitte config.GRIFF_ABSTAND_FUSS_MM vom Fuß, Greifer zu -> Enter
  3. Greifer öffnen, hochfahren. Weitere Teile aus DEMSELBEN Foto (die nicht bewegt wurden) oder neues Foto.
  4. f = auswerten: Versatz Erkennung -> Handgriff, als Verschiebung + Drehung um z in Base gerechnet.
     Auf Wunsch wird die Kalibrierung damit korrigiert (alte Datei wird gesichert).
Mindestens 3 Griffe an verschiedenen Stellen der Kiste, besser 5-6.

Start (im Projektordner):
    .\\.venv\\Scripts\\python robotik\\tests\\griffe_lernen.py real
"""
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # robotik/
import config  # noqa: E402
from bin_picking import vorschau, zeigefoto  # noqa: E402
from bin_picking.geometrie import pose_zu_matrix  # noqa: E402
from bin_picking.greifen import griffe_berechnen  # noqa: E402
from ur.kinematik import fk  # noqa: E402
from ur.robot import resolve_ip  # noqa: E402

DATEI = Path(__file__).resolve().parents[2] / "vision" / "daten" / "griffe_lernen.json"
FENSTER = "Griffe lernen"


def korrektur_rechnen(soll, ist):
    """soll: Griffpunkte laut Erkennung, ist: von Hand gegriffen (je Nx3, Base mm).
    Starre Korrektur in Base: Drehung um z (um den Schwerpunkt) + Verschiebung x, y, z.
    Rückgabe: (4x4 C mit ist ≈ C @ soll, Winkel Grad, Restfehler je Griff mm)."""
    soll, ist = np.asarray(soll, float), np.asarray(ist, float)
    ms, mi = soll.mean(axis=0), ist.mean(axis=0)
    a, b = soll[:, :2] - ms[:2], ist[:, :2] - mi[:2]
    winkel = np.arctan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum()) if len(soll) >= 2 else 0.0
    c, s = np.cos(winkel), np.sin(winkel)
    C = np.eye(4)
    C[:2, :2] = [[c, -s], [s, c]]
    C[:3, 3] = mi - C[:3, :3] @ ms
    rest = np.linalg.norm((C[:3, :3] @ soll.T).T + C[:3, 3] - ist, axis=1)
    return C, float(np.degrees(winkel)), rest


def nur_verschiebung(soll, ist):
    d = np.asarray(ist, float) - np.asarray(soll, float)
    v = d.mean(axis=0)
    return v, np.linalg.norm(d - v, axis=1)


def auswerten(paare):
    soll = np.array([p["soll_mm"] for p in paare])
    ist = np.array([p["ist_mm"] for p in paare])
    print(f"\n{len(paare)} Griffe. Einzelne Abweichungen Hand - Erkennung (Base, mm):")
    for p, s, i in zip(paare, soll, ist):
        print(f"  {p['zeit']} Teil {p['teil']}: {np.round(i - s, 1)}   (quer {p['quer_mm']:+.1f}, "
              f"entlang Achse {p['entlang_mm']:+.1f})")
    v, rest_v = nur_verschiebung(soll, ist)
    print(f"\nNur Verschiebung: {np.round(v, 1)} mm, Restfehler {np.round(rest_v, 1)} (max {rest_v.max():.1f})")
    if len(paare) < 3:
        print("Für Verschiebung + Drehung mindestens 3 Griffe nötig.")
        return None
    C, winkel, rest = korrektur_rechnen(soll, ist)
    print(f"Verschiebung + Drehung um z: {np.round(C[:3, 3], 1)} mm, {winkel:+.2f}°, Restfehler {np.round(rest, 1)} "
          f"(max {rest.max():.1f})")
    return C


def kalibrierung_korrigieren(C):
    pfad = Path(__file__).resolve().parents[2] / "vision" / "daten" / "kalibrierung.json"
    d = json.loads(pfad.read_text())
    sicherung = pfad.with_name(f"kalibrierung_vor_griffkorrektur_{time.strftime('%Y%m%d_%H%M%S')}.json")
    sicherung.write_text(json.dumps(d, indent=2))
    d["T_base_kamera"] = np.round(C @ np.array(d["T_base_kamera"]), 6).tolist()
    d["griffkorrektur"] = {"C": np.round(C, 6).tolist(), "datum": time.strftime("%Y-%m-%d %H:%M"),
                           "quelle": str(DATEI.name)}
    pfad.write_text(json.dumps(d, indent=2))
    print(f"Kalibrierung korrigiert. Sicherung: {sicherung.name}")


def main():
    import cv2
    from rtde_receive import RTDEReceiveInterface
    from kalibrieren import Kalibrierung
    from bin_picking.quelle import LiveQuelle
    import kamera as km

    kal = Kalibrierung.laden()
    tcp = pose_zu_matrix(config.GREIFER_TCP)
    rr = RTDEReceiveInterface(resolve_ip())
    quelle = LiveQuelle()
    paare = json.loads(DATEI.read_text()) if DATEI.exists() else []
    if paare:
        print(f"{len(paare)} Griffe aus früheren Läufen geladen ({DATEI.name}). "
              "Zum Neuanfang die Datei löschen.")
    print(f"TCP {config.GREIFER_TCP}. Am Pendant muss kein bestimmter TCP aktiv sein.")

    def zeigen(bild):
        km.anzeigen(FENSTER, bild)
        cv2.waitKey(1)

    try:
        while True:
            a = input("\nRoboter in der Fotopose? Enter = Foto, f = auswerten/Ende > ").strip().lower()
            if a == "f":
                break
            try:
                kal.pruefe_fotopose(np.degrees(rr.getActualQ()))
            except RuntimeError as e:
                print(f"  {e}")
                continue
            teile, aufnahme = quelle.finde_teile()
            nummern = []                      # (Teil, Griff variante 0)
            for t in teile:
                griffe = griffe_berechnen(t, kal, aufnahme)
                if griffe:
                    nummern.append((t, griffe))
            bild = vorschau.zeichnen(aufnahme, teile, [g for _, gs in nummern for g in gs], [], None, kal,
                                     ["Teilnummer im Terminal eingeben"])
            for i, (t, gs) in enumerate(nummern, 1):
                u, v = zeigefoto.projizieren(kal.T, aufnahme.intr, gs[0].T_base_tcp[:3, 3])
                cv2.putText(bild, str(i), (int(u) + 10, int(v) - 10), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 0), 5)
                cv2.putText(bild, str(i), (int(u) + 10, int(v) - 10), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 2)
            zeigen(bild)
            print(f"{len(nummern)} liegende Teile nummeriert.")
            while nummern:
                a = input(f"  Teilnummer greifen (Enter = 1{f' … {len(nummern)}' if len(nummern) > 1 else ''}, "
                          "n = neues Foto) > ").strip().lower()
                if a == "n":
                    break
                a = a or "1"
                if not a.isdigit() or not 1 <= int(a) <= len(nummern):
                    print(f"  Bitte 1 bis {len(nummern)}.")
                    continue
                t, gs = nummern[int(a) - 1]
                input(f"  Teil {a} am Pendant RICHTIG greifen (Backen mittig, Backenmitte "
                      f"{config.GRIFF_ABSTAND_FUSS_MM:.0f} mm vom Fuß, Greifer zu) -> Enter > ")
                T_ist = fk(rr.getActualQ(), tcp)
                g = min(gs, key=lambda gr: np.linalg.norm(gr.T_base_tcp[:3, :3] - T_ist[:3, :3]))
                soll, ist = g.T_base_tcp[:3, 3], T_ist[:3, 3]
                d = ist - soll
                achse = g.T_base_tcp[:3, 0]           # Teilachse (waagerecht)
                quer = g.T_base_tcp[:3, 1]
                neigung = np.degrees(np.arccos(min(1.0, abs(T_ist[2, 2]))))
                p = {"zeit": time.strftime("%H:%M:%S"), "teil": int(a), "soll_mm": np.round(soll, 2).tolist(),
                     "ist_mm": np.round(ist, 2).tolist(), "quer_mm": round(float(d @ quer), 2),
                     "entlang_mm": round(float(d @ achse), 2), "gelenke_grad": np.round(np.degrees(
                         rr.getActualQ()), 3).tolist(), "werkzeug_neigung_grad": round(float(neigung), 1)}
                paare.append(p)
                DATEI.write_text(json.dumps(paare, indent=1))
                print(f"  Abweichung Hand - Erkennung: {np.round(d, 1)} mm (Base), quer {p['quer_mm']:+.1f}, "
                      f"entlang {p['entlang_mm']:+.1f}, Werkzeug {neigung:.0f}° geneigt")
                if neigung > 10:
                    print("  Hinweis: Werkzeug nicht senkrecht – für die Auswertung besser senkrecht greifen.")
                print("  Greifer öffnen und hochfahren. Teil nicht verschieben, wenn ein weiteres aus diesem "
                      "Foto gegriffen werden soll.")
    finally:
        quelle.schliessen()
        rr.disconnect()
        cv2.destroyAllWindows()

    if not paare:
        return
    C = auswerten(paare)
    if C is not None and input("\nKalibrierung mit Verschiebung + Drehung korrigieren? (j = ja) > ").strip().lower() == "j":
        kalibrierung_korrigieren(C)


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "vision"))
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
