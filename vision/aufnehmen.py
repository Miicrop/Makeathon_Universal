"""Aufnahmen für das Training machen (▶ starten). Roboter mit Kamera in die Fotoposition über der Kiste.

Tasten im Live-Bild:
    Leertaste   Aufnahme speichern (Farbe + gemittelte Tiefe) -> daten/aufnahmen/
    b           Kistenboden festlegen (Rechteck um den Boden aufziehen, Enter) – einmal pro Aufbau
    q / Esc     Ende

Zwischen den Aufnahmen: Kiste schütteln oder neu einschütten, Füllmenge ändern (2 Teile bis voll),
ab und zu Fotoposition leicht ändern (±5 cm, etwas gekippt) und Licht variieren.
"""
import cv2
import numpy as np

import kamera as km
import vision_config as config


def main():
    print(__doc__)
    config.AUFNAHMEN.mkdir(parents=True, exist_ok=True)
    with km.Kamera() as k:
        while True:
            a = k.bild()
            links = a.farbe.copy()
            x0, y0, x1, y1 = km.bereich(links.shape)
            cv2.rectangle(links, (x0, y0), (x1, y1), (0, 255, 255), 2)
            anzahl = len(list(config.AUFNAHMEN.glob("*_farbe.png")))
            cv2.putText(links, f"Aufnahmen: {anzahl}   [Leertaste b q]", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
            mitte = km.tiefe_bei(a.tiefe, a.farbe.shape[1] / 2, a.farbe.shape[0] / 2, r=10)
            text = f"Abstand Bildmitte: {mitte:.0f} mm" if mitte else "Abstand Bildmitte: keine Tiefe"
            cv2.putText(links, text, (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
            # Tiefenqualität im Kistenbereich: gesamt und auf dunklen Flächen (= schwarzes Gummi)
            if a.tiefe is not None:
                t = a.tiefe[y0:y1, x0:x1] > 0
                dunkel = cv2.cvtColor(a.farbe[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY) < 60
                gesamt = 100 * t.mean()
                gummi = 100 * t[dunkel].mean() if dunkel.sum() > 500 else float("nan")
                cv2.putText(links, f"Tiefe gueltig: {gesamt:.0f}%  auf Dunklem: {gummi:.0f}%", (20, 120),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
            f = km.anzeigen("Aufnehmen", np.hstack([links, km.tiefe_farbig(a.tiefe, a.farbe.shape)]))
            taste = cv2.waitKey(1) & 0xFF
            if taste in (ord("q"), 27):
                break
            if taste == ord(" "):
                name = km.speichern(k.aufnahme())
                print(f"gespeichert: {name}  ({anzahl + 1})")
            elif taste == ord("b"):
                klein = cv2.resize(a.farbe, None, fx=f, fy=f)
                x, y, w, h = cv2.selectROI("Kistenboden aufziehen, Enter", klein, showCrosshair=False)
                cv2.destroyWindow("Kistenboden aufziehen, Enter")
                if w > 0 and h > 0:
                    km.bereich_speichern(x / f, y / f, (x + w) / f, (y + h) / f, a.farbe.shape)
                    print(f"Kistenboden gespeichert: {config.BEREICH_DATEI}")
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
