"""Slots festlegen: Rechtecke um jeden Ablageplatz ziehen (in der Reihenfolge Slot 1, 2, 3, ...).

Bedienung im Fenster:
  Rechteck mit der Maus aufziehen -> Enter/Leertaste bestätigt -> nächstes Rechteck
  Esc beendet die Auswahl und speichert slots.json
Danach wird das Ergebnis angezeigt (mit den End-Ausschnitten). Taste beendet.
"""
import cv2

import ausschnitte
from kamera import Kamera

with Kamera() as k:
    bild = k.bild()

print(__doc__)
rois = cv2.selectROIs("Slots aufziehen (Reihenfolge = Slot-Nummer), Esc = fertig", bild, showCrosshair=False)
cv2.destroyAllWindows()
slots = [tuple(int(v) for v in r) for r in rois if r[2] > 0 and r[3] > 0]
if not slots:
    raise SystemExit("Keine Slots gewählt – nichts gespeichert.")

ausschnitte.speichere_slots(slots)
print(f"{len(slots)} Slots gespeichert: {slots}")
cv2.imshow("Slots (Taste beendet)", ausschnitte.zeichne(bild, slots))
cv2.waitKey(0)
cv2.destroyAllWindows()
