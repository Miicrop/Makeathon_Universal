"""Trainingsdaten aufnehmen – ohne Boxen zu zeichnen.

Bedienung im Fenster:
  Tasten 1..9   Belegung von Slot 1..9 umschalten (plus -> minus -> leer,
                bei 2 Enden: plus links -> plus rechts -> leer)
  Leertaste     speichern: End-Ausschnitte nach daten/klassen/{plus,minus,leer}/, Vollbild nach daten/roh/
  q / Esc       beenden

Ablauf: Teile hinlegen -> Belegung per Taste passend einstellen (steht über jedem Slot) ->
Leertaste. Dann Teile umlegen/verschieben, Licht leicht ändern, wiederholen (20–30 Mal).
"""
import time

import cv2

import ausschnitte
import vision_config as config
from kamera import Kamera

slots = ausschnitte.lade_slots()
wahl = [0] * len(slots)                  # Index in ausschnitte.belegungen(slot)
for k in config.KLASSEN:
    (config.KLASSEN_ORDNER / k).mkdir(parents=True, exist_ok=True)
config.ROH_ORDNER.mkdir(parents=True, exist_ok=True)


def anzahl():
    return {k: len(list((config.KLASSEN_ORDNER / k).glob("*.png"))) for k in config.KLASSEN}


print(__doc__)
with Kamera() as kam:
    while True:
        bild = kam.bild()
        texte = [ausschnitte.belegungen(s)[wahl[i]][0] for i, s in enumerate(slots)]
        anzeige = ausschnitte.zeichne(bild, slots, texte=texte)
        cv2.putText(anzeige, f"Gespeichert: {anzahl()}   [1-9] Belegung  [Leertaste] speichern  [q] Ende",
                    (10, anzeige.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        cv2.imshow("Aufnehmen", anzeige)
        taste = cv2.waitKey(30 if kam.dateien is None else 0) & 0xFF

        if taste in (ord("q"), 27):
            break
        if ord("1") <= taste <= ord("9") and taste - ord("1") < len(slots):
            i = taste - ord("1")
            wahl[i] = (wahl[i] + 1) % len(ausschnitte.belegungen(slots[i]))
        if taste == ord(" "):
            stempel = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}"
            cv2.imwrite(str(config.ROH_ORDNER / f"{stempel}.png"), bild)
            for i, slot in enumerate(slots):
                klassen = ausschnitte.belegungen(slot)[wahl[i]][1]
                for j, (ausschnitt, klasse) in enumerate(zip(ausschnitte.enden(bild, slot), klassen)):
                    cv2.imwrite(str(config.KLASSEN_ORDNER / klasse / f"{stempel}_s{i + 1}_e{j + 1}.png"), ausschnitt)
            print(f"gespeichert ({', '.join(texte)}) -> {anzahl()}")
cv2.destroyAllWindows()
