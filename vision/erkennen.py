"""Erkennung je Slot – live ansehen (▶) oder aus anderen Programmen nutzen:

    from vision.erkennen import Vision          # aus robotik/ heraus (Projektordner im sys.path)
    with Vision() as v:
        ergebnis = v.lese()     # {1: ("plus_links", 0.97), 2: ("leer", 0.99), 3: ..., 4: ...}

Methode: config.METHODE ("ki" oder "klassisch"), oder Vision(methode="klassisch").
Live-Fenster: m wechselt die Methode, q beendet.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))  # vision/ finden, auch beim Import von außen

import cv2  # noqa: E402

import ausschnitte  # noqa: E402
import vision_config as config  # noqa: E402
import klassisch  # noqa: E402
from kamera import Kamera  # noqa: E402


class Vision:
    def __init__(self, methode=None, kamera=True):
        self.slots = ausschnitte.lade_slots()
        self.kamera = Kamera() if kamera else None
        self.modell = None
        self.setze_methode(methode or config.METHODE)

    def setze_methode(self, methode):
        if methode == "ki" and self.modell is None:
            if not config.MODELL.exists():
                raise RuntimeError(f"Kein Modell {config.MODELL} – erst trainieren.py ausführen "
                                   "oder METHODE = 'klassisch' nehmen.")
            from ultralytics import YOLO
            self.modell = YOLO(str(config.MODELL))
        if methode == "klassisch":
            self.refs = klassisch.lade_referenzen(self.slots)
            if not any(any(r.values()) for r in self.refs):
                raise RuntimeError("Keine Referenzen – erst klassisch.py ausführen und 'p' drücken.")
        self.methode = methode
        print(f"Vision: Methode '{methode}', {len(self.slots)} Slots")

    def end_klassen(self, bild):
        """-> je Slot [(klasse, sicherheit), ...] je Ende"""
        if self.methode == "klassisch":
            return klassisch.klassifiziere(bild, self.slots, self.refs)
        ausschnitte_alle = [ausschnitte.enden(bild, s) for s in self.slots]
        flach = [a for liste in ausschnitte_alle for a in liste]
        ergebnisse = self.modell.predict(flach, imgsz=self.modell.overrides.get("imgsz", 128), verbose=False)
        flach_k = [(r.names[r.probs.top1], float(r.probs.top1conf)) for r in ergebnisse]
        out, i = [], 0
        for liste in ausschnitte_alle:
            out.append(flach_k[i:i + len(liste)])
            i += len(liste)
        return out

    def lese(self, bild=None):
        """Neues Bild holen (oder übergebenes nutzen) -> {slot_nummer: (ergebnis, sicherheit)}"""
        bild = self.kamera.bild() if bild is None else bild
        ende = self.end_klassen(bild)
        return {i + 1: ausschnitte.slot_ergebnis(s, e) for i, (s, e) in enumerate(zip(self.slots, ende))}

    def schliessen(self):
        if self.kamera:
            self.kamera.schliessen()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.schliessen()


def main():
    with Vision() as v:
        print(__doc__)
        while True:
            bild = v.kamera.bild()
            ende = v.end_klassen(bild)
            erg = [ausschnitte.slot_ergebnis(s, e) for s, e in zip(v.slots, ende)]
            anzeige = ausschnitte.zeichne(bild, v.slots, ende, erg)
            cv2.putText(anzeige, f"Methode: {v.methode}  [m] wechseln  [q] Ende", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow("Erkennung", anzeige)
            taste = cv2.waitKey(30 if v.kamera.dateien is None else 0) & 0xFF
            if taste in (ord("q"), 27):
                break
            if taste == ord("m"):
                try:
                    v.setze_methode("klassisch" if v.methode == "ki" else "ki")
                except RuntimeError as e:
                    print(e)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
