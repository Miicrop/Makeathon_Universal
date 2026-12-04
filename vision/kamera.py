"""Kamera öffnen und Bilder holen. Mit config.KAMERA = Ordner werden stattdessen Bilder
aus dem Ordner im Kreis abgespielt (Test ohne Kamera).

    from kamera import Kamera
    with Kamera() as k:
        bild = k.bild()

Direkt starten (▶) zeigt das Live-Bild – zum Prüfen von Kamera-Index und Schärfe.
"""
from pathlib import Path

import cv2

import vision_config as config


class Kamera:
    def __init__(self, quelle=None):
        quelle = config.KAMERA if quelle is None else quelle
        self.dateien = None
        if isinstance(quelle, (str, Path)) and Path(quelle).is_dir():
            self.dateien = sorted(p for p in Path(quelle).iterdir() if p.suffix.lower() in (".png", ".jpg", ".jpeg"))
            if not self.dateien:
                raise RuntimeError(f"Keine Bilder in {quelle}")
            self.i = 0
            print(f"Bildquelle: Ordner {quelle} ({len(self.dateien)} Bilder)")
            return
        self.cap = cv2.VideoCapture(int(quelle), cv2.CAP_DSHOW)  # DSHOW startet unter Windows schneller
        if not self.cap.isOpened():
            raise RuntimeError(f"Kamera {quelle} lässt sich nicht öffnen (anderer Index? config.KAMERA)")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.BREITE)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.HOEHE)
        for _ in range(5):  # erste Bilder sind oft dunkel (Belichtung regelt noch)
            self.cap.read()
        print(f"Kamera {quelle}: {int(self.cap.get(3))}x{int(self.cap.get(4))}")

    def bild(self):
        if self.dateien is not None:
            pfad = self.dateien[self.i % len(self.dateien)]
            self.i += 1
            return cv2.imread(str(pfad))
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError("Kein Bild von der Kamera")
        return frame

    def schliessen(self):
        if self.dateien is None:
            self.cap.release()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.schliessen()


if __name__ == "__main__":
    with Kamera() as k:
        print("Live-Bild – Taste q oder Esc beendet.")
        while True:
            cv2.imshow("Kamera", k.bild())
            if cv2.waitKey(30 if k.dateien is None else 500) in (ord("q"), 27):
                break
    cv2.destroyAllWindows()
