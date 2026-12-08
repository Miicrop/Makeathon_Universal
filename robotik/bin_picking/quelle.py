"""Woher die Teile kommen: live von der Kamera (Modell) oder aus gelabelten Aufnahmen (Test ohne Modell).

Beide liefern finde_teile() -> (teile, aufnahme), Teile sortiert wie Vision.finde_teile (greifbare zuerst).
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "vision"))
import erkennen  # noqa: E402
import kamera as km  # noqa: E402
import vision_config  # noqa: E402


def _sortieren(teile):
    teile.sort(key=lambda t: (not t.greifbar, -t.score))
    return teile


class LabelQuelle:
    """Aufnahmen mit Label-Datei der Reihe nach; Keypoints aus den Labels statt vom Modell (Konfidenz 1/0)."""

    def __init__(self, aufnahmen=vision_config.AUFNAHMEN, labels=vision_config.LABELS, muster="*"):
        self.labels = Path(labels)
        self.dateien = [p for p in km.aufnahmen_im_ordner(aufnahmen)
                        if p.match(f"{muster}_farbe.png") and (self.labels / f"{km.name_von(p)}.txt").exists()]
        self.vision = erkennen.Vision.__new__(erkennen.Vision)     # ohne Modell, nur die Auswertung
        self.vision.kamera = None
        self.index = 0
        print(f"LabelQuelle: {len(self.dateien)} gelabelte Aufnahmen")

    def finde_teile(self):
        if self.index >= len(self.dateien):
            return None, None
        a = km.laden(self.dateien[self.index])
        self.index += 1
        h, w = a.farbe.shape[:2]
        teile = []
        for zeile in (self.labels / f"{a.name}.txt").read_text().split("\n"):
            werte = [float(v) for v in zeile.split()]
            if len(werte) < 14:
                continue
            cx, cy, bw, bh = werte[1:5]
            box = np.array([(cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h])
            kp = np.array([[werte[5 + 3 * i] * w, werte[6 + 3 * i] * h, 1.0 if werte[7 + 3 * i] == 2 else 0.0]
                           for i in range(3)])
            teile.append(self.vision._auswerten(box, 1.0, kp, a))
        self.vision.letzte = a
        self.vision._bewerten(teile, a)
        return _sortieren(teile), a

    def schliessen(self):
        pass


class LiveQuelle:
    """Kamera + trainiertes Modell."""

    def __init__(self):
        self.vision = erkennen.Vision(kamera=km.Kamera())

    def finde_teile(self):
        teile = self.vision.finde_teile()
        return teile, self.vision.letzte

    def schliessen(self):
        self.vision.schliessen()
