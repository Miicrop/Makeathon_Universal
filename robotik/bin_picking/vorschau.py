"""Vorschau im Kamerabild: erkannte Teile, Griffpunkte, Backen (grün frei / rot blockiert), gewählter Plan."""
import sys
from pathlib import Path

import cv2
import numpy as np

from .greifen import _projizieren

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "vision"))
import erkennen  # noqa: E402

GRUEN, ROT, GELB, CYAN = (0, 200, 0), (0, 0, 255), (0, 220, 255), (255, 255, 0)


def _text(bild, text, xy, farbe, groesse=0.55):
    xy = (int(xy[0]), int(xy[1]))
    cv2.putText(bild, text, xy, cv2.FONT_HERSHEY_SIMPLEX, groesse, (0, 0, 0), 4)
    cv2.putText(bild, text, xy, cv2.FONT_HERSHEY_SIMPLEX, groesse, farbe, 1)


def zeichnen(aufnahme, teile, griffe, plaene, gewaehlt, kal, zeilen=()) -> np.ndarray:
    """griffe: alle berechneten Griffe, plaene: alle Pläne, gewaehlt: Plan, der gefahren würde (oder None)."""
    bild = erkennen.zeichnen(aufnahme.farbe, teile, n_beste=0)
    for gr in griffe:
        farbe = GRUEN if gr.ok else ROT
        for poly in gr.backen_px:
            cv2.polylines(bild, [np.round(poly).astype(np.int32)], True, farbe, 1)
    for p in plaene:
        if p is gewaehlt or aufnahme.intr is None:
            continue
        u, v = _projizieren(kal, [p.T_griff[:3, 3]], aufnahme.intr)[0]
        _text(bild, p.gruende[0][:40] if p.gruende else "ok", (u + 8, v + 16), ROT if p.gruende else GRUEN, 0.45)
    if gewaehlt is not None and aufnahme.intr is not None:
        u, v = _projizieren(kal, [gewaehlt.T_griff[:3, 3]], aufnahme.intr)[0]
        x = gewaehlt.T_griff[:3, 0] * 30
        u2, v2 = _projizieren(kal, [gewaehlt.T_griff[:3, 3] + x], aufnahme.intr)[0]
        cv2.drawMarker(bild, (int(u), int(v)), GELB, cv2.MARKER_CROSS, 34, 3)
        cv2.arrowedLine(bild, (int(u), int(v)), (int(u2), int(v2)), CYAN, 2)
        _text(bild, f"Griff {gewaehlt.griff.variante} Grad, Anfahrt Traeger {gewaehlt.anfahrt_grad:.0f} Grad",
              (u + 12, v - 12), GELB)
    for i, z in enumerate(zeilen):
        _text(bild, z, (10, 28 + 26 * i), GELB, 0.7)
    return bild
