"""Erzeugt marker_a4.pdf: 6 ArUco-Marker (ID 0–5) zum Ausdrucken für kalibrieren.py.

Start: ▶ (oder: python marker_pdf.py). Drucken mit „Tatsächliche Größe“ / 100 %, NICHT „An Seite anpassen“.
Danach mit dem Lineal die 100-mm-Linie prüfen.
"""
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import vision_config as config

DPI = 300
A4_MM = (210, 297)
ZELLE_MM = (90, 80)          # Ausschneide-Rahmen pro Marker
ANZAHL = 6
DATEI = config.ORDNER / "marker_a4.pdf"


def px(mm):
    return int(round(mm * DPI / 25.4))


def schrift(groesse_mm):
    for name in ("arial.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, px(groesse_mm))
        except OSError:
            pass
    return ImageFont.load_default(size=px(groesse_mm))


def gestrichelt(d, x0, y0, x1, y1, strich=px(3), luecke=px(2)):
    for (ax, ay, bx, by) in ((x0, y0, x1, y0), (x1, y0, x1, y1), (x0, y1, x1, y1), (x0, y0, x0, y1)):
        laenge = max(abs(bx - ax), abs(by - ay))
        for s in range(0, laenge, strich + luecke):
            e = min(s + strich, laenge)
            if ax == bx:
                d.line([(ax, ay + s), (ax, ay + e)], fill=150, width=2)
            else:
                d.line([(ax + s, ay), (ax + e, ay)], fill=150, width=2)


def seite_erzeugen():
    """A4-Seite (PIL, Graustufen, 300 dpi) mit Markern."""
    woerterbuch = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, config.MARKER_DICT))
    seite = Image.new("L", (px(A4_MM[0]), px(A4_MM[1])), 255)
    d = ImageDraw.Draw(seite)
    klein, mittel = schrift(3.2), schrift(4.5)

    # Kopf mit Hinweisen + 100-mm-Prüflinie
    d.text((px(15), px(10)), f"Kalibrier-Marker  ({config.MARKER_DICT}, {config.MARKER_MM} mm)", fill=0, font=mittel)
    d.text((px(15), px(17)), "Drucken mit 100 % / Tatsächliche Größe. Linie unten muss genau 100 mm sein. "
           "Mattes Papier, auf steife Platte kleben.", fill=0, font=klein)
    d.text((px(15), px(22)), "Angetippt wird die Ecke, auf die der Pfeil zeigt – die äußere Ecke des schwarzen Quadrats.",
           fill=0, font=klein)
    y_lineal = px(30)
    d.line([(px(15), y_lineal), (px(115), y_lineal)], fill=0, width=4)
    for x in (15, 115):
        d.line([(px(x), y_lineal - px(2)), (px(x), y_lineal + px(2))], fill=0, width=4)
    d.text((px(118), y_lineal - px(2)), "100 mm", fill=0, font=klein)

    # Marker im Raster 2 x 3
    rand_x = (A4_MM[0] - 2 * ZELLE_MM[0]) / 2
    oben = 38
    m = px(config.MARKER_MM)
    for i in range(ANZAHL):
        zx, zy = rand_x + (i % 2) * ZELLE_MM[0], oben + (i // 2) * ZELLE_MM[1]
        x0, y0 = px(zx), px(zy)
        gestrichelt(d, x0, y0, px(zx + ZELLE_MM[0]), px(zy + ZELLE_MM[1]))
        bild = cv2.aruco.generateImageMarker(woerterbuch, i, m)
        mx, my = px(zx + (ZELLE_MM[0] - config.MARKER_MM) / 2), px(zy + 14)
        seite.paste(Image.fromarray(bild), (mx, my))
        # Antipp-Ecke = Ecke 0 des Markers (oben links): Pfeil, der mit Abstand auf die Ecke zeigt
        # (nichts direkt an die Ecke zeichnen, sonst leidet die Eckenerkennung)
        sx, sy, ex, ey = mx - px(9), my - px(9), mx - px(2.5), my - px(2.5)
        d.line([(sx, sy), (ex, ey)], fill=0, width=5)
        d.polygon([(ex + px(1), ey + px(1)), (ex - px(2.5), ey), (ex, ey - px(2.5))], fill=0)
        d.text((x0 + px(ZELLE_MM[0] - 20), y0 + px(4)), f"ID {i}", fill=0, font=mittel)
        d.text((sx + px(2), sy - px(4.5)), "hier antippen", fill=0, font=klein)
        d.text((x0 + px(4), y0 + px(ZELLE_MM[1] - 8)), "Ausschneiden, weißen Rand stehen lassen", fill=110,
               font=klein)

    return seite


def main():
    seite_erzeugen().save(DATEI, "PDF", resolution=DPI)
    print(f"Gespeichert: {DATEI}")


if __name__ == "__main__":
    main()
