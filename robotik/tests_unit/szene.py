"""Synthetische Szene: Kamera 500 mm über dem Boden, Blick senkrecht nach unten, ein liegendes Teil."""
import numpy as np

import erkennen
from kalibrieren import Kalibrierung
from kamera import Aufnahme

INTR = {"fx": 900.0, "fy": 900.0, "ppx": 640.0, "ppy": 360.0, "breite": 1280, "hoehe": 720}
M = np.diag([1.0, -1.0, -1.0])          # p_base = M @ p_cam + (0, 0, 500)


def kal(versatz=(0.0, 0.0, 0.0)):
    T = np.eye(4)
    T[:3, :3] = M
    T[:3, 3] = np.add((0.0, 0.0, 500.0), versatz)
    return Kalibrierung(T, None, 0.0)


def zur_kamera(k, p_base):
    return np.linalg.inv(k.T) @ np.append(p_base, 1.0)


def pixel(k, p_base):
    p = zur_kamera(k, p_base)[:3]
    return INTR["fx"] * p[0] / p[2] + INTR["ppx"], INTR["fy"] * p[1] / p[2] + INTR["ppy"]


def aufnahme(k):
    """Leerer Boden (Base z = 0) in Kameratiefe."""
    tiefe = np.full((720, 1280), int(round(k.T[2, 3])), np.uint16)
    return Aufnahme(np.zeros((720, 1280, 3), np.uint8), tiefe, dict(INTR), "synthetisch")


def klotz(k, a, x0, x1, y0, y1, hoehe):
    """Quader auf dem Boden (Base mm) ins Tiefenbild eintragen (Oberseite)."""
    us, vs = zip(*(pixel(k, (x, y, hoehe)) for x in (x0, x1) for y in (y0, y1)))
    z = int(round(zur_kamera(k, ((x0 + x1) / 2, (y0 + y1) / 2, hoehe))[2]))
    a.tiefe[int(min(vs)):int(max(vs)) + 1, int(min(us)):int(max(us)) + 1] = z


def teil(k, kopf=(-31.0, 0.0, 17.0), fuss=(32.0, 0.0, 17.0), nase=(0.0, 0.0, 1.0)):
    """Liegendes, greifbares Teil (Werte im Kamerasystem, wie die Vision sie liefert)."""
    kopf_c, fuss_c = zur_kamera(k, kopf)[:3], zur_kamera(k, fuss)[:3]
    d = (fuss_c - kopf_c) / np.linalg.norm(fuss_c - kopf_c)
    n = np.linalg.inv(M) @ np.asarray(nase, float)
    n = n - (n @ d) * d
    n /= np.linalg.norm(n)
    R = np.column_stack([d, n, np.cross(d, n)])
    u, v = pixel(k, np.add(kopf, fuss) / 2)
    t = erkennen.Teil(u, v, 0.0, "liegend", "links", 1.0, (u - 40, v - 20, u + 40, v + 20),
                      np.ones((3, 3)))
    t.pos_mm, t.R, t.kopf_mm, t.fuss_mm, t.neigung = (kopf_c + fuss_c) / 2, R, kopf_c, fuss_c, 0.0
    t.greifbar, t.score = True, 1.0
    return t
