"""Griff für ein liegendes Teil: von oben quer über den Balg, nahe am Fuß. Zwei Varianten (0°/180°).

Base-Koordinaten in mm. Werkzeug: z senkrecht nach unten, y = Schließrichtung der Backen (waagerecht, quer
zur Teilachse), x = entlang der Achse. Die symmetrischen Backen ziehen den Balg beim Schließen auf die
TCP-Mitte: die Teilachse läuft danach durch den TCP (waagerecht), T_tcp_teil ist eine reine Drehung.
Teil-System wie in der Vision: x = Kopf -> Fuß, y = Richtung Nase, z = x × y.
"""
import sys
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

import config
from .geometrie import einheit, rahmen

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "vision"))
import vision_config  # noqa: E402


@dataclass
class Griff:
    teil: object
    variante: int                   # 0 oder 180
    T_base_tcp: np.ndarray
    T_tcp_teil: np.ndarray
    boden_z: float
    backen_px: list = field(default_factory=list)   # 2 Polygone (Pixel) für die Vorschau
    gruende: list = field(default_factory=list)

    @property
    def ok(self):
        return not self.gruende


def teil_pruefen(teil) -> list[str]:
    """Gründe, warum das Teil für diesen Griff nicht in Frage kommt (leer = in Ordnung)."""
    gruende = []
    if teil.lage != "liegend":
        gruende.append(f"Lage {teil.lage}")
    if not teil.greifbar:
        gruende.append("nicht greifbar (" + ", ".join(teil.gruende) + ")")
    if teil.kopf_mm is None or teil.fuss_mm is None or teil.R is None:
        gruende.append("keine 3D-Lage")
    if teil.neigung is not None and teil.neigung > config.GRIFF_MAX_NEIGUNG:
        gruende.append(f"Neigung {teil.neigung:.0f}° > {config.GRIFF_MAX_NEIGUNG}°")
    if teil.kp[2, 2] < vision_config.KP_SICHTBAR:
        gruende.append("Nase nicht sichtbar (Drehung unbekannt)")
    return gruende


def kamera_punkt(kal, p_base) -> np.ndarray:
    """Base (mm) -> Kamerasystem (mm); Umkehrung von kal.punkt."""
    return np.linalg.solve(kal.T[:3, :3], np.asarray(p_base, float) - kal.T[:3, 3])


def _projizieren(kal, punkte_base, intr):
    p = np.array([kamera_punkt(kal, q) for q in punkte_base])
    return np.stack([intr["fx"] * p[:, 0] / p[:, 2] + intr["ppx"], intr["fy"] * p[:, 1] / p[:, 2] + intr["ppy"]], 1)


def _base_z_im_polygon(kal, aufnahme, polygon_px):
    """Base-z (mm) aller Tiefenpixel im Bild-Polygon."""
    maske = np.zeros(aufnahme.tiefe.shape, np.uint8)
    cv2.fillPoly(maske, [np.round(polygon_px).astype(np.int32)], 1)
    v, u = np.nonzero((maske > 0) & (aufnahme.tiefe > 0))
    z = aufnahme.tiefe[v, u].astype(float)
    intr = aufnahme.intr
    p_cam = np.stack([(u - intr["ppx"]) / intr["fx"] * z, (v - intr["ppy"]) / intr["fy"] * z, z], 1)
    return p_cam @ kal.T[2, :3] + kal.T[2, 3]


def boden_aus_tiefe(kal, aufnahme, g) -> float | None:
    """Kistenboden um den Griffpunkt: tiefster Bereich (5-%-Quantil) im Quadrat ± BODEN_SUCHRADIUS_MM."""
    r = config.BODEN_SUCHRADIUS_MM
    ecken = [np.asarray(g, float) + (dx, dy, 0) for dx, dy in ((-r, -r), (r, -r), (r, r), (-r, r))]
    z = _base_z_im_polygon(kal, aufnahme, _projizieren(kal, ecken, aufnahme.intr))
    return float(np.percentile(z, 5)) if z.size >= 50 else None


def _backe_frei(kal, aufnahme, ecken_unten, hoehe, boden_z):
    """Säule über dem Backen-Rechteck (Boden bis Höhe) im Tiefenbild prüfen. (frei?, Polygon in Pixeln)"""
    oben = [e + (0, 0, hoehe) for e in ecken_unten]
    px = _projizieren(kal, list(ecken_unten) + oben, aufnahme.intr)
    huelle = cv2.convexHull(px.astype(np.float32)).reshape(-1, 2)
    polygon = px[:4]
    z_base = _base_z_im_polygon(kal, aufnahme, huelle)
    if z_base.size == 0:
        return True, polygon
    anteil = float(np.mean(z_base > boden_z + config.FREIRAUM_TOLERANZ_MM))
    return anteil <= config.FREIRAUM_MAX_ANTEIL, polygon


def griffe_berechnen(teil, kal, aufnahme) -> list[Griff]:
    """Beide Griffvarianten in Base; [] wenn das Teil nicht passt (Gründe: teil_pruefen)."""
    if teil_pruefen(teil):
        return []
    korrektur = np.array([*config.GRIFF_KORREKTUR_MM, 0.0])     # gemessener Versatz der Erkennung (Base)
    kopf, fuss = kal.punkt(teil.kopf_mm) + korrektur, kal.punkt(teil.fuss_mm) + korrektur
    achse = einheit(fuss - kopf)
    a_h = einheit([achse[0], achse[1], 0.0])
    g = fuss - config.GRIFF_ABSTAND_FUSS_MM * achse
    nase = kal.rotation(teil.R)[:, 1]
    y_p = einheit(nase - (nase @ a_h) * a_h)
    # Boden aus dem Tiefenbild (die Achshöhe der Vision kann daneben liegen); Griff mindestens Boden + Radius,
    # sonst fahren die Backen in den Boden
    boden_z = boden_aus_tiefe(kal, aufnahme, g)
    if boden_z is None:
        boden_z = float(min(kopf[2], fuss[2]) - vision_config.BALG_RADIUS_MM)
    g = g.copy()
    g[2] = boden_z + config.BACKE_UNTERSEITE_UNTER_TCP_MM + config.GRIFF_BODENABSTAND_MM   # Höhe vom Boden aus
    T_base_teil = rahmen(a_h, y_p, np.cross(a_h, y_p), g)

    # Freiraum: für beide Varianten gleich (symmetrische Backen)
    z_t = np.array([0.0, 0.0, -1.0])
    quer = np.cross(z_t, a_h)
    innen, aussen, halb = config.OEFFNUNG_MM / 2, config.OEFFNUNG_MM / 2 + config.BACKE_DICKE_MM, \
        config.BACKE_BREITE_MM / 2
    boden = np.array([g[0], g[1], boden_z])
    gruende, polygone = [], []
    for seite, name in ((1, "rechts"), (-1, "links")):
        ecken = [boden + seite * r * quer + l * a_h for r in (innen, aussen) for l in (-halb, halb)]
        ecken = [ecken[0], ecken[1], ecken[3], ecken[2]]
        frei, poly = _backe_frei(kal, aufnahme, ecken, g[2] - boden_z + vision_config.BALG_RADIUS_MM, boden_z)
        polygone.append(poly)
        if not frei:
            gruende.append(f"Backe {name} blockiert")

    griffe = []
    for variante, x_t in ((0, a_h), (180, -a_h)):
        T_base_tcp = rahmen(x_t, np.cross(z_t, x_t), z_t, g)
        T_tcp_teil = np.linalg.inv(T_base_tcp) @ T_base_teil
        griffe.append(Griff(teil, variante, T_base_tcp, T_tcp_teil, boden_z, polygone, list(gruende)))
    return griffe
