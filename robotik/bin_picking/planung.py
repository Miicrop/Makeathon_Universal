"""Bewegungsplan: Griff (aus greifen.py) -> Gelenkwinkel für Greifen und Ablage auf dem Warenträger.

Der Träger wird eingelernt, indem der Roboter ein von Hand aufgesteckten Teil greift (Pose traeger_griff).
Daraus folgt die Lage "Teil sitzt auf dem Träger" (traeger_teil). Für jeden Griff ist bekannt, wie das Teil
im Greifer liegt (T_tcp_teil) -> Ablagepose = T_traeger_teil @ inv(T_tcp_teil).

Alle Fernfahrten gehen als movej auf vorab geprüfte Gelenkwinkel, kurze Wege (runter/hoch) als movel.
"""
from dataclasses import dataclass, field

import numpy as np

import config
from ur.kinematik import ik_naechste

from .geometrie import einheit, rahmen, verschoben

ACHSEN = {"+x": (0, 1), "-x": (0, -1), "+y": (1, 1), "-y": (1, -1), "+z": (2, 1), "-z": (2, -1)}


def traeger_teil(T_base_tcp_griff: np.ndarray, nase_im_werkzeug: str = None) -> np.ndarray:
    """Lage des Teils auf dem Träger (Base). Fuß zeigt nach unten (x = Base -z), Nase in die angegebene
    Werkzeugrichtung (beim Einlernen), Ursprung im TCP (Backenmitte auf der Teilachse)."""
    nase_im_werkzeug = nase_im_werkzeug or config.TRAEGER_NASE_IM_WERKZEUG
    i, vorzeichen = ACHSEN[nase_im_werkzeug]
    x_p = np.array([0.0, 0.0, -1.0])
    nase = vorzeichen * T_base_tcp_griff[:3, i]
    rest = nase - (nase @ x_p) * x_p
    if np.linalg.norm(rest) < 0.5:
        raise ValueError(f"TRAEGER_NASE_IM_WERKZEUG = {nase_im_werkzeug!r} zeigt fast senkrecht – die Nase muss "
                         "beim Einlernen waagerecht zeigen.")
    y_p = einheit(rest)
    return rahmen(x_p, y_p, np.cross(x_p, y_p), T_base_tcp_griff[:3, 3])


@dataclass
class Plan:
    griff: object
    q_ueber_griff: np.ndarray | None = None
    q_griff: np.ndarray | None = None
    q_vor: np.ndarray | None = None
    q_ablage: np.ndarray | None = None
    T_ueber_griff: np.ndarray | None = None
    T_griff: np.ndarray | None = None
    T_vor: np.ndarray | None = None
    T_ablage: np.ndarray | None = None
    anfahrt_grad: float = 0.0
    kosten: float = np.inf
    gruende: list = field(default_factory=list)

    @property
    def ok(self):
        return not self.gruende


def _im_sektor(winkel, sektor):
    a, b = sektor
    breite = (b - a) % 360
    if b - a >= 360 or (breite == 0 and b != a):
        return True
    return (winkel - a) % 360 <= breite


def _ik(T, q_nah, tcp, name, gruende):
    q = ik_naechste(T, q_nah, tcp)
    if q is None:
        gruende.append(f"keine IK: {name}")
    return q


def plan_erstellen(griff, T_traeger_teil, q_ueber_kiste, q_ueber_traeger, tcp) -> Plan:
    p = Plan(griff)
    g = p.gruende
    p.T_griff = griff.T_base_tcp
    p.T_ueber_griff = verschoben(p.T_griff, dz=config.ANFAHRT_MM)
    p.T_ablage = T_traeger_teil @ np.linalg.inv(griff.T_tcp_teil)
    p.T_vor = verschoben(p.T_ablage, dz=config.DORN_HUB_MM)
    z = p.T_ablage[:3, 2]
    p.anfahrt_grad = float(np.degrees(np.arctan2(z[1], z[0])))

    p.q_ueber_griff = _ik(p.T_ueber_griff, q_ueber_kiste, tcp, "über dem Griff", g)
    if p.q_ueber_griff is not None:
        p.q_griff = _ik(p.T_griff, p.q_ueber_griff, tcp, "Griff", g)
    p.q_vor = _ik(p.T_vor, q_ueber_traeger, tcp, "über dem Träger (Teil gekippt)", g)
    if p.q_vor is not None:
        p.q_ablage = _ik(p.T_ablage, p.q_vor, tcp, "Ablage", g)
    if g:
        return p

    for q, q_ref, name in ((p.q_griff, q_ueber_kiste, "Griff"), (p.q_ablage, q_ueber_traeger, "Ablage")):
        if abs(np.degrees(q[5] - q_ref[5])) > config.HANDGELENK_MAX_GRAD:
            g.append(f"{name}: Handgelenk 3 dreht {np.degrees(q[5] - q_ref[5]):.0f}° (max {config.HANDGELENK_MAX_GRAD}°)")
    for q, name in ((p.q_griff, "Griff"), (p.q_vor, "über Träger"), (p.q_ablage, "Ablage")):
        if abs(np.sin(q[4])) < np.sin(np.radians(10)):
            g.append(f"{name}: Handgelenk-Singularität (Gelenk 5 bei {np.degrees(q[4]):.0f}°)")
    for a, b, name in ((p.q_ueber_griff, p.q_griff, "runter zum Griff"), (p.q_vor, p.q_ablage, "Aufstecken")):
        sprung = np.degrees(np.abs(b - a)).max()
        if sprung > config.MAX_GELENKSPRUNG_LINEAR_GRAD:
            g.append(f"{name}: Gelenksprung {sprung:.0f}° bei der Linearfahrt")
    if not _im_sektor(p.anfahrt_grad, config.TRAEGER_ANFAHRT_SEKTOR):
        g.append(f"Anfahrt {p.anfahrt_grad:.0f}° außerhalb Sektor {config.TRAEGER_ANFAHRT_SEKTOR}")
    p.kosten = float(np.abs(p.q_vor - np.asarray(q_ueber_traeger)).sum()
                     + np.abs(p.q_ueber_griff - np.asarray(q_ueber_kiste)).sum())
    return p


def bester_plan(griffe, T_traeger_teil, q_ueber_kiste, q_ueber_traeger, tcp):
    """(bester gültiger Plan oder None, alle Pläne zu Griffen ohne Freiraum-Problem)."""
    alle = [plan_erstellen(gr, T_traeger_teil, q_ueber_kiste, q_ueber_traeger, tcp) for gr in griffe if gr.ok]
    gueltig = [p for p in alle if p.ok]
    return (min(gueltig, key=lambda p: p.kosten) if gueltig else None), alle
