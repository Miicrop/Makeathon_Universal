"""UR-Kinematik (Standard-DH) in Python: Vorwärts (fk) und analytisch rückwärts (ik). mm und rad.

Eigene Rechnung, weil ur_rtde getForwardKinematics(q) mit PolyScope 5.25 falsche Werte liefert und im
Interpreter-Modus keine IK über ur_rtde zur Verfügung steht. DH-Parameter: config.ROBOTER_DH.
"""
from collections.abc import Sequence

import numpy as np

import config

ALPHA = (np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0)
PRUEF_MM = 1e-4     # Lösungen werden per FK nachgeprüft


def _dh(dh):
    dh = dh or config.ROBOTER_DH
    return (0.0, dh["a2"], dh["a3"], 0.0, 0.0, 0.0), (dh["d1"], 0.0, 0.0, dh["d4"], dh["d5"], dh["d6"])


def _a(theta, d, a, alpha):
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1.0]])


def fk(q_rad: Sequence[float], tcp: np.ndarray | None = None, dh: dict | None = None) -> np.ndarray:
    """4x4 Base -> TCP (mm). tcp = 4x4 Flansch -> TCP (Standard: Flansch)."""
    a, d = _dh(dh)
    T = np.eye(4)
    for i in range(6):
        T = T @ _a(q_rad[i], d[i], a[i], ALPHA[i])
    return T if tcp is None else T @ tcp


def _wrap(w):
    return (w + np.pi) % (2 * np.pi) - np.pi


def ik(T_base_tcp: np.ndarray, tcp: np.ndarray | None = None, dh: dict | None = None,
       q6_singulaer: float = 0.0) -> list[np.ndarray]:
    """Alle Lösungen (bis 8) in rad, in [-pi, pi]. Jede ist per FK geprüft."""
    a, d = _dh(dh)
    T = T_base_tcp if tcp is None else T_base_tcp @ np.linalg.inv(tcp)    # Flansch-Pose
    p05 = T @ np.array([0, 0, -d[5], 1.0])
    r = np.hypot(p05[0], p05[1])
    if r < abs(d[3]):
        return []
    phi = np.arctan2(p05[1], p05[0])
    psi = np.arccos(np.clip(d[3] / r, -1, 1))
    loesungen = []
    for q1 in (phi + psi + np.pi / 2, phi - psi + np.pi / 2):
        s1, c1 = np.sin(q1), np.cos(q1)
        c5 = (T[0, 3] * s1 - T[1, 3] * c1 - d[3]) / d[5]
        if abs(c5) > 1 + 1e-9:
            continue
        for q5 in (np.arccos(np.clip(c5, -1, 1)), -np.arccos(np.clip(c5, -1, 1))):
            s5 = np.sin(q5)
            if abs(s5) < 1e-9:
                q6 = q6_singulaer
            else:
                q6 = np.arctan2(-(T[0, 1] * s1 - T[1, 1] * c1) / s5, (T[0, 0] * s1 - T[1, 0] * c1) / s5)
            T14 = (np.linalg.inv(_a(q1, d[0], a[0], ALPHA[0])) @ T
                   @ np.linalg.inv(_a(q6, d[5], a[5], ALPHA[5])) @ np.linalg.inv(_a(q5, d[4], a[4], ALPHA[4])))
            x, y = T14[0, 3], T14[1, 3]
            c3 = (x * x + y * y - a[1] ** 2 - a[2] ** 2) / (2 * a[1] * a[2])
            if abs(c3) > 1 + 1e-9:
                continue
            for q3 in (np.arccos(np.clip(c3, -1, 1)), -np.arccos(np.clip(c3, -1, 1))):
                q2 = np.arctan2(y, x) - np.arctan2(a[2] * np.sin(q3), a[1] + a[2] * np.cos(q3))
                q4 = np.arctan2(T14[1, 0], T14[0, 0]) - q2 - q3
                q = _wrap(np.array([q1, q2, q3, q4, q5, q6]))
                if np.abs(fk(q, dh=dh)[:3, :] - T[:3, :]).max() < PRUEF_MM * 1e3:
                    loesungen.append(q)
    return loesungen


def _gleiche_armstellung(q, q_nah):
    """Ellbogen (Gelenk 3) und Handgelenk (Gelenk 5) klappen nicht auf die andere Seite."""
    for i in (2, 4):
        s_ref = np.sin(q_nah[i])
        if abs(s_ref) > 1e-3 and np.sign(np.sin(q[i])) != np.sign(s_ref):
            return False
    return True


def ik_naechste(T_base_tcp: np.ndarray, q_nah: Sequence[float], tcp: np.ndarray | None = None,
                dh: dict | None = None, grenze_rad: float = 2 * np.pi,
                gleiche_armstellung: bool = True) -> np.ndarray | None:
    """Die Lösung mit der kleinsten größten Gelenkabweichung zu q_nah. Jedes Gelenk wird um Vielfache von
    2*pi verschoben, so nah wie möglich an q_nah, ohne +-grenze_rad zu verlassen. Mit gleiche_armstellung
    nur Lösungen, bei denen Ellbogen und Handgelenk nicht umklappen. None = so nicht erreichbar."""
    q_nah = np.asarray(q_nah, float)
    beste, beste_abw = None, np.inf
    for q in ik(T_base_tcp, tcp, dh, q6_singulaer=float(_wrap(q_nah[5]))):
        if gleiche_armstellung and not _gleiche_armstellung(q, q_nah):
            continue
        q = q + 2 * np.pi * np.round((q_nah - q) / (2 * np.pi))
        for i in range(6):                      # in die Gelenkgrenzen zurückholen
            while q[i] > grenze_rad:
                q[i] -= 2 * np.pi
            while q[i] < -grenze_rad:
                q[i] += 2 * np.pi
        abw = np.abs(q - q_nah).max()
        if abw < beste_abw:
            beste, beste_abw = q, abw
    return beste
