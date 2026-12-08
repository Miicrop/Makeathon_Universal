"""Posen als 4x4-Matrizen (mm) und Umrechnung in URScript.

Pose-Liste: [x, y, z in mm, rx, ry, rz als Rotationsvektor in rad] – wie der Roboter, nur in mm.
"""
from collections.abc import Sequence

import cv2
import numpy as np


def einheit(v) -> np.ndarray:
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    if n < 1e-9:
        raise ValueError("Vektor hat Länge 0")
    return v / n


def rahmen(x, y, z, ursprung) -> np.ndarray:
    """4x4 aus drei Achsvektoren (Spalten der Drehung) und dem Ursprung."""
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, ursprung
    return T


def _rotvec_zu_matrix(rv) -> np.ndarray:
    return cv2.Rodrigues(np.asarray(rv, float).reshape(3, 1))[0]


def _matrix_zu_rotvec(R) -> np.ndarray:
    rv = cv2.Rodrigues(np.asarray(R, float))[0].ravel()
    winkel = np.linalg.norm(rv)
    if winkel > np.pi - 1e-6:   # bei 180° ist +rv = -rv: Vorzeichen eindeutig machen
        achse = rv / winkel
        i = int(np.argmax(np.abs(achse)))
        if achse[i] < 0:
            rv = -rv
    return rv


def pose_zu_matrix(pose: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = _rotvec_zu_matrix(pose[3:6])
    T[:3, 3] = pose[:3]
    return T


def matrix_zu_pose(T: np.ndarray) -> list[float]:
    return [*map(float, T[:3, 3]), *map(float, _matrix_zu_rotvec(T[:3, :3]))]


def urscript_pose(T: np.ndarray) -> str:
    p = matrix_zu_pose(T)
    werte = [v / 1000 for v in p[:3]] + p[3:]
    return "p[" + ", ".join(f"{v:.6f}" for v in werte) + "]"


def urscript_gelenke(q_rad: Sequence[float]) -> str:
    return "[" + ", ".join(f"{float(v):.6f}" for v in q_rad) + "]"


def verschoben(T: np.ndarray, dz: float = 0.0, dx: float = 0.0, dy: float = 0.0) -> np.ndarray:
    """Kopie von T, in Base-Koordinaten um dx/dy/dz (mm) verschoben."""
    T = np.array(T, float)
    T[:3, 3] += (dx, dy, dz)
    return T
