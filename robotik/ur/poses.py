"""Posen-Datei (poses.json) und Einheiten-Umrechnung.

In poses.json und im Programmcode wird in **Grad** und **mm** gearbeitet:
    "joints": [Basis, Schulter, Ellbogen, Handgelenk1, Handgelenk2, Handgelenk3]  in Grad
    "tcp":    [x, y, z, roll, pitch, yaw]  in mm bzw. Grad (RPY wie am Pendant)
Der Roboter selbst rechnet in rad, m und Rotationsvektor; die Umrechnung passiert hier.
"""
import json
import math
from pathlib import Path

POSES_FILE = Path(__file__).resolve().parents[1] / "poses.json"
DECIMALS = 1  # Nachkommastellen beim Speichern


# --- Gelenke ----------------------------------------------------------------
def joints_to_rad(deg):
    return [math.radians(g) for g in deg]


def joints_to_deg(rad):
    return [math.degrees(r) for r in rad]


# --- Rotation: RPY <-> Rotationsvektor ----------------------------------------
def _rpy_to_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # R = Rz(yaw) * Ry(pitch) * Rx(roll)  (UR-Konvention)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _matrix_to_rpy(m):
    pitch = math.atan2(-m[2][0], math.hypot(m[0][0], m[1][0]))
    if abs(math.cos(pitch)) < 1e-9:  # Gimbal-Lock
        return 0.0, pitch, math.atan2(-m[0][1], m[1][1])
    return math.atan2(m[2][1], m[2][2]), pitch, math.atan2(m[1][0], m[0][0])


def _matrix_to_rotvec(m):
    # über Quaternion (numerisch stabil, auch bei 180°)
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        w, x, y, z = (m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        w, x, y, z = (m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        w, x, y, z = (m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s
    if w < 0:
        w, x, y, z = -w, -x, -y, -z
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-12:
        return [0.0, 0.0, 0.0]
    angle = 2 * math.atan2(n, w)
    return [x / n * angle, y / n * angle, z / n * angle]


def _rotvec_to_matrix(rv):
    angle = math.sqrt(sum(v * v for v in rv))
    if angle < 1e-12:
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    x, y, z = (v / angle for v in rv)
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]


def tcp_to_robot(tcp):
    """[x,y,z mm, roll,pitch,yaw Grad] -> [x,y,z m, rx,ry,rz Rotationsvektor]"""
    x, y, z, roll, pitch, yaw = tcp
    rv = _matrix_to_rotvec(_rpy_to_matrix(*(math.radians(a) for a in (roll, pitch, yaw))))
    return [x / 1000, y / 1000, z / 1000, *rv]


def tcp_from_robot(pose):
    """[x,y,z m, rx,ry,rz] -> [x,y,z mm, roll,pitch,yaw Grad]"""
    rpy = _matrix_to_rpy(_rotvec_to_matrix(pose[3:6]))
    return [pose[0] * 1000, pose[1] * 1000, pose[2] * 1000, *(math.degrees(a) for a in rpy)]


# --- Datei ------------------------------------------------------------------
def rounded(values, decimals=DECIMALS):
    return [round(v, decimals) + 0.0 for v in values]  # +0.0 macht aus -0.0 eine 0.0


def load():
    if not POSES_FILE.exists():
        return {}
    with POSES_FILE.open(encoding="utf-8") as f:
        return json.load(f)


def save_all(poses):
    # eine Pose pro Zeile, damit die Datei gut von Hand editierbar bleibt
    lines = []
    for name, entry in poses.items():
        parts = [f'"{k}": {json.dumps(v)}' for k, v in entry.items()]
        lines.append(f'  {json.dumps(name)}: {{{", ".join(parts)}}}')
    POSES_FILE.write_text("{\n" + ",\n".join(lines) + "\n}\n", encoding="utf-8")


def get(name):
    poses = load()
    if name not in poses:
        known = ", ".join(poses) or "(keine)"
        raise KeyError(f"Pose '{name}' nicht in {POSES_FILE.name}. Bekannt: {known}")
    return poses[name]


def put(name, joints_deg=None, tcp=None, decimals=DECIMALS):
    """Pose speichern/überschreiben (Werte werden auf decimals Nachkommastellen gerundet)."""
    poses = load()
    entry = {}
    if joints_deg is not None:
        entry["joints"] = rounded(joints_deg, decimals)
    if tcp is not None:
        entry["tcp"] = rounded(tcp, decimals)
    poses[name] = entry
    save_all(poses)
    return entry


def delete(name):
    poses = load()
    poses.pop(name)
    save_all(poses)
