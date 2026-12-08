"""Posen einlernen OHNE Remote-Modus: Roboter am Pendant joggen, hier nur auslesen und speichern.

Die Teach-GUI steuert über ur_rtde und würde das Interpreter-Programm beenden. Dieses Werkzeug liest nur
(RTDE), deshalb darf das Interpreter-Programm dabei laufen.

Gespeichert werden die Gelenke (genau) und der TCP, gerechnet aus den Gelenken mit config.GREIFER_TCP –
egal, welcher TCP am Pendant gerade aktiv ist.

Für das Bin-Picking nötig:
  ueber_kiste    sichere Pose über der Kiste, Werkzeug senkrecht nach unten
  ueber_traeger  sichere Pose über dem Warenträger
  traeger_griff  Ein Teil von Hand ganz auf den Träger stecken. Roboter so hinjoggen, dass die Backen den Balg
                 an der Griffstelle (config.GRIFF_ABSTAND_FUSS_MM über dem Fuß) mittig umfassen, Werkzeug
                 waagerecht. Die Nase muss in die Werkzeugrichtung config.TRAEGER_NASE_IM_WERKZEUG zeigen
                 (Standard "+z" = vom Flansch weg, also auf der dem Greifer abgewandten Seite).
                 Greifer schließen, dann hier speichern.
Die Fotopose kommt aus der Kalibrierung (vision/daten/kalibrierung.json).

Start mit ▶ (Argumente wie überall: sim | real | IP).
"""
from collections.abc import Sequence

import numpy as np

import config
from bin_picking.geometrie import matrix_zu_pose
from ur import poses
from ur.kinematik import fk
from ur.robot import fmt, resolve_ip

NACHKOMMA = 4


def pose_speichern(name: str, q_rad: Sequence[float], tcp: np.ndarray) -> dict:
    """Gelenke (Grad) und daraus gerechneten TCP (mm, RPY Grad) unter name in poses.json speichern."""
    p = matrix_zu_pose(fk(q_rad, tcp))
    tcp_rpy = poses.tcp_from_robot([v / 1000 for v in p[:3]] + p[3:])
    return poses.put(name, poses.joints_to_deg(q_rad), tcp_rpy, decimals=NACHKOMMA)


def pose_matrix(name: str, tcp: np.ndarray) -> np.ndarray:
    """4x4 (mm) der gespeicherten Pose, aus ihren Gelenken gerechnet."""
    return fk(poses.joints_to_rad(poses.get(name)["joints"]), tcp)


def main():
    from bin_picking.geometrie import pose_zu_matrix
    from rtde_receive import RTDEReceiveInterface

    ip = resolve_ip()
    print(f"Verbinde (nur lesen) mit {ip} ...")
    rr = RTDEReceiveInterface(ip)
    tcp = pose_zu_matrix(config.GREIFER_TCP)
    print(__doc__.split("Für das Bin-Picking")[1].split("Start mit")[0])
    print(f"TCP für die Rechnung: {config.GREIFER_TCP} (config.GREIFER_TCP)")
    while True:
        name = input("\nRoboter am Pendant hinfahren, dann Namen eingeben (leer = Ende): ").strip()
        if not name:
            return
        q = rr.getActualQ()
        e = pose_speichern(name, q, tcp)
        print(f"  gespeichert '{name}':  Gelenke {fmt(e['joints'])}   TCP {fmt(e['tcp'])}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
