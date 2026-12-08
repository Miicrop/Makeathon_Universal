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
from bin_picking.geometrie import matrix_zu_pose, pose_zu_matrix
from ur import poses
from ur.kinematik import fk
from ur.robot import fmt, resolve_ip

NACHKOMMA = 4


def pose_speichern(name: str, q_rad: Sequence[float], tcp: np.ndarray, tcp_ist=None, sim=False) -> dict:
    """Gelenke (Grad) und daraus gerechneten TCP (mm, RPY Grad) unter name in poses.json speichern.
    tcp_ist: getActualTCPPose() des Controllers (m + Rotationsvektor) – enthält seine Kinematik-Kalibrierung
    und wird für die Lage bevorzugt. sim: Pose stammt aus der Simulation (am echten Roboter gesperrt)."""
    p = matrix_zu_pose(fk(q_rad, tcp))
    tcp_rpy = poses.tcp_from_robot([v / 1000 for v in p[:3]] + p[3:])
    poses.put(name, poses.joints_to_deg(q_rad), tcp_rpy, decimals=NACHKOMMA)
    alle = poses.load()
    if tcp_ist is not None:
        alle[name]["tcp_ist"] = [round(v * 1000, 3) for v in tcp_ist[:3]] + [round(v, 6) for v in tcp_ist[3:6]]
    if sim:
        alle[name]["sim"] = True
    poses.save_all(alle)
    return alle[name]


def pose_matrix(name: str, tcp: np.ndarray) -> np.ndarray:
    """4x4 (mm) der gespeicherten Pose: Controller-Pose (tcp_ist), sonst aus den Gelenken gerechnet."""
    eintrag = poses.get(name)
    if "tcp_ist" in eintrag:
        return pose_zu_matrix(eintrag["tcp_ist"])
    return fk(poses.joints_to_rad(eintrag["joints"]), tcp)


def main():
    from rtde_receive import RTDEReceiveInterface
    from ur.interpreter import greifer_tcp

    ip = resolve_ip()
    print(f"Verbinde (nur lesen) mit {ip} ...")
    rr = RTDEReceiveInterface(ip)
    sim = ip == config.IP_SIM
    tcp = greifer_tcp(sim)
    print(__doc__.split("Für das Bin-Picking")[1].split("Start mit")[0])
    print(f"TCP für die Rechnung: {config.GREIFER_TCP} (config.GREIFER_TCP)")
    while True:
        name = input("\nRoboter am Pendant hinfahren, dann Namen eingeben (leer = Ende): ").strip()
        if not name:
            return
        q, ist = rr.getActualQ(), rr.getActualTCPPose()
        e = pose_speichern(name, q, tcp, tcp_ist=ist, sim=sim)
        abw = np.linalg.norm(fk(q, tcp)[:3, 3] - np.array(ist[:3]) * 1000)
        print(f"  gespeichert '{name}':  Gelenke {fmt(e['joints'])}   TCP {fmt(e['tcp'])}")
        if abw > 5:
            print(f"  ACHTUNG: Controller-TCP weicht {abw:.1f} mm von der Rechnung ab. Ist am Pendant derselbe TCP "
                  "aktiv wie config.GREIFER_TCP? Sonst stimmt die Lage nicht – TCP angleichen und neu speichern.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
