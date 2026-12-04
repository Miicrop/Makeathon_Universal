"""Robot – einfache Steuerung eines UR-Roboters über ur_rtde.

Alle Werte in mm und Grad. Ziele sind entweder ein Posenname aus poses.json
oder eine Liste von Zahlen:

    with Robot() as r:
        r.move_j("home")                          # Gelenkfahrt zu gespeicherter Pose
        r.move_j([0, -90, 90, -90, -90, 0])       # Gelenkwinkel in Grad
        r.move_l("above_charger", dz=-50)         # linear, 50 mm unterhalb der Pose
        r.move_l([-300, 200, 150, 180, 0, 0])     # x,y,z mm + roll,pitch,yaw Grad
        r.down(30); r.gripper.close(); r.up(30)

Sim oder echt: config.TARGET ("sim"/"real"). Überschreiben möglich mit
Robot("real"), Robot("192.168.0.5") oder Kommandozeilen-Argument "sim"/"real"/IP.
"""
import sys
import threading
import time

import config
from dashboard_client import DashboardClient
from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface

from . import poses
from .gripper import create_gripper
from .robot_io import RobotIO


class StopRequested(Exception):
    """Fahrt wurde über robot.stop() abgebrochen (z. B. Stopp-Button in der GUI)."""


def resolve_ip(target=None):
    """target: "sim" | "real" | IP | None (-> Kommandozeile, sonst config.TARGET)."""
    if target is None:
        for a in sys.argv[1:]:
            if a in ("sim", "real", "echt") or a[0].isdigit():
                target = a
                break
        else:
            target = config.TARGET
    if target == "sim":
        return config.IP_SIM
    if target in ("real", "echt"):
        return config.IP_REAL
    return target


def fmt(values):
    return "[" + ", ".join(f"{v:7.1f}" for v in values) + "]"


class Robot(RobotIO):
    """Bewegen + Greifer + I/Os (set_output, get_input, ... siehe robot_io.py)."""

    def __init__(self, target=None, gripper=None):
        self.ip = resolve_ip(target)
        self.is_sim = self.ip == config.IP_SIM
        self.speed_factor = config.SPEED_SIM if self.is_sim else config.SPEED_REAL
        self._io = None
        self._stop = threading.Event()

        print(f"Verbinde mit {self.ip} ({'Simulation' if self.is_sim else '!!! ECHTER ROBOTER !!!'}) ...")
        self.dash = DashboardClient(self.ip)
        self.dash.connect()
        self._power_on()
        self.rr = RTDEReceiveInterface(self.ip)
        self.rc = RTDEControlInterface(self.ip)
        self.gripper = create_gripper(gripper or config.GRIPPER, self.ip, self._get_io)
        print(f"Verbunden. Geschwindigkeit {self.speed_factor:.0%}, Greifer: {type(self.gripper).__name__}")

    # --- Verbindung ---------------------------------------------------------
    def _power_on(self):
        """Schaltet den Arm ein und löst die Bremsen, falls nötig."""
        if "RUNNING" in self.dash.robotmode():
            return
        print("  Power on + Bremsen lösen ...")
        self.dash.powerOn()
        self._wait_for_mode(("IDLE", "RUNNING"))
        self.dash.brakeRelease()
        self._wait_for_mode(("RUNNING",))

    def _wait_for_mode(self, modes, timeout=30):
        for _ in range(timeout):
            mode = self.dash.robotmode()
            if any(m in mode for m in modes):
                return
            time.sleep(1)
        raise RuntimeError(f"Roboter nicht bereit ({mode}, Safety: {self.dash.safetystatus()})")

    def _get_io(self):
        if self._io is None:
            from rtde_io import RTDEIOInterface
            self._io = RTDEIOInterface(self.ip)
        return self._io

    def disconnect(self):
        for step in (self.gripper.disconnect, self.rc.stopScript, self.rc.disconnect,
                     self.rr.disconnect, self.dash.disconnect):
            try:
                step()
            except Exception:
                pass
        if self._io is not None:
            self._io.disconnect()

    def __enter__(self):
        return self

    def __exit__(self, typ, value, tb):
        if typ is KeyboardInterrupt:
            print("\nAbgebrochen (Strg+C).")
        self.disconnect()
        return typ is KeyboardInterrupt  # Strg+C ohne langen Traceback beenden

    # --- Zustand ------------------------------------------------------------
    def joints(self):
        """Aktuelle Gelenkwinkel in Grad."""
        return poses.joints_to_deg(self.rr.getActualQ())

    def pose(self):
        """Aktuelle TCP-Pose [x,y,z mm, roll,pitch,yaw Grad]."""
        return poses.tcp_from_robot(self.rr.getActualTCPPose())

    def show(self):
        print("  Gelenke [°]:      ", fmt(self.joints()))
        print("  TCP [mm, °]:      ", fmt(self.pose()))

    def speed(self, factor):
        """Geschwindigkeitsfaktor 0.01 .. 1.0 für alle folgenden Fahrten."""
        self.speed_factor = max(0.01, min(1.0, factor))

    # --- Ziele auflösen -----------------------------------------------------
    def _target_joints_rad(self, target):
        if isinstance(target, str):
            entry = poses.get(target)
            if "joints" in entry:
                return poses.joints_to_rad(entry["joints"])
            return self._ik(poses.tcp_to_robot(entry["tcp"]))
        return poses.joints_to_rad(target)

    def _target_tcp_robot(self, target):
        if isinstance(target, str):
            entry = poses.get(target)
            if "tcp" in entry:
                return poses.tcp_to_robot(entry["tcp"])
            # ur_rtde getForwardKinematics(q) liefert mit PolyScope 5.25 falsche Werte -> nicht nutzen
            raise RuntimeError(f"Pose '{target}' hat nur Gelenke, move_l braucht 'tcp'. "
                               f"Einmal mit move_j anfahren und tcp aktualisieren (Teach-GUI: 'Move J').")
        return poses.tcp_to_robot(target)

    def _ik(self, tcp_robot):
        if not self.rc.getInverseKinematicsHasSolution(tcp_robot):
            raise RuntimeError("Pose nicht erreichbar (keine inverse Kinematik)")
        # Startwert "home" -> IK wählt eine ähnliche (saubere) Armstellung statt einer verdrehten
        try:
            near = poses.joints_to_rad(poses.get("home")["joints"])
        except KeyError:
            near = self.rr.getActualQ()
        return self.rc.getInverseKinematics(tcp_robot, near)

    # --- Bewegen ------------------------------------------------------------
    def move_j(self, target):
        """Gelenkfahrt. target: Posenname oder 6 Gelenkwinkel in Grad."""
        q = self._target_joints_rad(target)
        self._drive(self.rc.moveJ, q, config.JOINT_SPEED, config.JOINT_ACCEL, f"move_j {self._label(target)}")
        self._check_joints(q, target)
        if isinstance(target, str):
            entry = poses.get(target)
            if "joints" in entry and "tcp" in entry:
                dev = max(abs(a - b) for a, b in zip(self.pose()[:3], entry["tcp"][:3]))
                if dev > config.TOLERANCE_MM:
                    print(f"  WARNUNG: tcp von '{target}' in poses.json passt nicht zu den Gelenken "
                          f"({dev:.1f} mm). Mit sync_tcp('{target}') bzw. in der Teach-GUI aktualisieren.")

    def move_l(self, target, dx=0, dy=0, dz=0):
        """Linearfahrt. target: Posenname oder [x,y,z mm, roll,pitch,yaw Grad].
        dx/dy/dz verschieben das Ziel (mm, Basis-Koordinaten), z. B. dz=50 = 5 cm darüber."""
        p = list(self._target_tcp_robot(target))
        p[0] += dx / 1000
        p[1] += dy / 1000
        p[2] += dz / 1000
        offset = f" (+{dx},{dy},{dz} mm)" if (dx or dy or dz) else ""
        self._drive(self.rc.moveL, p, config.LINEAR_SPEED, config.LINEAR_ACCEL,
                    f"move_l {self._label(target)}{offset}")
        self._check_tcp(p, target)

    def move_rel(self, dx=0, dy=0, dz=0):
        """Linear um dx/dy/dz mm verschieben (Basis-Koordinaten)."""
        p = list(self.rr.getActualTCPPose())
        p[0] += dx / 1000
        p[1] += dy / 1000
        p[2] += dz / 1000
        self._drive(self.rc.moveL, p, config.LINEAR_SPEED, config.LINEAR_ACCEL, f"move_rel {dx},{dy},{dz}")
        self._check_tcp(p, "move_rel")

    def move_joint(self, index, delta_deg):
        """Ein einzelnes Gelenk (0..5) um delta_deg Grad drehen."""
        q = self.joints()
        q[index] += delta_deg
        self.move_j(q)

    def up(self, mm):
        self.move_rel(dz=mm)

    def down(self, mm):
        self.move_rel(dz=-mm)

    def wait(self, seconds):
        time.sleep(seconds)

    def freedrive(self, on=True):
        """Freedrive: Arm lässt sich von Hand führen (on=False beendet)."""
        if on:
            self.rc.teachMode()
        else:
            self.rc.endTeachMode()

    def stop(self):
        """Laufende Fahrt abbrechen (darf aus einem anderen Thread aufgerufen werden)."""
        self._stop.set()

    def sync_tcp(self, name):
        """Gespeicherte Pose: Gelenke behalten, tcp aus der aktuellen Position neu eintragen.
        Aufrufen, nachdem man mit move_j(name) dort angekommen ist."""
        entry = poses.get(name)
        return poses.put(name, entry.get("joints", self.joints()), self.pose())

    @staticmethod
    def _label(target):
        return target if isinstance(target, str) else fmt(target)

    def _drive(self, command, target, speed, accel, text):
        print(f"→ {text}")
        self._stop.clear()
        if not command(target, speed * self.speed_factor, accel * self.speed_factor, True):  # asynchron
            raise RuntimeError(f"{text}: Befehl abgelehnt. {self._diagnose()}")
        stop = self.rc.stopJ if command == self.rc.moveJ else self.rc.stopL
        try:
            time.sleep(0.05)
            while self.rc.getAsyncOperationProgressEx().isAsyncOperationRunning():
                if self._stop.is_set():
                    stop(2.0)
                    raise StopRequested("Fahrt gestoppt")
                time.sleep(0.01)
        except KeyboardInterrupt:
            stop(2.0)
            raise
        time.sleep(0.1)  # aktuellen Zustand nachladen lassen

    # --- Zielprüfung --------------------------------------------------------
    def _diagnose(self):
        return (f"Steuerskript läuft={self.rc.isProgramRunning()}, Modus={self.dash.robotmode()}, "
                f"Safety={self.dash.safetystatus()}. Wurde parallel am Pendant/in der Sim bewegt oder gestoppt?")

    def _check_joints(self, q_target, name):
        err = max(abs(a - b) for a, b in zip(poses.joints_to_deg(self.rr.getActualQ()),
                                             poses.joints_to_deg(q_target)))
        if err > config.TOLERANCE_DEG:
            raise RuntimeError(f"Ziel '{self._label(name)}' nicht erreicht ({err:.2f}°). {self._diagnose()}")

    def _check_tcp(self, p_target, name):
        err = max(abs(a - b) for a, b in zip(self.rr.getActualTCPPose()[:3], p_target[:3])) * 1000
        if err > config.TOLERANCE_MM:
            raise RuntimeError(f"Ziel '{self._label(name)}' nicht erreicht ({err:.2f} mm). {self._diagnose()}")
