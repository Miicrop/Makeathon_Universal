"""Steuerung über den Interpreter-Modus (Port 30020) – ohne Remote-Modus.

Am Pendant läuft ein Programm mit Greifer-Aktivierung und darunter dem Script-Befehl interpreter_mode().
Python schickt URScript-Zeilen (movej, movel, rq_close_and_wait(), ...) und liest den Zustand über RTDE.
In der Simulation startet Python dieses Programm selbst (sim_interpreter_starten, mit Greifer-Attrappen).

    from ur import verbinden
    with verbinden() as r:              # InterpreterRobot bei config.STEUERUNG = "interpreter"
        r.move_j("home"); r.up(20); r.greifer_zu()

Fertig ist ein Befehl, wenn das Quittungsregister (write_output_integer_register) den Zählerwert zeigt,
der direkt danach gesendet wurde – der Interpreter arbeitet die Zeilen der Reihe nach ab.
"""
import socket
import threading
import time
from collections.abc import Sequence

import numpy as np

import config
from bin_picking.geometrie import matrix_zu_pose, pose_zu_matrix, urscript_gelenke, urscript_pose, verschoben

from . import poses
from .gripper import InterpreterGripper
from .kinematik import fk, ik_naechste
from .robot import StopRequested, fmt, resolve_ip

PORT = 30020
PORT_SKRIPT = 30002


class InterpreterFehler(RuntimeError):
    """Interpreter hat abgelehnt (discard), Verbindung weg oder Befehl nicht rechtzeitig fertig."""


class Interpreter:
    """Zeilenweise URScript an den Interpreter senden. Antwort 'ack: ...' oder 'discard: ...'."""

    def __init__(self, ip: str, port: int = PORT, timeout: float = 10):
        try:
            self.sock = socket.create_connection((ip, port), timeout=timeout)
        except OSError as e:
            raise InterpreterFehler(f"Keine Verbindung zum Interpreter {ip}:{port} ({e}). Läuft am Pendant das "
                                    "Programm mit interpreter_mode()?") from e
        self.puffer = b""

    def senden(self, zeile: str, timeout: float = 30) -> str:
        try:
            self.sock.settimeout(timeout)
            self.sock.sendall((zeile.strip() + "\n").encode())
            while b"\n" not in self.puffer:
                daten = self.sock.recv(4096)
                if not daten:
                    raise InterpreterFehler("Verbindung vom Roboter geschlossen (Programm am Pendant gestoppt?)")
                self.puffer += daten
        except OSError as e:
            raise InterpreterFehler(f"Interpreter-Verbindung gestört ({e})") from e
        antwort, self.puffer = self.puffer.split(b"\n", 1)
        antwort = antwort.decode(errors="replace").strip()
        if antwort.startswith("discard"):
            raise InterpreterFehler(f"Interpreter lehnt ab: {antwort}  (Zeile: {zeile.strip()})")
        return antwort

    def schliessen(self):
        try:
            self.sock.close()
        except OSError:
            pass


def _port_offen(ip, port, timeout=1.0):
    try:
        socket.create_connection((ip, port), timeout=timeout).close()
        return True
    except OSError:
        return False


SIM_PROGRAMM = """def bin_picking_interpreter():
  def rq_open_and_wait():
    textmsg("Greifer auf (Sim)")
  end
  def rq_close_and_wait():
    textmsg("Greifer zu (Sim)")
  end
  textmsg("Interpreter-Modus (Sim) bereit")
  interpreter_mode()
end
"""


def sim_interpreter_starten(ip: str) -> None:
    """Simulation: Programm mit Greifer-Attrappen + interpreter_mode() an Port 30002 schicken."""
    print("Sim: starte Interpreter-Programm ...")
    with socket.create_connection((ip, PORT_SKRIPT), timeout=5) as s:
        s.sendall(SIM_PROGRAMM.encode())
    for _ in range(50):
        if _port_offen(ip, PORT, 0.5):
            return
        time.sleep(0.2)
    raise InterpreterFehler("Sim: Interpreter-Port 30020 antwortet nicht. Läuft das UR5-Programm in der VM "
                            "(Roboter eingeschaltet, Bremsen gelöst)?")


def greifer_tcp(is_sim: bool) -> np.ndarray:
    """config.GREIFER_TCP als 4x4. Fehlt er: Simulation = Flansch, echter Roboter = Fehler."""
    if config.GREIFER_TCP is None:
        if is_sim:
            print("  Hinweis: GREIFER_TCP nicht gesetzt – Simulation rechnet mit dem Flansch.")
            return np.eye(4)
        raise InterpreterFehler("config.GREIFER_TCP fehlt: TCP auf die Backenmitte vermessen und eintragen "
                                "(sonst greift der Roboter mit dem Flansch statt den Backen).")
    return pose_zu_matrix(config.GREIFER_TCP)


class InterpreterRobot:
    """Gleiche Bedienung wie Robot (move_j, move_l, up, down, ...), aber über den Interpreter-Modus."""

    def __init__(self, target=None, interpreter=None, rr=None):
        self.ip = resolve_ip(target)
        self.is_sim = self.ip == config.IP_SIM
        self.speed_factor = config.SPEED_SIM if self.is_sim else config.SPEED_REAL
        self._stop = threading.Event()
        self._defekt = None
        self._zaehler = int(time.time()) % 100000 * 10
        self._unterwegs = False         # Befehl gesendet, Quittung noch nicht da
        self.tcp = greifer_tcp(self.is_sim)
        print(f"Interpreter: {self.ip} ({'Simulation' if self.is_sim else '!!! ECHTER ROBOTER !!!'}) ...")
        if interpreter is None:
            if self.is_sim and not _port_offen(self.ip, PORT):
                sim_interpreter_starten(self.ip)
            interpreter = Interpreter(self.ip)
        if rr is None:
            from rtde_receive import RTDEReceiveInterface
            rr = RTDEReceiveInterface(self.ip)
        self.it, self.rr = interpreter, rr
        self.gripper = InterpreterGripper(self._senden, sim=self.is_sim)
        self._tcp_setzen()
        print(f"Verbunden. Geschwindigkeit {self.speed_factor:.0%}, TCP {np.round(self.tcp[:3, 3], 1)} mm")

    def _tcp_setzen(self):
        """set_tcp senden und warten, bis es ausgeführt ist ('ack' heißt nur: in der Warteschlange).
        Danach prüfen, ob der Controller den TCP wirklich verwendet und nicht weiter den Flansch meldet."""
        self._senden(f"set_tcp({urscript_pose(self.tcp)})")
        self._quittung_abwarten("TCP setzen")
        laenge = np.linalg.norm(self.tcp[:3, 3])
        if laenge < 20:                 # Flansch-naher TCP: nicht unterscheidbar
            return
        q, ist = self.rr.getActualQ(), self.T_tcp()[:3, 3]
        abw_tcp = np.abs(fk(q, self.tcp)[:3, 3] - ist).max()
        abw_flansch = np.abs(fk(q)[:3, 3] - ist).max()
        if abw_flansch < 10 and abw_tcp > abw_flansch:
            raise InterpreterFehler(
                f"Controller meldet nach set_tcp weiter den Flansch (Abweichung zum TCP {abw_tcp:.0f} mm). "
                "Am Pendant den TCP aus config.GREIFER_TCP anlegen, aktiv schalten und als Standard setzen, "
                "dann das Interpreter-Programm neu starten.")

    # --- Verbindung ---------------------------------------------------------
    def _senden(self, zeile):
        if self._defekt:
            raise InterpreterFehler(f"Nach einem Fehler werden keine Befehle mehr gesendet ({self._defekt}). "
                                    "Programm neu starten.")
        try:
            return self.it.senden(zeile)
        except InterpreterFehler as e:
            self._defekt = str(e)
            raise
        except KeyboardInterrupt:       # Zeile evtl. schon in der Warteschlange
            self.abbrechen()
            raise

    def disconnect(self):
        if self._unterwegs:             # nichts unbeaufsichtigt weiterlaufen lassen
            self.abbrechen()
        for schritt in (self.it.schliessen, self.rr.disconnect):
            try:
                schritt()
            except Exception:   # noqa: BLE001
                pass

    def __enter__(self):
        return self

    def __exit__(self, typ, value, tb):
        if typ is KeyboardInterrupt:
            print("\nAbgebrochen (Strg+C).")
        self.disconnect()
        return typ is KeyboardInterrupt

    def aufraeumen(self):
        """Gespeicherte Zeilen im Interpreter löschen (einmal pro Zyklus)."""
        self._senden("clear_interpreter()")

    def abbrechen(self):
        """Laufenden Befehl abbrechen; danach sendet dieses Objekt nichts mehr.
        'abort' bremst eine laufende movej/movel ab (geprüft in URSim 5.25); der Interpreter läuft weiter."""
        try:
            self.it.senden("abort", timeout=3)
        except Exception as e:   # noqa: BLE001
            print(f"  abort nicht bestätigt ({e}) – Roboter am Pendant stoppen!")
        self._unterwegs = False
        self._defekt = self._defekt or "abgebrochen"

    # --- Zustand ------------------------------------------------------------
    def joints(self):
        return poses.joints_to_deg(self.rr.getActualQ())

    def T_tcp(self) -> np.ndarray:
        """Ist-Pose des TCP (4x4 mm) vom Controller – mit seiner Kinematik-Kalibrierung, wie die Kamera-
        Kalibrierung und movel. Nach set_tcp gilt GREIFER_TCP."""
        p = self.rr.getActualTCPPose()
        return pose_zu_matrix([v * 1000 for v in p[:3]] + list(p[3:]))

    def pose(self):
        """TCP-Pose [x,y,z mm, roll,pitch,yaw Grad]."""
        return poses.tcp_from_robot(self.rr.getActualTCPPose())

    def show(self):
        print("  Gelenke [°]:      ", fmt(self.joints()))
        print("  TCP [mm, °]:      ", fmt(self.pose()))

    def speed(self, factor):
        self.speed_factor = max(0.01, min(1.0, factor))

    def stop(self):
        self._stop.set()

    # --- Warten ---------------------------------------------------------------
    def _zustand_pruefen(self, text):
        """Schutzstopp, Pause/Stopp am Pendant oder RTDE weg -> sofort Fehler statt Zeitlimit abwarten."""
        grund = None
        if not self.rr.isConnected():
            grund = "RTDE-Verbindung unterbrochen"
        elif self.rr.isProtectiveStopped() or self.rr.getSafetyMode() not in (1, 2):
            grund = f"Schutzstopp/Sicherheitsstopp (Modus {self.rr.getSafetyMode()}) – am Pendant quittieren"
        elif self.rr.getRuntimeState() != 2:
            grund = f"Programm am Pendant läuft nicht (Pause/Stopp, Zustand {self.rr.getRuntimeState()})"
        if grund:
            self._unterwegs = False
            self._defekt = grund
            raise InterpreterFehler(f"{text}: {grund}")

    def _quittung_abwarten(self, text, fertig=None):
        """Quittungsregister setzen lassen und warten, bis es da ist (= alles davor ausgeführt)."""
        self._zaehler += 1
        self._unterwegs = True
        self._senden(f"write_output_integer_register({config.QUITTUNG_REGISTER}, {self._zaehler})")
        ende = time.time() + config.INTERPRETER_TIMEOUT_S
        try:
            while self.rr.getOutputIntRegister(config.QUITTUNG_REGISTER) != self._zaehler:
                self._zustand_pruefen(text)
                if self._stop.is_set():
                    self._stop.clear()
                    self.abbrechen()
                    raise StopRequested("Fahrt gestoppt")
                if time.time() > ende:
                    self.abbrechen()
                    raise InterpreterFehler(f"{text}: nicht innerhalb {config.INTERPRETER_TIMEOUT_S} s fertig")
                time.sleep(0.02)
        except KeyboardInterrupt:
            self.abbrechen()
            raise
        self._unterwegs = False
        if fertig is not None:
            fertig()

    def _pruefe_gelenke(self, q, text):
        err = np.degrees(np.abs(np.subtract(self.rr.getActualQ(), q))).max()
        if err > config.TOLERANCE_DEG:
            raise InterpreterFehler(f"{text}: Ziel nicht erreicht ({err:.2f}°)")

    def _pruefe_position(self, T, text):
        err = np.abs(self.T_tcp()[:3, 3] - T[:3, 3]).max()
        if err > config.TOLERANCE_MM:
            raise InterpreterFehler(f"{text}: Ziel nicht erreicht ({err:.2f} mm)")

    # --- Bewegen ------------------------------------------------------------
    def move_j_rad(self, q: Sequence[float], speed: float | None = None) -> None:
        f = self.speed_factor * (speed or 1.0)
        text = f"move_j {fmt(np.degrees(q))}"
        print(f"→ {text}")
        self._senden(f"movej({urscript_gelenke(q)}, a={config.JOINT_ACCEL * f:.4f}, v={config.JOINT_SPEED * f:.4f})")
        self._quittung_abwarten(text, lambda: self._pruefe_gelenke(q, text))

    def move_l_matrix(self, T: np.ndarray, speed: float | None = None) -> None:
        f = self.speed_factor * (speed or 1.0)
        text = f"move_l {fmt(T[:3, 3])}"
        print(f"→ {text}")
        self._senden(f"movel({urscript_pose(T)}, a={config.LINEAR_ACCEL * f:.4f}, v={config.LINEAR_SPEED * f:.4f})")
        self._quittung_abwarten(text, lambda: self._pruefe_position(T, text))

    def move_j(self, target):
        """Gelenkfahrt. target: Posenname (joints, sonst tcp per IK) oder 6 Gelenkwinkel in Grad."""
        if isinstance(target, str):
            entry = poses.get(target)
            if "joints" in entry:
                q = poses.joints_to_rad(entry["joints"])
            else:
                q = self._ik(self._tcp_matrix(entry["tcp"]))
        else:
            q = poses.joints_to_rad(target)
        self.move_j_rad(q)

    def move_l(self, target, dx=0, dy=0, dz=0):
        """Linearfahrt. target: Posenname (tcp) oder [x,y,z mm, roll,pitch,yaw Grad]; dx/dy/dz in mm (Base)."""
        tcp = poses.get(target)["tcp"] if isinstance(target, str) else target
        self.move_l_matrix(verschoben(self._tcp_matrix(tcp), dz=dz, dx=dx, dy=dy))

    def move_rel(self, dx=0, dy=0, dz=0):
        self.move_l_matrix(verschoben(self.T_tcp(), dz=dz, dx=dx, dy=dy))

    def move_joint(self, index, delta_deg):
        q = self.joints()
        q[index] += delta_deg
        self.move_j(q)

    def up(self, mm):
        self.move_rel(dz=mm)

    def down(self, mm):
        self.move_rel(dz=-mm)

    def wait(self, seconds):
        time.sleep(seconds)

    @staticmethod
    def _tcp_matrix(tcp_mm_rpy):
        p = poses.tcp_to_robot(tcp_mm_rpy)
        return pose_zu_matrix([v * 1000 for v in p[:3]] + list(p[3:]))

    def _ik(self, T):
        q = ik_naechste(T, self.rr.getActualQ(), self.tcp)
        if q is None:
            raise InterpreterFehler("Pose nicht erreichbar (keine inverse Kinematik)")
        return q

    # --- Freedrive ------------------------------------------------------------
    def freedrive_an(self):
        """Arm von Hand führen. Solange aktiv, keine Fahrbefehle senden."""
        self._senden("freedrive_mode()")
        self._quittung_abwarten("Freedrive an")

    def freedrive_aus(self):
        self._senden("end_freedrive_mode()")
        self._quittung_abwarten("Freedrive aus")

    # --- Greifer ------------------------------------------------------------
    def greifer_zu(self):
        self.gripper.close()
        self._quittung_abwarten("Greifer zu")

    def greifer_auf(self):
        self.gripper.open()
        self._quittung_abwarten("Greifer auf")

    def greifer_prozent(self, prozent):
        """Greifer nur 'prozent' schließen (Befehl aus config.GREIFER_POSITION_BEFEHL)."""
        self.gripper.move_prozent(prozent)
        self._quittung_abwarten(f"Greifer {prozent:.0f} %")


def verbinden(target=None):
    """Roboter nach config.STEUERUNG: "interpreter" -> InterpreterRobot, sonst Robot (ur_rtde, Remote)."""
    if config.STEUERUNG == "interpreter":
        return InterpreterRobot(target)
    from .robot import Robot
    return Robot(target)
