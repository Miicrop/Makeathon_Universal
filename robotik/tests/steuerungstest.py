"""Steuerungstest Schritt für Schritt: Kann Python (ur_rtde) den Roboter bewegen?

Start (im Projektordner):
    .\\.venv\\Scripts\\python robotik\\tests\\steuerungstest.py real            # Variante A: Remote Control
    .\\.venv\\Scripts\\python robotik\\tests\\steuerungstest.py real --urcap    # Variante B: ExternalControl URCapX

Ablauf: 1. lesen  2. Dashboard  3. Steuerung verbinden  4. TCP anzeigen  5. 20 mm hoch und zurück
Bewegt wird nur nach Bestätigung, langsam (25 mm/s). Not-Aus in Reichweite, Arbeitsraum frei!
"""
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
from ur.robot import resolve_ip  # noqa: E402

HUB_MM = 20          # so weit nach oben (Base-z) und zurück
SPEED = 0.025        # m/s
ACCEL = 0.2          # m/s²
ROBOTERMODI = {-1: "keine Verbindung", 0: "nicht verbunden", 1: "bestätige Sicherheit", 2: "bootet",
               3: "aus", 4: "an (Bremsen zu)", 5: "Leerlauf", 6: "Rückfahrt", 7: "läuft", 8: "Update"}


def frage(text):
    return input(f"{text} [Enter = ja, n = nein] ").strip().lower() != "n"


def schritt(nr, text):
    print(f"\n=== {nr}. {text} ===")


def main():
    ip = resolve_ip()
    urcap = "--urcap" in sys.argv
    print(f"Roboter: {ip}   Variante: {'B (ExternalControl URCapX)' if urcap else 'A (Remote Control)'}")

    # 1. Lesen ------------------------------------------------------------------
    schritt(1, "Lesen (RTDE)")
    from rtde_receive import RTDEReceiveInterface
    rr = RTDEReceiveInterface(ip)
    modus = rr.getRobotMode()
    print(f"  Robotermodus: {modus} ({ROBOTERMODI.get(modus, '?')})")
    print(f"  TCP [mm]:     {np.round(np.array(rr.getActualTCPPose()[:3]) * 1000, 1)}")
    if modus != 7:
        print("  -> Roboter am Pendant einschalten und Bremsen lösen (Modus muss 'läuft' sein), dann neu starten.")
        return

    # 2. Dashboard (nur Info) ------------------------------------------------------
    schritt(2, "Dashboard-Server (nur Info, für den Test nicht nötig)")
    try:
        from dashboard_client import DashboardClient
        dash = DashboardClient(ip)
        dash.connect()
        print(f"  PolyScope:      {dash.polyscopeVersion()}")
        print(f"  Remote Control: {dash.isInRemoteControl()}")
        dash.disconnect()
    except Exception as e:   # noqa: BLE001
        print(f"  Nicht erreichbar ({e}). Unter PolyScope X evtl. nicht aktiv – für den Test egal.")

    # 3. Steuerung verbinden ---------------------------------------------------------
    schritt(3, "Steuerung verbinden (RTDEControlInterface)")
    from rtde_control import RTDEControlInterface as RTDEControl
    if urcap:
        print("  Gleich wartet Python auf das Pendant-Programm. Dann am Pendant das Programm mit dem")
        print("  'External Control'-Knoten STARTEN (Host-IP = IP dieses Laptops, Port 50002).")
        input("  Bereit? Enter drücken, dann am Pendant auf Play ...")
        flags = RTDEControl.FLAG_USE_EXT_UR_CAP | RTDEControl.FLAG_UPLOAD_SCRIPT
    else:
        print("  Roboter muss im Modus 'Remote Control' sein (am Pendant umschalten).")
        flags = RTDEControl.FLAG_UPLOAD_SCRIPT
    try:
        rc = RTDEControl(ip, -1.0, flags)
    except Exception as e:   # noqa: BLE001
        print(f"  FEHLGESCHLAGEN: {e}")
        if urcap:
            print("  -> URCapX installiert? Host-IP im External-Control-Knoten = Laptop-IP? Firewall erlaubt "
                  "Port 50002 (Windows-Firewall-Dialog bestätigen)? Programm erst NACH dem Enter gestartet?")
        else:
            print("  -> Remote Control aktiv? Dienste RTDE + Primary Client Interface am Pendant freigegeben?\n"
                  "     Sonst Variante B testen:  ... steuerungstest.py real --urcap")
        return
    print("  Verbunden.")

    try:
        # 4. TCP anzeigen --------------------------------------------------------------
        schritt(4, "Aktiver TCP")
        tcp = rc.getTCPOffset()
        print(f"  TCP-Versatz: x {tcp[0]*1000:.1f}  y {tcp[1]*1000:.1f}  z {tcp[2]*1000:.1f} mm  "
              f"(Rotation {np.round(np.degrees(tcp[3:]), 1)} °)")
        print("  -> Sollte der TCP sein, den ihr am Pendant aktiv habt (z. B. die Antipp-Spitze).")

        # 5. Bewegen ------------------------------------------------------------------
        schritt(5, f"Bewegung: {HUB_MM} mm nach oben und zurück, {SPEED*1000:.0f} mm/s")
        print("  Arbeitsraum frei? Not-Aus in Reichweite? Geschwindigkeitsregler am Pendant ggf. niedrig.")
        if not frage("  Jetzt fahren?"):
            print("  Übersprungen.")
            return
        start = rr.getActualTCPPose()
        oben = list(start)
        oben[2] += HUB_MM / 1000
        ok = rc.moveL(oben, SPEED, ACCEL)
        time.sleep(0.3)
        hoch = (rr.getActualTCPPose()[2] - start[2]) * 1000
        print(f"  Hoch: {'ok' if ok else 'FEHLER'}, gefahren {hoch:.1f} mm")
        ok2 = rc.moveL(start, SPEED, ACCEL)
        time.sleep(0.3)
        rest = np.linalg.norm(np.subtract(rr.getActualTCPPose()[:3], start[:3])) * 1000
        print(f"  Zurück: {'ok' if ok2 else 'FEHLER'}, Abweichung zur Startposition {rest:.2f} mm")
        if ok and ok2 and abs(hoch - HUB_MM) < 1 and rest < 1:
            print("\nTEST ERFOLGREICH: Python kann den Roboter steuern.")
        else:
            print("\nBewegung nicht wie erwartet – Ausgabe oben und Pendant (Meldungen) prüfen.")
    finally:
        for f in (rc.stopScript, rc.disconnect, rr.disconnect):
            try:
                f()
            except Exception:   # noqa: BLE001
                pass


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
