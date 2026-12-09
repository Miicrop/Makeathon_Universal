"""Zentrale Einstellungen. Vor Ort meist nur TARGET, IP_REAL und GRIPPER anpassen."""

# --- Sim oder echter Roboter -----------------------------------------------
# Gilt für alle Skripte, die mit dem ▶-Button in VS Code gestartet werden.
TARGET = "sim"                # "sim" oder "real"

IP_SIM = "127.0.0.1"          # URSim in VirtualBox (Port-Forwarding)
IP_REAL = "192.168.0.100"     # echter Roboter: am Pendant unter Einstellungen > Netzwerk ablesen

# --- Geschwindigkeit --------------------------------------------------------
# Grundwerte (= 100 %). Der Faktor wird pro Programm mit r.speed(...) gesetzt.
JOINT_SPEED = 1.05    # rad/s   (~60 °/s)
JOINT_ACCEL = 1.4     # rad/s²
LINEAR_SPEED = 0.25   # m/s
LINEAR_ACCEL = 1.2    # m/s²
SPEED_SIM = 1.0       # Start-Faktor in der Simulation
SPEED_REAL = 0.25     # Start-Faktor am echten Roboter (vorsichtig!)

# Erlaubte Abweichung nach einer Fahrt, sonst Fehler
TOLERANCE_MM = 1.0
TOLERANCE_DEG = 0.2

# --- Greifer ----------------------------------------------------------------
# "dummy"   -> nur Ausgabe (Simulation)
# "robotiq" -> Robotiq 2F-85/140/Hand-E über URCap (Port 63352)
# "io"      -> digitaler Ausgang: Magnet, Pneumatik, Zimmer mit IO-Ansteuerung
GRIPPER = "dummy"

ROBOTIQ = {
    "speed": 150,   # 0..255
    "force": 100,   # 0..255
}

IO_GRIPPER = {
    "tool_output": True,    # True = Tool-Flansch-Ausgang, False = Standard-Ausgang im Schaltschrank
    "pin": 0,               # Ausgangsnummer
    "closed_is_on": True,   # True: Ausgang AN = Greifer zu / Magnet an
    "second_pin": None,     # z. B. 1 für Zimmer/Pneumatik mit separatem "auf"-Signal, sonst None
    "switch_time_s": 0.3,   # Wartezeit nach dem Schalten
}

# --- Bin-Picking --------------------------------------------------------------
# Roboter: UR5e (DH-Parameter in mm, morgen am Typenschild bestätigen)
ROBOTER_DH = {"d1": 162.5, "a2": -425.0, "a3": -392.2, "d4": 133.3, "d5": 99.7, "d6": 99.6}

# Steuerung: "interpreter" = Pendant-Programm mit interpreter_mode() (kein Remote-Modus nötig)
#            "rtde"        = ur_rtde-Steuerung (Roboter muss im Remote-Modus sein)
STEUERUNG = "interpreter"
# TCP des Greifers (Backenmitte) relativ zum Flansch: x,y,z mm + Rotationsvektor rad – MORGEN MESSEN
# z: Flansch -> Backenunterseite 278,8 mm (auf dem Kistenboden gemessen) - 14,5 mm bis Backenmitte
# rz = 90°: Schließrichtung entlang Werkzeug-Y (gemessen mit tests/schliessrichtung.py)
GREIFER_TCP = [0, 0, 264.3, 0, 0, 1.570796]   # None = Sim rechnet mit Flansch, echter Roboter verweigert
INTERPRETER_TIMEOUT_S = 60    # so lange darf ein Befehl dauern
QUITTUNG_REGISTER = 19        # Ausgangsregister (int) für die Fertig-Meldung (nicht gleichzeitig mit PolyScopeBridge)

# Griff (liegende Teile, von oben quer über den Balg) – MORGEN MIT DEN BACKEN ANPASSEN
GRIFF_ABSTAND_FUSS_MM = 30     # Griffpunkt auf der Achse, so weit vom Fuß (große Öffnung) entfernt (Backenmitte; 25 war zu nah am Fuß)
GRIFF_MAX_NEIGUNG = 25         # Grad: steilere Teile nicht greifen
BACKE_BREITE_MM = 18           # Backe entlang der Teilachse (gemessen an den grünen Backen)
BACKE_DICKE_MM = 60            # Backe quer, in Schließrichtung: Backen 60 und 52 mm, die dickere gilt für beide Seiten
OEFFNUNG_MM = 46               # lichte Weite zwischen den Backen, geöffnet (CAD)
FREIRAUM_TOLERANZ_MM = 10      # so viel darf im Backenbereich über dem Boden liegen
FREIRAUM_MAX_ANTEIL = 0.03     # Anteil der Pixel, die höher sein dürfen (Rauschen)

# Bewegung / Ablage – MORGEN AM TRÄGER ANPASSEN
ANFAHRT_MM = 80                # so weit über dem Griffpunkt wird angefahren
DORN_HUB_MM = 70               # Weg beim Aufstecken (Fuß beginnt so weit über der Endlage) = Dornhöhe ~60 mm + 10
AUFSTECK_SPEED = 0.1           # Geschwindigkeitsfaktor beim Aufstecken
RUECKZUG_MM = 60               # nach dem Loslassen so weit senkrecht hoch
TRAEGER_NASE_IM_WERKZEUG = "+z"  # beim Einlernen von traeger_griff: Nase zeigt in diese Werkzeugrichtung
TRAEGER_ANFAHRT_SEKTOR = (-180, 180)  # erlaubte Richtung des Werkzeugs am Träger (Grad, Base, gegen Uhrzeiger)
HANDGELENK_MAX_GRAD = 170      # Handgelenk 3 darf sich so weit gegenüber den Zwischenposen drehen
MAX_GELENKSPRUNG_LINEAR_GRAD = 30  # mehr Gelenkänderung bei einer kurzen Linearfahrt = Umklappen
BODEN_SUCHRADIUS_MM = 80        # Kistenboden wird im Quadrat ± so viel um den Griffpunkt gesucht
