"""Einstellungen für die Vision (Gummiteile in der Kiste finden). Vor Ort meist nur KAMERA anpassen."""
from pathlib import Path

ORDNER = Path(__file__).resolve().parent

# --- Kamera (Intel RealSense D435i) -----------------------------------------
KAMERA = "realsense"    # "realsense" ODER Ordner mit gespeicherten Aufnahmen (Test ohne Kamera),
                        # z. B. KAMERA = AUFNAHMEN
BREITE, HOEHE, FPS = 1280, 720, 15
PRESET = "High Accuracy"    # Tiefen-Preset: "High Accuracy" (weniger, aber sichere Punkte) / "Default"
LASER_MAX = True            # IR-Projektor auf volle Leistung (hilft auf schwarzem Gummi)
MITTELN = 10                # Tiefe über so viele Bilder mitteln (Kamera steht still -> weniger Rauschen)

# --- Dateien ----------------------------------------------------------------
DATEN = ORDNER / "daten"
AUFNAHMEN = DATEN / "aufnahmen"     # <name>_farbe.png, <name>_tiefe.png (mm, 16 bit), <name>_meta.json
LABELS = DATEN / "labels"           # <name>.txt im YOLO-pose-Format (von labeln.py)
DATENSATZ = DATEN / "datensatz"     # von trainieren.py zusammengestellt
BEREICH_DATEI = DATEN / "bereich.json"  # Kistenboden im Bild (aufnehmen.py, Taste b)
MODELL = ORDNER / "modelle" / "teile_pose.pt"
KALIBRIERUNG = DATEN / "kalibrierung.json"  # Kamera -> Roboterbasis (von kalibrieren.py)

# --- Kalibrierung (kalibrieren.py, marker_pdf.py) ----------------------------
MARKER_DICT = "DICT_4X4_50"   # ArUco-Wörterbuch der gedruckten Marker
MARKER_MM = 50                # Kantenlänge der Marker auf dem Ausdruck
MAX_GELENK_ABWEICHUNG = 0.5   # Grad: so weit darf der Roboter beim Foto von der Kalibrier-Fotopose abweichen

KEYPOINTS = ["kopf", "fuss", "nase"]  # kopf = Mitte Oberseite (kleines Loch), fuss = Mitte große Öffnung,
                                      # nase = Spitze des Flansches

# --- Teil (aus dem CAD-Modell, grob) ----------------------------------------
TEIL_LAENGE_MM = 63.0   # Kopf bis Fuß
BALG_RADIUS_MM = 17.0   # Außenradius des Balgs (Oberfläche -> Achse), laut CAD 16,5-17 mm, Flansch 20-24 mm
# Liegende Teile: Abstand gemessene Oberfläche im Tiefenbild -> Achse. Kleiner als BALG_RADIUS_MM, weil die
# RealSense die schmale, gerippte Wölbung des Balgs ca. 7 mm zu tief misst (flache Flächen nur ~2 mm).
# Bestimmt aus 125 liegenden Teilen (Hand-Labels, Fotopose, Kalibrierung): damit liegt die Achse im Median
# ~18 mm über dem Kistenboden wie laut CAD. Gilt für die Fotopose (~660 mm Abstand, Blick senkrecht) –
# bei anderer Fotopose/Beleuchtung neu bestimmen.
ACHSE_UNTER_OBERFLAECHE_MM = 8.0

# --- Training ---------------------------------------------------------------
BASIS = "yolo11s-pose.pt"   # yolo11n-pose.pt = schneller/kleiner, yolo11s-pose.pt = genauer
EPOCHEN = 150
BILDGROESSE = 1280
BATCH = 8                   # bei "out of memory" auf der GPU verkleinern
VAL_ANTEIL = 0.15
KP_SIGMA = 0.10            # Toleranz der Keypoints im Training (0.05 = sehr streng, lernt langsam)

# --- Erkennung --------------------------------------------------------------
MIN_SICHERHEIT = 0.5    # Mindest-Konfidenz für ein Teil
KP_SICHTBAR = 0.5       # Mindest-Konfidenz, damit ein Keypoint als sichtbar gilt
GREIFBARE_LAGEN = ("liegend", "stehend")
LIEGEND_MAX_GRAD = 35   # Achse höchstens so steil gegen die Waagerechte -> "liegend", bis 60° "schraeg",
STEHEND_MIN_GRAD = 60   # ab hier "stehend" / "kopfueber"
GRIFF_ANTEIL = 0.35     # Griffpunkt auf der Achse: 0 = Kopf, 1 = Fuß (liegende Teile)
RAND_PX = 40            # Mindestabstand Griffpunkt <-> Rand des Kistenbodens (Pixel)
UEBERLAPP_MAX = 0.4     # Box zu mehr als diesem Anteil von anderen Boxen überdeckt -> nicht greifbar
OBEN_TOLERANZ_MM = 15   # in der Box des Teils darf nichts mehr als das über dem Teil liegen
