"""Einstellungen für die Vision. Vor Ort meist nur KAMERA und METHODE anpassen."""
from pathlib import Path

ORDNER = Path(__file__).resolve().parent

# --- Kamera -----------------------------------------------------------------
KAMERA = 0              # Index der Kamera (0, 1, ...) ODER Ordner mit Bildern zum Testen,
                        # z. B. KAMERA = ORDNER / "daten" / "test"
BREITE, HOEHE = 1280, 720

# --- Slots ------------------------------------------------------------------
SLOTS_DATEI = ORDNER / "slots.json"
ENDEN_PRO_SLOT = 1      # 1 = pro Teil ist nur EINE Stirnseite sichtbar (z. B. 18650 schräg von vorn):
                        #     Slot-Rechteck eng um die sichtbare Stirnseite ziehen -> plus / minus / leer
                        # 2 = beide Enden sichtbar (Teil liegt quer im Bild): Slot = ganzes Teil,
                        #     linkes + rechtes Ende werden einzeln geprüft -> plus_links / plus_rechts
ENDE_ANTEIL = 0.35      # nur bei 2: wie viel vom Slot (links/rechts) als End-Ausschnitt genommen wird

# --- Erkennung --------------------------------------------------------------
METHODE = "ki"          # "ki" oder "klassisch"
MIN_SICHERHEIT = 0.6    # darunter gilt ein Ende als "unsicher"

# --- Dateien ----------------------------------------------------------------
DATEN = ORDNER / "daten"
KLASSEN_ORDNER = DATEN / "klassen"      # plus/ minus/ leer/  (von aufnehmen.py gefüllt)
ROH_ORDNER = DATEN / "roh"              # Vollbilder
MODELL = ORDNER / "modelle" / "terminal.pt"
REFERENZ_ORDNER = ORDNER / "referenz"   # für den klassischen Weg

KLASSEN = ["plus", "minus", "leer"]
