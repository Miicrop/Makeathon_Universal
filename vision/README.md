# Vision

Erkennt mit einer Kamera, wie Teile in festen Slots liegen (z. B. Pluspol links/rechts bei 18650-Zellen).
Es gibt eine KI-Methode (YOLO-Klassifikation) und eine klassische Methode (Referenzvergleich).

Schritt-für-Schritt: [ANLEITUNG.md](ANLEITUNG.md)

| Datei                 | Zweck                                       |
|-----------------------|---------------------------------------------|
| `vision_config.py`    | Einstellungen (Kamera, Methode, Slots)      |
| `kamera.py`           | Kamera prüfen                               |
| `slots_einrichten.py` | Slots im Bild festlegen                     |
| `klassisch.py`        | Referenzen aufnehmen + klassisch erkennen   |
| `aufnehmen.py`        | Trainingsdaten aufnehmen (ohne Labeln)      |
| `trainieren.py`       | KI trainieren                               |
| `erkennen.py`         | Live-Erkennung + `Vision`-Klasse für die Robotik |
| `ausschnitte.py`      | gemeinsame Hilfsfunktionen                  |
| `test_synthetisch.py` | Komplett-Test ohne Kamera/Teile             |
