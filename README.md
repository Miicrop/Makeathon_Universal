# Makeathon – Universal Robot + Kamera

```
robotik/     Robotersteuerung (Python, ur_rtde) – Anleitung: robotik/ANLEITUNG.md
vision/      Bildverarbeitung: Gummiteile in der Kiste finden (RealSense + YOLO-pose) – Anleitung: vision/README.md
URSim_.../   VirtualBox-VM der UR-Simulation (nicht verschieben, VirtualBox kennt den Pfad)
```

## Einrichten (einmalig)
```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -r requirements.txt
.\.venv\Scripts\python -m pip install -r vision\requirements.txt   # Vision (PyTorch, ~1 GB)
```
VS Code nutzt die `.venv` automatisch (`.vscode/settings.json`).

## Kurzfassung Robotik
- `robotik/config.py` → `TARGET = "sim"` oder `"real"`, Greifer wählen
- `robotik/teach.py` mit ▶ starten → GUI zum Joggen und Posen einlernen
- `robotik/programme/vorlage.py` kopieren → Schritte eintragen → ▶

```python
with Robot() as r:
    r.move_j("home")
    r.move_l("above_charger", dy=22)
    r.down(60); r.gripper.close(); r.up(60)
```

Details, alle Befehle und Fehlerhilfe: [robotik/ANLEITUNG.md](robotik/ANLEITUNG.md)
