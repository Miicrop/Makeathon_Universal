# Anleitung Vision

Die Kamera schaut auf feste Ablage-Slots. Für jeden Slot wird bestimmt, wie das Teil liegt.
Es gibt zwei Aufbauten, Einstellung `ENDEN_PRO_SLOT` in `vision_config.py`:

| Aufbau | Was die Kamera sieht | Slot-Rechteck | Ergebnis je Slot |
|---|---|---|---|
| **`1` (Standard)** | nur **eine Stirnseite** je Zelle (Zelle schräg/frontal zur Kamera) | eng um die sichtbare Stirnseite | `plus` / `minus` (= welcher Pol zur Kamera zeigt), `leer`, `unsicher` |
| `2` | **beide Enden** (Zelle liegt quer im Bild) | um die ganze Zelle | `plus_links` / `plus_rechts` (hochkant: `plus_oben` / `plus_unten`), `leer`, `unsicher` |

Bei Aufbau `2` wird jedes Ende einzeln als `plus`, `minus` oder `leer` erkannt. Passen beide
nicht zusammen (z. B. zweimal plus), lautet das Ergebnis `unsicher`, statt dass falsch geraten
wird. Bei Aufbau `1` wird `unsicher`, wenn die Erkennung unter `MIN_SICHERHEIT` liegt.

Es gibt zwei Methoden. Umschalten in `vision_config.py` → `METHODE`:
- **`klassisch`**: Vergleich mit Referenzbildern. Kein Training, in 1 Minute eingerichtet, aber
  empfindlich gegenüber anderem Licht oder verrutschter Kamera.
- **`ki`**: kleines neuronales Netz (YOLO-Klassifikation). Braucht ~20–30 Aufnahmen und ein paar
  Minuten Training, ist dafür deutlich robuster.

Alle Skripte startest du in VS Code mit ▶.

---

## Einmalig vorbereiten (zuhause, mit Internet!)
```powershell
.\.venv\Scripts\python -m pip install -r vision\requirements.txt
```
Das vortrainierte Startmodell `vision/modelle/yolo11n-cls.pt` wird beim ersten Training
heruntergeladen. **Diesen Ordner mit auf den Laptop nehmen**, falls es vor Ort kein Internet gibt.

---

## 1. Kamera prüfen
`kamera.py` → ▶. Das Live-Bild erscheint (q beendet).
Falsche Kamera? In `vision_config.py` `KAMERA = 1` (oder 2 …) setzen.

**Tipps für den Aufbau:** Kamera fest montieren und möglichst gleichmäßiges Licht verwenden (kein
Fenster im Hintergrund). Die Enden sollten groß genug im Bild sein.

## 2. Slots festlegen
`slots_einrichten.py` → ▶. Um jeden Slot ein Rechteck ziehen, **in der Reihenfolge Slot 1, 2, 3, 4**.
Jedes Rechteck mit Enter bestätigen, mit Esc beenden. Das Ergebnis wird in `slots.json` gespeichert.

- **Aufbau 1:** Rechteck eng um die Stirnseite ziehen, mit etwas Rand, weil die Zellen nicht immer
  exakt gleich liegen.
- **Aufbau 2:** Rechteck um die ganze Zelle. Die End-Bereiche (je 35 %) werden automatisch gebildet
  und angezeigt. Passt das nicht, `ENDE_ANTEIL` anpassen.

**Kamera verrutscht?** Nur diesen Schritt wiederholen. Bei der KI-Methode ist danach meist
kein neues Training nötig.

## 3a. Klassisch (schnell lauffähig)
`klassisch.py` → ▶
1. Alle Slots mit **Pluspol** zur Kamera (Aufbau 2: Pluspol links) belegen → Taste **p**
2. Alle Slots mit **Minuspol** zur Kamera (Aufbau 2: Pluspol rechts) belegen → Taste **m**
3. Alle Slots **leer** → Taste **l** (nötig, damit leere Slots erkannt werden)

Danach siehst du die Erkennung live. Mit **c** löschst du die Referenzen und fängst neu an.

## 3b. KI: Daten aufnehmen
`aufnehmen.py` → ▶
1. Teile in die Slots legen.
2. Mit den Tasten **1–4** für jeden Slot einstellen, wie das Teil liegt. Die Belegung steht über
   jedem Slot: plus → minus → leer (Aufbau 2: plus_links → plus_rechts → leer).
3. **Leertaste** speichert. Die End-Ausschnitte landen automatisch in
   `daten/klassen/plus|minus|leer/`.
4. Teile umlegen, leicht verschieben, mal einen Slot leer lassen, Licht etwas ändern. Wiederholen,
   **20–30 Mal**.

> Die angezeigte Belegung muss stimmen, bevor du die Leertaste drückst. Falsche Labels verderben
> das Training.

## 4. KI trainieren
`trainieren.py` → ▶. Am Ende steht die Genauigkeit auf den Prüfbildern, das Modell wird unter
`modelle/terminal.pt` gespeichert.

- Laptop ohne GPU: wenige Minuten. Zuhause mit der RTX 3070 geht es schneller (siehe unten).
- Genauigkeit schlecht? Mehr und abwechslungsreichere Aufnahmen machen, `EPOCHEN` erhöhen, oder
  `BILDGROESSE` auf 224 setzen (in `trainieren.py`).

## 5. Erkennen
`erkennen.py` → ▶. Du siehst das Ergebnis je Slot live. Mit **m** wechselst du zwischen KI und klassisch.

**Im eigenen Code:**
```python
from vision.erkennen import Vision       # aus robotik/programme: Projektordner im sys.path

with Vision() as v:
    ergebnis = v.lese()   # {1: ("plus", 0.98), 2: ("leer", 0.99), 3: ("minus", 0.95), 4: ...}
```

---

## Anbindung an den Roboter

| Roboter läuft …            | Datei                                         | Was passiert                                  |
|----------------------------|-----------------------------------------------|-----------------------------------------------|
| in Python                  | `robotik/programme/beispiel_pick_place.py`    | `USE_VISION = True`: Kamera liest alle Slots, leere werden übersprungen, bei `unsicher` wird abgebrochen |
| am Pendant (PolyScope)     | `robotik/programme/beispiel_polyscope_vision.py` | schickt je Slot eine Zahl an PolyScope (`slot1`…`slot4`: 0 leer, 1 Pluspol zur Kamera bzw. plus links, 2 Minuspol bzw. plus rechts, -1 unsicher) |

Welche Lage „Zelle drehen“ bedeutet, hängt vom Aufbau ab: `FLIP_IF` in `beispiel_pick_place.py`.

---

## Testen ohne Kamera und Teile
`test_synthetisch.py` → ▶. Das Skript zeichnet künstliche 18650-Zellen für beide Aufbauten,
trainiert damit und prüft beide Methoden. Es läuft in etwa 40 s. Danach kannst du dir die Testbilder live ansehen, indem du in
`vision_config.py` vorübergehend setzt:
```python
KAMERA = ORDNER / "daten" / "synth" / "stirnseite" / "test"
SLOTS_DATEI = ORDNER / "daten" / "synth" / "stirnseite" / "slots.json"
MODELL = ORDNER / "daten" / "synth" / "stirnseite" / "terminal.pt"
```
Bei einem Bilderordner als Kamera schaltet jede Taste zum nächsten Bild weiter.

Zum Ausprobieren mit echten Dingen eignen sich z. B. 4 Stifte mit Kappe: Die Kappe gilt als
„plus“, das andere Ende als „minus“.

---

## Training zuhause mit GPU
Auf dem Rechner mit der RTX 3070 einmalig die GPU-Version von PyTorch installieren. Den genauen
Befehl liefert pytorch.org → „Get Started“ (Windows, Pip, CUDA wählen). Er sieht ungefähr so aus:
```powershell
.\.venv\Scripts\python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cuXXX --force-reinstall
```
`trainieren.py` nutzt die GPU dann automatisch. Danach `daten/klassen/` vom Laptop herüberkopieren,
trainieren und `modelle/terminal.pt` zurückkopieren.

---

## Wenn die Teile nicht in festen Slots liegen
Dann braucht man **Detektion** statt Ausschnitten: YOLO findet die Terminals überall im Bild. Dafür
musst du Boxen labeln, z. B. mit Roboflow (kostenloser Plan) oder X-AnyLabeling, im YOLO-Format
exportieren und mit `YOLO("yolo11n.pt").train(data=".../data.yaml")` trainieren. Jede gefundene
Batterie ordnest du anschließend dem nächstgelegenen Slot-Mittelpunkt zu. Das ist hier noch nicht
eingebaut und wäre der nächste Ausbauschritt.

---

## Wenn etwas nicht klappt

| Problem                                    | Lösung                                                        |
|--------------------------------------------|---------------------------------------------------------------|
| `Kamera 0 lässt sich nicht öffnen`         | Anderen Index in `vision_config.py`. Ist die Kamera noch in einem anderen Programm offen? |
| `Noch keine Slots festgelegt`              | `slots_einrichten.py` ausführen                               |
| `Kein Modell ... erst trainieren.py`       | Trainieren oder `METHODE = "klassisch"`                       |
| Viele `unsicher`                           | KI: mehr Aufnahmen. Klassisch: Referenzen neu aufnehmen (c, dann p/r/l). `MIN_SICHERHEIT` prüfen. |
| Leere Slots werden nicht erkannt (klassisch) | Leer-Referenz mit Taste **l** aufnehmen                     |
| Training lädt nichts herunter (kein Internet) | `modelle/yolo11n-cls.pt` von zuhause mitbringen            |
