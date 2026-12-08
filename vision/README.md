# Vision: Gummiteile in der Kiste finden

Eine **Intel RealSense D435i** am Roboterflansch schaut von oben in die Kiste. Ein KI-Modell (YOLO-pose)
findet jedes Teil mit 3 Punkten, die Tiefe macht daraus die **Lage im Raum**. Ausgegeben werden die
1–2 am besten greifbaren Teile.

| Punkt | Wo |
|---|---|
| **Kopf** (K, rot) | Mitte der Oberseite – das kleine Loch |
| **Fuß** (F, grün) | Mitte der großen Öffnung |
| **Nase** (N, magenta) | Spitze des Flansches |

| Datei | Zweck |
|---|---|
| `vision_config.py` | alle Einstellungen |
| `kamera.py` | RealSense (Farbe + Tiefe) oder gespeicherte Aufnahmen; 3D-Hilfen. ▶ = Live-Bild |
| `aufnehmen.py` | Aufnahmen machen, Kistenboden festlegen |
| `labeln.py` | Klick-Tool: Box + 3 Punkte pro Teil |
| `trainieren.py` | Modell trainieren |
| `erkennen.py` | Erkennung + `Vision`-Klasse für die Robotik |
| `kalibrieren.py` | Kalibrierung Kamera → Roboterbasis durch Antippen von Markern |
| `marker_pdf.py` | erzeugt `marker_a4.pdf` (ArUco-Marker zum Ausdrucken) |

## Einrichten
```powershell
.\.venv\Scripts\python -m pip install -r vision\requirements.txt
```
Kamera an einen **USB-3**-Port (blau). Alles läuft direkt über `pyrealsense2`, der *RealSense Viewer*
wird nicht gebraucht – er muss sogar **geschlossen** sein, sonst ist die Kamera belegt.
`aufnehmen.py` zeigt die Tiefenqualität selbst an („Tiefe gültig … auf Dunklem …“ = Anteil der
Pixel mit Tiefe im Kistenbereich bzw. auf den schwarzen Teilen; > 80 % ist gut).

## Ablauf

**1. Aufnehmen** – `aufnehmen.py` (▶). Roboter in die Fotoposition über der Kiste fahren.
- Abstand Kamera–Kistenboden **45–60 cm** (die D435i misst erst ab ~28 cm). Der Abstand zur Bildmitte
  wird im Bild angezeigt.
- `b`: Rechteck um den **Kistenboden** ziehen (einmal pro Aufbau).
- `Leertaste`: Aufnahme speichern (Farbe + über 10 Bilder gemittelte Tiefe).
- Zwischen den Aufnahmen Kiste schütteln oder neu einschütten. Variieren: Füllmenge (2 Teile bis voll),
  ab und zu Fotoposition ±5 cm / leicht gekippt, Licht. **Ziel: 200–400 Aufnahmen.**

**2. Labeln** – `labeln.py` (▶). Pro Teil: **Box ziehen → Kopf, Fuß, Nase klicken** (`x` = Punkt nicht
sichtbar). Punkte lassen sich ziehen, `d` löscht das ausgewählte Teil, `u` = rückgängig,
`Enter` = speichern + nächstes Bild, `h` = Hilfe.
- **Kopf** = Mitte der kleinen Stirnseite des Balgs (mit dem kleinen Loch), **Fuß** = Mitte der großen
  Öffnung am Flansch, **Nase** = Spitze des tropfenförmigen Flanschs. Bei liegenden Teilen sitzen
  Kopf und Fuß auf dem Umriss; man klickt sie dort, wo die Achse den Umriss trifft.
- Stehend (man sieht von oben auf den Kopf): Kopf klicken, Fuß = `x`, Nase klicken, wenn die Flanschspitze
  daneben zu sehen ist. Kopfüber (große Öffnung oben): Fuß klicken, Kopf = `x`.
- Jedes Teil labeln, das zu mehr als ~30 % sichtbar ist, auch außerhalb des gelben Kistenbereichs.
  Verdeckte Punkte = `x`. Die grünen Greiferbacken nicht labeln, die lernt das Modell als Hintergrund.
- Box eng um den sichtbaren Teil des Teils.
- **Schnell werden:** erst ~40 Bilder von Hand labeln → trainieren (Schritt 3) → `labeln.py` erneut
  starten: jetzt schlägt das Modell die Labels vor, nur noch korrigieren. Danach nachtrainieren.

**3. Trainieren** – `trainieren.py`. Auf der CPU sehr langsam; besser auf einem PC mit NVIDIA-GPU:
Ordner `vision/` dorthin kopieren (mit `daten/aufnahmen` und `daten/labels`), dort
`pip install ultralytics` und `python trainieren.py`, danach `modelle/teile_pose.pt` zurückkopieren.
Kurven und Beispielbilder liegen in `modelle/laeufe/teile/`.

**4. Erkennen** – `erkennen.py` (▶) live, oder `python erkennen.py daten/aufnahmen` für gespeicherte
Aufnahmen (Taste = nächstes Bild). Grün = greifbar (Kreuz = Griffpunkt, Nummer = Rang), rot = nicht
greifbar (Gründe stehen in der Konsole).

## Ausgabe (`Teil`)

| Feld | Bedeutung |
|---|---|
| `pos_mm` | Griffpunkt 3D im **Kamerasystem** (x rechts, y unten, z Blickrichtung) |
| `R` | Ausrichtung (3×3, Spalten: Achse Kopf→Fuß, Richtung zur Nase, Kreuzprodukt) |
| `kopf_mm`, `fuss_mm` | Enden der Achse in 3D |
| `lage` | `liegend`, `schraeg`, `stehend`, `kopfueber`, `unklar` |
| `neigung` | Achse gegen die Bildebene in Grad (0 = flach) |
| `x, y`, `winkel`, `nase_seite` | dasselbe im Bild (Pixel, Grad) |
| `greifbar`, `gruende`, `score` | Bewertung: Konfidenz, Punkte sichtbar, Lage, Abstand zum Rand, Überlappung, nichts liegt höher |

## Kalibrierung Kamera → Roboterbasis (`kalibrieren.py`)

Gilt für **eine feste Fotoposition**: Marker in der Kiste werden fotografiert und dann mit einer Spitze
am Roboter angetippt; aus den Punktpaaren wird die Transformation berechnet.

**Material:** `marker_a4.pdf` (neu erzeugen mit `marker_pdf.py`) mit **100 %** drucken, 100-mm-Linie
nachmessen. Mattes Papier, auf steife Platten kleben, ausschneiden (weißen Rand lassen). Antipp-Spitze fest
im Greifer, **TCP am Pendant auf die Spitze** einstellen (Überstand ist egal, nur der TCP muss stimmen).

1. Marker in die Kiste legen: einige auf den Boden, einige 5–10 cm erhöht, über die Fläche verteilt,
   **festkleben**.
2. `kalibrieren.py` (▶, Argumente wie robotik: `sim`/`real`/IP). Roboter in die Fotoposition →
   **Leertaste** = Foto. Mind. 3 Marker mit Tiefe nötig, besser 5–6.
3. Für jeden gelb markierten Marker die Spitze auf die **Pfeil-Ecke** fahren → **Enter**
   (`s` = überspringen, `u` = zurück, `f` = fertig ab 3 Punkten).
4. Restfehler prüfen (RMS < 2 mm gut, < 4 mm brauchbar) → **Enter** speichert
   `daten/kalibrierung.json` (inkl. Gelenkwinkel der Fotopose), `r` = neu.
5. Prüfen: Roboter zurück in die Fotoposition → **Leertaste** (neues Foto). Dann die Spitze auf eine
   beliebige Markerecke fahren → **`t`** zeigt die Abweichung in mm. Am ehrlichsten sind Ecken **ohne Pfeil**
   (magenta), die wurden nicht zum Kalibrieren benutzt. Klick ins Bild = Base-Koordinaten des Punkts.
   Später erneut: `python kalibrieren.py --pruefen`.

Gleicht automatisch einen kleinen Maßstabsfehler der Kameratiefe aus (typisch ~1 %), wenn das den Fehler
deutlich senkt. Gespeicherte Punkte neu auswerten ohne neu anzutippen: `python kalibrieren.py --neu-rechnen`.

Ohne ur_rtde-Verbindung (oder mit `--manuell`): TCP-Position am Pendant ablesen (Koordinatensystem
**Base**) und in der Konsole eingeben. Dann die Fotopose unbedingt fest speichern.

Neu kalibrieren, wenn die Kamerahalterung bewegt oder die Fotopose geändert wurde.

```python
from kalibrieren import Kalibrierung
k = Kalibrierung.laden()
k.pruefe_fotopose(gelenke_grad)     # Fehler, wenn der Roboter nicht in der Fotopose steht
p_base = k.punkt(teil.pos_mm)       # mm in Roboterbasis
R_base = k.rotation(teil.R)
```

Noch offen (später): Griffpose aus Teilelage, Freiraum für die Greiferbacken prüfen.

## Wenn es hakt

| Problem | Lösung |
|---|---|
| Tiefe hat Löcher auf den Teilen | Licht diffuser, kein Sonnenlicht; `PRESET = "Default"` probieren; Abstand ändern |
| Viele Teile „keine Tiefe“ | Kamera zu nah (< 28 cm) oder Teil am Bildrand |
| Erkennt schlecht | mehr gelabelte Bilder, vor allem von den schwierigen Lagen; nachtrainieren |
| `RealSense lässt sich nicht starten` | USB-3-Port? RealSense Viewer offen? Kabel neu stecken |
