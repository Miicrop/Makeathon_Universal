# Anleitung Robotersteuerung

Alle Skripte startest du in VS Code mit dem **▶-Button** oben rechts (Datei offen → ▶).
Ein Terminal brauchst du nicht.

## Welcher Weg passt zum Team?

| Roboter programmiert …     | Vision/Sensorik …  | Was du nutzt                                                        |
|----------------------------|--------------------|----------------------------------------------------------------------|
| in **Python**              | in Python          | `Robot` + Vision-Funktion direkt im selben Programm (Abschnitt 4)    |
| **am Pendant** (PolyScope) | in Python          | `PolyScopeBridge` liefert Ergebnisse an das Pendant-Programm (Abschnitt 6) |
| in Python                  | Sensoren am Roboter | Roboter-I/Os (Abschnitt 5)                                          |

---

## 1. Sim oder echter Roboter

In **`config.py`** eine Zeile ändern:
```python
TARGET = "sim"     # Simulation
TARGET = "real"    # echter Roboter
```
Das gilt für alle Programme. Die Teach-GUI hat zusätzlich ein eigenes Auswahlfeld.

**Simulation starten:** URSim-VM in VirtualBox starten (oder `VBoxManage startvm <VM-Name>`),
darin das UR5-Simulationsprogramm starten und in PolyScope den Roboter einschalten
(unten links → EIN → START). Bis PolyScope bereit ist, dauert es ca. 3 Minuten.
Die VM muss die Ports 29999 und 30001–30004 auf `127.0.0.1` weiterleiten (NAT-Portweiterleitung).

**Echter Roboter:**
1. Am Pendant die IP nachsehen (Einstellungen → System → Netzwerk).
2. Diese IP in `config.py` bei `IP_REAL` eintragen.
3. Laptop per LAN-Kabel mit dem Roboter verbinden. Der Laptop braucht eine IP im selben Netz
   (z. B. Roboter `192.168.0.100` → Laptop `192.168.0.10`).
4. PolyScope auf **Remote Control** stellen (oben rechts).
5. Testen: `tests/verbindungstest.py` mit ▶ starten. Am echten Roboter liest der Test nur und bewegt nichts.

---

## 2. Greifer einstellen

In `config.py` bei `GRIPPER` eintragen:

| Wert        | Wann                                                           |
|-------------|----------------------------------------------------------------|
| `"dummy"`   | Simulation, kein Greifer                                       |
| `"robotiq"` | Robotiq-Greifer (das Robotiq-URCap muss installiert sein)      |
| `"io"`      | Magnetgreifer, Pneumatik, Zimmer über digitale Ausgänge        |

Bei `"io"` darunter in `IO_GRIPPER` den Ausgang (`pin`) eintragen und angeben, ob es ein Tool-Ausgang ist.

---

## 3. Posen einlernen mit der Teach-GUI

`teach.py` öffnen → ▶. Dann **Verbinden** klicken.

```
┌ Ziel / Verbinden / Status ─────────────────────────── [STOP] ┐
│ Aktuelle Position (live)      │ Posen-Liste                  │
│ Joggen: X/Y/Z ±, Gelenke ±    │   Move J / Move L / Löschen  │
│ Freedrive, Greifer, Speed     │   Name + "Aktuelle speichern"│
│                               │ Gelenke bearbeiten           │
├ Log ─────────────────────────────────────────────────────────┤
```

**Neue Pose anlegen:**
1. Arm hinbewegen: mit den Jog-Buttons (Schrittweite oben wählen), mit **Freedrive** von Hand
   oder am Pendant.
2. Bei **Name** einen Namen eintragen, z. B. `above_part`.
3. **Aktuelle Position speichern** klicken.

**Pose auf schöne Werte bringen:**
1. Pose in der Liste anklicken. Rechts erscheinen ihre Gelenkwinkel.
2. **Auf ganze ° runden** klicken oder die Werte selbst eintippen (z. B. Handgelenk 2 = `-90`).
3. **Speichern + anfahren** klicken. Der Roboter fährt hin und trägt `tcp` passend nach.

**Pose prüfen:** anklicken, dann **Move J** (Gelenkfahrt) oder **Move L** (gerade Linie).

**STOP** hält den Arm sofort an.

> Du kannst `poses.json` auch direkt im Editor ändern. Danach in der GUI auf **Datei neu laden**
> klicken und einmal **Move J** auf die Pose ausführen, damit `tcp` wieder stimmt.
> Die **Gelenke** sind maßgeblich, `tcp` (die Werkzeugposition) wird daraus abgeleitet.

---

## 4. Programm schreiben

1. `programme/vorlage.py` kopieren, z. B. als `programme/mein_programm.py`.
2. Schritte eintragen:

```python
with Robot() as r:
    r.move_j("home")                       # zu gespeicherter Pose (Gelenkfahrt)
    r.move_l("above_part")                 # zu gespeicherter Pose (gerade Linie)
    r.move_l("above_part", dy=22)          # 22 mm in y versetzt
    r.down(60)                             # 60 mm nach unten
    r.gripper.close()
    r.up(60)
    r.move_rel(dx=10, dy=0, dz=0)          # beliebig relativ verschieben (mm)
    r.move_joint(5, 90)                    # Gelenk 6 (Index 5) um 90° drehen
    r.move_j([0, -90, 90, -90, -90, 0])    # Gelenkwinkel direkt in Grad
    r.move_l([-300, 200, 150, 180, 0, 0])  # Position direkt: x, y, z in mm + Drehung in Grad
    r.speed(0.5)                           # ab jetzt 50 % Geschwindigkeit
    r.wait(1)                              # 1 Sekunde warten
    r.gripper.open()
    print(r.pose(), r.joints())            # aktuelle Position abfragen
```

3. Mit ▶ starten. Ob Sim oder echt, entscheidet `TARGET` in `config.py`.

**Strg+C** im Terminal stoppt den Arm sofort.

### Alle Befehle

| Befehl                         | Was passiert                                        |
|--------------------------------|-----------------------------------------------------|
| `r.move_j(ziel)`               | Gelenkfahrt zu Posenname oder 6 Gelenkwinkeln (°)   |
| `r.move_l(ziel, dx, dy, dz)`   | gerade Linie zu Posenname oder `[x,y,z,roll,pitch,yaw]`, optional versetzt (mm) |
| `r.move_rel(dx, dy, dz)`       | relativ verschieben (mm)                            |
| `r.up(mm)` / `r.down(mm)`      | hoch / runter                                       |
| `r.move_joint(index, grad)`    | ein Gelenk drehen (Index 0–5)                       |
| `r.gripper.open()` / `close()` | Greifer auf / zu                                    |
| `r.gripper.position(prozent)`  | Greifer auf 0–100 % (nur Robotiq)                   |
| `r.speed(faktor)`              | Geschwindigkeit 0.01–1.0                            |
| `r.wait(sekunden)`             | warten                                              |
| `r.freedrive(True/False)`      | Arm von Hand führen an/aus                          |
| `r.joints()` / `r.pose()`      | aktuelle Gelenke (°) / Position (mm, °)             |
| `r.show()`                     | aktuelle Position ausgeben                          |

---

## 5. Ein-/Ausgänge

### Roboter-I/Os
Für alles, was **am Roboter** angeschlossen ist (24 V): Elektromagnet, Ventil, Relais, Sensor,
Taster. Nummern wie am Pendant: Standard 0–7 (Schaltschrank), Tool 0–1 (Flansch).

```python
r.set_output(0, True)                      # Standard-Ausgang 0 an
r.set_tool_output(0, True)                 # Tool-Ausgang 0 an (z. B. Magnet am Flansch)
r.get_input(3)                             # Standard-Eingang 3 -> True/False
r.get_tool_input(0)                        # Tool-Eingang 0
r.get_analog_input(0)                      # Analogeingang 0 (V bzw. mA)
r.wait_for_input(3, True, timeout=10)      # warten, bis Sensor auslöst (False bei Timeout)
```
In der Teach-GUI zeigt der Bereich **I/O Roboter** alle Ein- und Ausgänge live an. Ausgänge
schaltest du dort per Klick. Damit lässt sich vor Ort schnell die Verkabelung prüfen.

### Kamera
Die Kamera hängt am Laptop und wird direkt in Python ausgewertet (Ordner `vision/`). Das Ergebnis
gibst du als normalen Rückgabewert ins Roboterprogramm, z. B. als Koordinaten `r.move_l([x, y, z, 180, 0, 0])`.

---

## 6. Roboter am Pendant programmieren, Vision in Python

Wenn jemand das Programm in PolyScope baut, liefert Python nur die Infos. Details und
Register-Übersicht: `polyscope/README.md`.

1. `programme/beispiel_polyscope_vision.py` mit ▶ starten. Es läuft dauerhaft und ruft bei jeder
   Anfrage `vision_auswerten()` auf. Dort kommt später die Kamera-Auswertung hin.
2. Im Pendant-Programm an der passenden Stelle `polyscope/vision_anfrage.script` einbinden.
3. Danach stehen in PolyScope `slot1` … `slot4` bereit (Werte aus `vision_auswerten()`).

> Solange das Pendant-Programm läuft, **nicht** die Teach-GUI oder ein `Robot()`-Programm
> starten. Das übernimmt den Roboter und beendet das Pendant-Programm.

---

## 7. Bin-Picking Gummiteile (Interpreter-Modus, ohne Remote)

Python steuert den Roboter über ein laufendes Pendant-Programm im **Interpreter-Modus**. Der Roboter muss
dafür **nicht** auf Remote Control. Hintergrund: `docs/superpowers/specs/2026-12-08-bin-picking-design.md`.

Skripte starten: in VS Code mit ▶ (dann gilt `config.TARGET`, für den echten Roboter auf `"real"` stellen)
oder im Terminal aus dem Projektordner, z. B. `.\.venv\Scripts\python robotik\einlernen.py real`.

> **Solange das Interpreter-Programm läuft:** nicht die Teach-GUI und kein `Robot()` benutzen, das beendet
> es. Posen nur mit `einlernen.py` speichern (liest nur). Not-Aus in Reichweite.

### Schritt 1 – Pendant-Programm anlegen (einmal)
- [x] Neues Programm am Pendant
- [x] Knoten **„Gripper Activate“** (Robotiq-URCap) einfügen, damit sind die Greiferbefehle bekannt
- [x] Darunter ein **Script-Knoten** (Zeile) mit `interpreter_mode()`
- [x] Programm speichern und **starten**. Es bleibt stehen und wartet auf Befehle.

### Schritt 2 – Verbindung testen
- [x] `robotik/tests/interpretertest.py real` starten
- [x] Erwartet: Position wird angezeigt, 20 mm hoch und zurück, Greifer auf/zu, „TEST ERFOLGREICH“
- [x] Die Zeile **„Nenn-Kinematik vs. Controller: … mm“** notieren. Über ~2 mm weicht die
      Roboter-Kalibrierung von den Nennmaßen ab, dann den Träger unbedingt wie in Schritt 4 einlernen
      (mit gleichem TCP am Pendant).
      Nenn-Kinematik vs. Controller: 0.95 mm
- Wenn es hakt: läuft das Pendant-Programm? Dienst „Interpreter“ am Pendant freigegeben?

### Schritt 3 – TCP festlegen (Backenmitte)
Der TCP muss **mittig zwischen den Backen** liegen, also dort, wo die Balgachse nach dem Schließen sitzt.
Dort ist nichts zum Antippen, deshalb **messen statt 4-Punkt-Methode**.
- [x] **x = 0, y = 0** (symmetrische Backen)
- [x] **z** = Hand-E vom Flansch bis zur Fingerauflage (Datenblatt) + Backen bis zur Mitte des Bogens (CAD).
      2–3 mm Fehler sind unkritisch, die Backen zentrieren den Balg selbst.
      Gemessen: Backenunterseite auf den Kistenboden (Höhe aus der Kalibrierung) → Flansch bis Unterseite
      278,8 mm, Backenmitte 14,5 mm darüber → **z = 264,3 mm**
- [x] **Schließrichtung prüfen:** Am Pendant im **Werkzeug**-Koordinatensystem joggen (TCP mit
      Drehung 0 aktiv). Bewegt sich der Greifer bei **+Y/−Y** in die Richtung, in der die Backen zufahren?
  - ja → Drehung `0, 0, 0`
  - nein, die Backen fahren entlang **X** zu → Drehung `rz = 90°`, also Rotationsvektor `0, 0, 1.5708`
  - Schwer zu sehen (z. B. Roboter schräg montiert)? `robotik/tests/schliessrichtung.py real` misst es
    über zwei Punkte entlang der Schließrichtung. Die Schräglage ist egal, gerechnet wird zum Flansch.
  - **Ergebnis: rz = 90°** (gemessen −0,9° zur Flansch-X-Achse), am Pendant mit Werkzeug-Y bestätigt
- [x] In `robotik/config.py` eintragen: `GREIFER_TCP = [0, 0, 301, 0, 0, 1.570796]`
      (mm + Rotationsvektor in **rad**). Ohne Eintrag startet das Programm am echten Roboter nicht.
- [x] **Denselben TCP am Pendant** anlegen und aktiv schalten (wichtig für Schritt 4)
- [ ] Kurztest am Pendant: um den TCP drehen (Werkzeug-RX/RY/RZ joggen). Die Backenmitte muss auf der
      Stelle bleiben.

### Schritt 4 – Posen einlernen
`robotik/einlernen.py` starten, Roboter **am Pendant** hinjoggen, im Terminal den Namen eingeben. Die drei
Posen in `poses.json` sind Platzhalter aus der Simulation (`"sim": true`) und werden am echten Roboter
abgelehnt, bis sie hier neu gespeichert sind.
- [ ] **`ueber_kiste`**: sicher über der Kiste, Werkzeug **senkrecht nach unten**, etwa 10–15 cm über dem
      Kistenrand. Von hier fährt der Roboter zu jedem Griff hinunter.
- [ ] **`ueber_traeger`**: sicher über dem Warenträger, Werkzeug **senkrecht nach unten**, etwa 15–20 cm
      über der Dornspitze. Hier wird das Teil in der Luft um 90° gekippt, also genug Platz rundherum lassen.
- [ ] **`traeger_griff`** (Endlage: Roboter hält ein fertig aufgestecktes Teil):
  1. Ein Teil von Hand **ganz** auf den Träger stecken
  2. Greifer auf, Werkzeug **waagerecht** hinjoggen
  3. Backen **mittig um den Balg**, **35 mm** über dem Fuß (Backenmitte, `GRIFF_ABSTAND_FUSS_MM`)
  4. Die **Nase zeigt vom Greifer weg** (liegt auf der dem Roboter abgewandten Seite)
  5. Greifer zu (am Pendant), dann `traeger_griff` speichern
- [ ] Nach jedem Speichern auf die Warnung achten: „Controller-TCP weicht … mm ab“ → am Pendant ist ein
      anderer TCP aktiv als in `config.py`. Angleichen und neu speichern.
- Die Fotopose wird nicht eingelernt, sie kommt aus der Kalibrierung (`vision/daten/kalibrierung.json`).

### Schritt 5 – Parameter anpassen (`robotik/config.py`, Abschnitt Bin-Picking)
| Parameter | Bedeutung | Vorschlag |
|---|---|---|
| `GRIFF_ABSTAND_FUSS_MM` | Griffstelle auf der Achse, Abstand vom Fuß (wie beim Einlernen) | 35 |
| `OEFFNUNG_MM`, `BACKE_BREITE_MM`, `BACKE_DICKE_MM` | Backenmaße für die Freiraumprüfung | 46 / 18 / 60 (Backen 60 und 52 mm, die dickere gilt für beide Seiten) |
| `DORN_HUB_MM` | Weg beim Aufstecken (Start so weit über der Endlage) | Dornhöhe + 10 |
| `ANFAHRT_MM` | so weit über dem Griff wird angefahren | 80 |
| `TRAEGER_ANFAHRT_SEKTOR` | erlaubte Richtungen am Träger (Grad, Base), z. B. Seite zum Gestell sperren | (-180, 180) = alle |
| `SPEED_REAL` | Geschwindigkeit am echten Roboter | 0.25 |

### Schritt 6 – Trockenlauf (fährt nur in die Fotopose)
- [ ] `robotik/programme/bin_picking_programm.py real --trocken`
- [ ] In der Vorschau prüfen:
  - gelbes Kreuz auf dem Balg nahe am Fuß
  - **cyan Pfeil entlang der Teilachse** (quer dazu → TCP-Drehung aus Schritt 3 falsch)
  - grüne Backen-Rechtecke links und rechts neben dem Teil, nicht auf ihm
  - im Terminal: Griffposition plausibel (z knapp über dem Kistenboden)

### Schritt 7 – Erster echter Lauf
- [ ] `... real --schritt`: fragt vor **jeder** Fahrt (Enter = ja, n/q = Ende), 25 % Geschwindigkeit
- [ ] Hand am Not-Aus, besonders bei „runter zum Griff“ und „aufstecken“
- [ ] Sitzt das Teil nicht richtig auf dem Dorn: `traeger_griff` neu einlernen bzw. `DORN_HUB_MM` anpassen

### Schritt 8 – Normalbetrieb
- [ ] `... real`: eine Bestätigung pro Zyklus (Enter = fahren, n = nächstes Teil, q = Ende)
- [ ] Nichts greifbar → Kiste schütteln, Enter = neues Foto

Ohne Kamera/Modell testen: `--labels` nimmt die gelabelten Aufnahmen als „Erkennung“, z. B. mit `sim`.

### Meldungen
| Meldung | Bedeutung / was tun |
|---|---|
| `GREIFER_TCP fehlt` | Schritt 3 |
| `Posen … stammen aus der Simulation` / `Posen fehlen` | Schritt 4 |
| `nicht in der Fotopose` | Roboter steht nicht exakt in der kalibrierten Fotopose, Foto wird nicht ausgewertet |
| `Backe links/rechts blockiert` | Neben dem Teil liegt etwas höher als der Boden, wo die Backe hin muss |
| `Lage stehend / kopfueber`, `Neigung …` | Nur liegende Teile werden gegriffen |
| `Nase nicht sichtbar` | Drehung des Teils unbekannt, kann nicht richtig aufgesteckt werden |
| `keine IK`, `Handgelenk …`, `Gelenksprung …` | Pose nicht sauber erreichbar; andere Griffrichtung bzw. anderes Teil wird versucht |
| `Anfahrt … außerhalb Sektor` | Der Greifer käme am Träger von einer gesperrten Seite |
| `Schutzstopp` / `Programm am Pendant läuft nicht` | Am Pendant quittieren, Interpreter-Programm neu starten, Python neu starten |
| `Interpreter lehnt ab` / `Verbindung geschlossen` | Pendant-Programm läuft nicht mehr → neu starten |

## move_j oder move_l?

- **`move_j`** dreht alle Gelenke gleichzeitig zum Ziel. Das ist schnell und sicher, aber die Bahn
  ist kurvig. Gut für große Wege, z. B. zu `home`.
- **`move_l`** fährt das Werkzeug auf einer geraden Linie. Gut für die letzten Zentimeter, z. B.
  über dem Teil, beim Runterfahren oder beim Einsetzen.

---

## Wenn etwas nicht klappt

| Problem                                        | Lösung                                                                 |
|------------------------------------------------|------------------------------------------------------------------------|
| `Timeout connecting to UR dashboard server`    | Die Sim läuft noch nicht bzw. ist noch nicht fertig hochgefahren, oder die IP ist falsch, oder das LAN-Kabel fehlt. |
| `Ziel nicht erreicht` / `Befehl abgelehnt`     | Wurde parallel am Pendant gefahren oder gestoppt? Schutzstopp am Pendant quittieren. |
| `Pose hat nur Gelenke, move_l braucht 'tcp'`   | In der GUI die Pose einmal mit **Move J** anfahren.                    |
| `WARNUNG: tcp ... passt nicht zu den Gelenken` | In der GUI die Pose einmal mit **Move J** anfahren.                    |
| `Pose nicht erreichbar`                        | Die Position liegt außerhalb der Reichweite des Arms.                  |
| Echter Roboter reagiert nicht auf Befehle      | PolyScope steht nicht auf **Remote Control**.                          |
| GUI: „Roboter ist beschäftigt"                 | Die vorige Fahrt läuft noch. Warten oder STOP drücken.                 |
| Pendant-Programm hängt bei der Vision-Anfrage  | Läuft `beispiel_polyscope_vision.py` auf dem Laptop?                   |

**Nicht am Pendant fahren, während ein Skript oder die GUI fährt.** Das beendet das Steuerskript.
