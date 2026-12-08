# Bin-Picking der Gummiteile – Entwurf

Stand: 2026-12-08 abends, für Tag 2 des Makeathons.

## Worum es geht

Der UR soll per Programm ein Gummiteil (Faltenbalg mit Flansch und Nase) aus der blauen Kiste greifen und
es mit der großen Öffnung nach unten auf einen fest platzierten Warenträger stülpen. Der Träger ist das
Negativ der Innenseite und hat unten dieselbe Nasen-Orientierung wie das Teil. Das Teil muss also richtig
gedreht ankommen. Es ist eine **Demo**: Es reicht, pro Durchgang **ein** gut greifbares Teil zu finden.
Ein Teil, das nicht passt, wird übersprungen. In der Kiste liegen 5–10 Teile.

## Ziele

- Ein Zyklus läuft auf Knopfdruck: Fotopose → Foto → bestes greifbares liegendes Teil → greifen →
  auf den Träger stülpen → zurück in die Fotopose.
- Steuerung über ein **Pendant-Programm im Interpreter-Modus**: Der Roboter muss dafür nicht in den
  Remote-Modus. Das Programm wird gestartet, Python schickt die Befehle.
- Vor Ort schnell anpassbar: Backen, TCP, Griffabstand und Träger kommen erst morgen. Alles, was davon
  abhängt, ist ein Parameter in der Konfiguration oder eine eingelernte Pose.
- Sicher am echten Roboter: Vor jeder Fahrt zeigt das Programm an, was es vorhat, und fährt erst nach
  Bestätigung. Langsam am Anfang.

## Nicht-Ziele

- Stehende, kopfüber oder schräg liegende Teile greifen (vielleicht später stehend, siehe Ausblick).
- Kiste leer räumen. Teile umgreifen oder umsortieren, wenn nichts greifbar ist.
- Kraftgeregeltes Aufstecken. Es wird positionsgeregelt in **einer** Bewegung über den Dorn gezogen.
- Kollisionsplanung mit einem 3D-Modell der Zelle. Freiraum wird über Zonen, Höhen und Tiefenbild
  abgesichert.

## Anti-Ziele (wäre ein Fehlschlag, auch wenn es technisch läuft)

- Der Roboter fährt ohne Vorschau und Bestätigung auf eine berechnete Pose.
- Das Handgelenk verdreht sich auf dem Weg zum Träger oder schlägt ans Kabel bzw. an die Gelenkgrenze.
- Das Programm braucht zum Betrieb den Remote-Modus oder die Teach-GUI mit `ur_rtde`-Steuerung.
  Beides würde das Interpreter-Programm beenden.

## Rahmen (was schon steht)

- **Vision** `vision/erkennen.py`: `Vision.finde_teile()` liefert die Teile sortiert (greifbare zuerst)
  mit `lage`, `pos_mm`, `R` (Spalten: Achse Kopf→Fuß, Richtung zur Nase, Kreuzprodukt), `kopf_mm`,
  `fuss_mm` und `neigung`, alles im Kamerasystem. Das trainierte Modell (`modelle/teile_pose.pt`)
  entsteht parallel in einem anderen Chat.
- **Kalibrierung** `vision/kalibrieren.py`: `Kalibrierung.laden()`, `punkt()`, `rotation()` und
  `pruefe_fotopose()`. Gilt nur in der Fotopose. Deren Gelenkwinkel stehen in `daten/kalibrierung.json`.
  RMS 1,5 mm.
- **Kamera am Flansch** (eye-in-hand) → jedes Foto aus genau der Fotopose.
- **Robotik** `robotik/ur/`: `Robot` mit `move_j`/`move_l` über `RTDEControlInterface` (braucht
  Remote-Modus). Am echten Roboter mit PolyScope X getestet: 20 mm hoch und zurück hat funktioniert.
- **Greifer**: Robotiq Hand-E (Hub 50 mm, also bis 25 mm pro Backe). Unter PolyScope X nur über das
  Pendant-Programm erreichbar: Ein Knoten „Gripper Activate“ macht `rq_open_and_wait()` und
  `rq_close_and_wait()` bekannt, darunter steht `interpreter_mode()`. Getestet mit
  `robotik/tests/greifertest.py`. Zwischenpositionen gehen unter URCapX nicht, nur auf und zu.
- **Teil**: Länge Kopf–Fuß ca. 63 mm, Balgradius ca. 17 mm. Der Flansch am Fuß ist größer und
  tropfenförmig (Nase).

## Ansätze

**Steuerkanal** (entschieden: Interpreter)
1. *Interpreter-Modus (gewählt)*: Am Pendant läuft ein Programm mit Greifer-Aktivierung und
   `interpreter_mode()`. Python schickt URScript-Zeilen über Port 30020 (`movej`, `movel`,
   `rq_close_and_wait()`, …) und liest den Zustand über `RTDEReceiveInterface`. Ein Kanal für Fahren und
   Greifer, kein Umschalten des Bedienmodus.
2. *`ur_rtde`-Steuerung im Remote-Modus*: bewährte `Robot`-Klasse, aber der Greifer ist darüber unter
   PolyScope X nicht erreichbar, und beides gleichzeitig geht nicht. Verworfen.
3. *Pendant-Programm fährt, Python liefert Posen über Register* (`PolyScopeBridge`): robust, aber jede
   Logikänderung muss ans Pendant und die Fehlersuche ist langsam. Verworfen.

**Griff** (entschieden: A)
- *A – nur liegende Teile, von oben quer über den Balg nahe am Fuß, dann 90° kippen (gewählt).* Bei
  5–10 Teilen liegt fast immer eins passend.
- *B – nur stehende Teile*: einfachste Bewegung, aber stehende Teile sind in der Kiste selten. Die Demo
  würde oft hängen. Verworfen für morgen.
- *C – beides*: doppelte Testzeit am echten Roboter. Verworfen für morgen.

## Entscheidungen (mit dem Team besprochen)

- Interpreter-Programm statt Remote-Modus.
- Nur liegende Teile, eins pro Zyklus reicht.
- Greifen nahe am Fuß, quer über den Balg. Aufstülpen in einer Bewegung von oben über den Dorn.
- Backen sind **symmetrisch** und zentrieren den Balg (Arbeitsannahme: zwei konkave Hälften). Die
  Teilachse läuft dadurch durch den TCP. Beide Griffrichtungen (Greifer um 180° gedreht) sind
  mechanisch gleichwertig. Ausgewählt wird nach freiem Platz am Träger und danach, dass sich nichts
  verdreht.
- TCP wird morgen vermessen. Griffabstand und Trägermaße folgen, sobald Backen und Träger da sind.

## Aufbau

### 1. Interpreter-Anbindung `robotik/ur/interpreter.py`

- Klasse `Interpreter`: Socket auf Port 30020, `senden(zeile)` gibt `ack`/`discard` zurück (wie im
  Greifertest).
- Ein `ack` heißt nur, dass die Zeile **angenommen** wurde, nicht dass sie ausgeführt ist. Bewegungen
  laufen der Reihe nach ab. Fertig ist eine Fahrt, wenn die Ist-Pose im Rahmen der Toleranz am Ziel
  angekommen ist und der Roboter steht (RTDE: TCP-Geschwindigkeit ≈ 0). Dazu gibt es eine Zeitgrenze.
- Regelmäßig `clear_interpreter()` aufrufen, z. B. einmal pro Zyklus, denn der Interpreter speichert
  alle Zeilen.
- Abbruch (Strg+C bzw. Fehler): `stopl`/`stopj` senden oder den Interpreter abbrechen, dann aufhören.
  Wie das am Pendant aussieht, prüft der Umsetzer in URSim.
- **Backend für `Robot`:** `Robot` bekommt eine zweite Steuerart (`config.STEUERUNG = "interpreter"`
  oder `"rtde"`). Die bisherige API (`move_j`, `move_l`, `move_rel`, `up`/`down`, `pose()`, `joints()`,
  `gripper.open()`/`close()`) bleibt gleich, damit bestehende Programme weiterlaufen. Nur bei
  `"interpreter"` werden kein `RTDEControlInterface` und keine Dashboard-Befehle zum Einschalten
  genutzt. Die IK-Prüfung (`getInverseKinematicsHasSolution`) gibt es dann nicht mehr über `ur_rtde`:
  Erreichbarkeit siehe Abschnitt 4.
- **Greifer** `kind = "interpreter"`: am echten Roboter `rq_open_and_wait()` / `rq_close_and_wait()`.
  In der Simulation (kein Robotiq-URCap) nur `textmsg(...)`.
- TCP: Wenn `config.GREIFER_TCP` gesetzt ist, sendet Python zu Beginn `set_tcp(p[...])`. Sonst gilt der
  am Pendant aktive TCP. So bleibt Python unabhängig davon, was am Pendant ausgewählt ist.

### 2. Einlernen ohne Remote-Modus `robotik/einlernen.py`

Die Teach-GUI steuert über `ur_rtde` und beendet damit das Interpreter-Programm. Deshalb gibt es ein
kleines Werkzeug, das **nur liest** (`RTDEReceiveInterface`): Man joggt am Pendant, gibt im Terminal
einen Namen ein, und Gelenke und TCP landen in `poses.json` (gleiches Format wie bisher).

Benötigte Posen:
- `fotopose`: steht schon in `kalibrierung.json` (Gelenke) und wird daraus genommen.
- `ueber_kiste`: sichere Zwischenpose über der Kiste, Werkzeug senkrecht nach unten.
- `ueber_traeger`: sichere Zwischenpose über dem Träger.
- `traeger_griff`: siehe Abschnitt 4 (Träger einlernen).

### 3. Griffberechnung `robotik/bin_picking/greifen.py`

Eingabe: ein `Teil` aus der Vision plus die Kalibrierung. Ausgabe: Kandidaten-Griffposen in Base.

1. Kopf und Fuß in Base umrechnen (`k.punkt`), Nase über `k.rotation(R)`. Achse `a = Fuß − Kopf`.
2. Nur Teile mit `lage == "liegend"`, `greifbar` und `neigung ≤ GRIFF_MAX_NEIGUNG` (Vorschlag 25°).
3. **Griffpunkt** auf der Achse: `g = Fuß − GRIFF_ABSTAND_FUSS_MM · â` (Parameter, Vorschlag 15 mm vom
   Fuß, morgen mit den Backen festlegen). Höhe = Achshöhe, weil die Backen den Balg mittig fassen.
   Optional `GRIFF_Z_OFFSET_MM`.
4. **Orientierung**: Werkzeug-z zeigt senkrecht nach unten. Die Schließrichtung der Backen (Werkzeug-y)
   steht waagerecht und senkrecht zur waagerecht projizierten Achse. Werkzeug-x liegt dann entlang der
   Achse. Zwei Varianten: Drehung um 0° und um 180° um die Senkrechte.
5. **Lage des Teils im Greifer** pro Variante: `T_tcp_teil = T_base_tcp⁻¹ · T_base_teil`. Das Teil-System
   ist wie in der Vision definiert: x = Kopf→Fuß, y = Richtung Nase, Ursprung im Griffpunkt. Die
   Teilachse wird dabei auf die Werkzeug-x-Achse ausgerichtet (die Backen richten das Teil beim Schließen
   gerade). Die Drehung um die Achse, also wo die Nase hinzeigt, kommt aus der Vision.
6. **Freiraum für die Backen** im Tiefenbild (Kamerasystem): links und rechts vom Griffpunkt, quer zur
   Achse, je ein Rechteck in Backengröße bei geöffnetem Greifer (`BACKE_BREITE_MM`, `BACKE_TIEFE_MM`,
   `OEFFNUNG_MM`). Weil die Backen bis zum Boden reichen, darf darin nichts deutlich höher liegen als der
   Kistenboden neben dem Teil (Toleranz als Parameter). Das deckt
   Nachbarteile und die Kistenwand ab. Gerechnet wird mit der Aufnahme, aus der das Teil stammt
   (`Vision.letzte`).

### 4. Ablage auf den Träger `robotik/bin_picking/ablegen.py`

**Träger einlernen (einmal, morgen):** Ein Teil von Hand auf den Träger stecken. Den Roboter am Pendant so
hinjoggen, dass die Backen es an der Griffstelle (`GRIFF_ABSTAND_FUSS_MM` vom Fuß) umfassen, das Werkzeug
waagerecht. Greifer schließen, dann `traeger_griff` speichern. Dazu wird notiert, in welche
Werkzeugrichtung die Nase dabei zeigt (`TRAEGER_NASE_IM_WERKZEUG`, z. B. `"+z"` = vom Flansch weg). Daraus
folgt `T_base_teil_auf_traeger = T_base_tcp(traeger_griff) · T_tcp_teil(nominal)`. Dieses Einlernen nimmt
TCP-Fehler automatisch mit.

**Ablagepose** pro Griffvariante: `T_base_tcp_ablage = T_base_teil_auf_traeger · T_tcp_teil⁻¹`, mit
`T_tcp_teil` aus dem Griff (Abschnitt 3). Davor die Anfahrpose `T_vor = Ablage + DORN_HUB_MM` senkrecht
nach oben, so dass die Fußöffnung frei über der Dornspitze steht.

**Auswahl der Variante:** Eine Variante ist erlaubt, wenn
- IK für Anfahr- und Ablagepose eine Lösung hat (siehe unten),
- die Gelenkwinkel der Lösung in erlaubten Bereichen liegen. Vor allem Handgelenk 3 soll
  `±HANDGELENK_MAX_GRAD` um den Wert in `ueber_traeger` nicht überschreiten, damit kein Kabel wickelt.
  Handgelenk 1/2 dürfen nicht durch eine Singularität klappen.
- die Anfahrrichtung des Werkzeugs (waagerecht projiziertes Werkzeug-z) in einem erlaubten Sektor um den
  Träger liegt (`TRAEGER_ANFAHRT_SEKTOR`). Die Seite zum Gestell bzw. zur Kiste lässt sich so sperren.

Von den erlaubten Varianten wird die mit der kleinsten Gelenkbewegung ab `ueber_traeger` genommen. Hat
kein Kandidat eine erlaubte Variante, kommt das nächste Teil dran.

**Erreichbarkeit ohne `ur_rtde`-Steuerung:** Im Interpreter-Modus wird `get_inverse_kin(pose, qnear)` und
`get_inverse_kin_has_solution(pose)` per URScript nicht zurückgegeben. Lösung (Entscheidung des
Umsetzers): Die IK in Python rechnen, analytische UR-Kinematik mit den DH-Parametern des Robotertyps
(UR5e o. ä., vor Ort ablesen). Ist das zu aufwendig, als Notlösung Gelenkwinkel per
`write_output_float_register` aus dem Interpreter zurückholen und über RTDE lesen. Bewegt wird immer mit
`movej` auf die vorab geprüften Gelenkwinkel (Fernfahrten) bzw. mit `movel` (kurze Wege in der Nähe des
Teils oder Trägers).

### 5. Ablauf `robotik/programme/bin_picking.py`

```
start:  Interpreter verbinden, TCP setzen, Greifer auf, Geschwindigkeit = config
loop:
  movej fotopose                       (Gelenke aus kalibrierung.json, pruefe_fotopose)
  Foto + Vision                        → Kandidaten (greifbar, liegend)
  für jeden Kandidaten: Griff (2 Varianten) + Freiraum + Ablage-Variante prüfen
  keiner passt → Meldung, Enter = neues Foto (Kiste schütteln)
  VORSCHAU: Kamerabild mit Griffpunkt, Achse, Backenrechtecken, Variante, Ablagewinkel
            Enter = fahren, n = nächster Kandidat, q = Ende
  movej ueber_kiste → movel über Griff (+ANFAHRT_MM) → movel Griff → Greifer zu
  movel hoch (+ANFAHRT_MM) → movej ueber_kiste
  movej ueber_traeger → movej Anfahrpose (Teil bereits gekippt und gedreht)
  movel runter um DORN_HUB_MM (langsam, AUFSTECK_SPEED)
  Greifer auf → movel hoch entlang der Teilachse (Backen gleiten nach oben ab) → movej ueber_traeger
  clear_interpreter()
```

- Kippen um 90° passiert bei der Fahrt `ueber_traeger → Anfahrpose` als Gelenkfahrt auf vorgeprüfte
  Winkel, frei in der Luft und mit Abstand zur Kiste.
- Modi: `--schritt` = vor **jeder** Fahrt Enter (für den ersten Lauf am echten Roboter), sonst eine
  Bestätigung pro Zyklus. `--trocken` = alles rechnen und anzeigen, nicht fahren.
- Start wie die übrigen Programme mit ▶. `sim`/`real` aus `config.TARGET`.

### 6. Testen ohne Modell und ohne echten Roboter

- **Ohne Modell:** Die gelabelten Aufnahmen aus der aktuellen Fotopose (`daten/labels/20261208_2044*`
  plus `daten/aufnahmen/…`) als „Erkennung“ einlesen: Keypoints aus der Label-Datei mit Konfidenz 1 an
  dieselbe Auswertung (`Vision._auswerten` / `_bewerten`) geben. So lassen sich Griff und Ablage heute
  schon offline und reproduzierbar prüfen.
- **Mathe-Tests:** Griffpose für ein synthetisches Teil mit bekannter Lage, `T_tcp_teil` hin und zurück,
  Variantenauswahl, Sektorprüfung.
- **URSim:** Pendant-Programm mit Stub-Funktionen (`def rq_close_and_wait(): textmsg("zu") end` usw.) und
  `interpreter_mode()`. Einen Zyklus mit gespeicherter Aufnahme fahren. Die Posen in der Sim sind andere
  als am echten Roboter: Dafür eigene Posen und eine Fake-Kalibrierung in der Sim (Umsetzer), Hauptsache
  Kanal und Ablauf laufen.
- Kurze Anleitung für morgen in `robotik/ANLEITUNG.md` bzw. `robotik/polyscope/README.md`: Pendant-
  Programm anlegen, Träger einlernen, Parameter eintragen, erster Lauf mit `--schritt`.

## Konfiguration (neu, `robotik/config.py`, Abschnitt Bin-Picking)

`STEUERUNG`, `GREIFER_TCP` (oder None), `GRIFF_ABSTAND_FUSS_MM`, `GRIFF_Z_OFFSET_MM`, `GRIFF_MAX_NEIGUNG`,
`ANFAHRT_MM`, `DORN_HUB_MM`, `AUFSTECK_SPEED`, `BACKE_BREITE_MM`, `BACKE_TIEFE_MM`, `OEFFNUNG_MM`,
`TRAEGER_NASE_IM_WERKZEUG`, `TRAEGER_ANFAHRT_SEKTOR`, `HANDGELENK_MAX_GRAD`. Alle mit Vorschlagswert und
einem Kommentar „morgen messen“.

## Dem Umsetzer überlassen

- Wie genau das Ende einer Fahrt erkannt wird (Pose plus Stillstand, oder zusätzlich die
  Interpreter-Abfragen wie `statelastexecuted`, falls vorhanden).
- IK in Python analytisch rechnen oder über Register zurückholen.
- Darstellung der Vorschau.
- Dateiaufteilung innerhalb von `robotik/bin_picking/`.

## Offene Punkte für morgen vor Ort (keine Code-Fragen)

- **Backenform (Skizze vom Team):** Bogenförmige Aufsätze auf den vorhandenen 3D-Druck-Backen, die seitlich
  bis zum Kistenboden reichen und unter der Balgmitte leicht nach innen greifen. Bedingung beim Herunterfahren:
  Die engste Stelle der Bögen (an den Spitzen unten) muss im geöffneten Zustand weiter sein als der Balg
  (ca. 34 mm + Messfehler), also Spitzenabstand geschlossen + 2 × Hub pro Backe ≥ ca. 40 mm. Nahe am Fuß
  liegt der Balg auf dem größeren Flansch auf und schwebt ein paar Millimeter über dem Boden, das gibt
  zusätzlich Platz. Die Griffhöhe (`GRIFF_Z_OFFSET_MM`) wird so gewählt, dass die Bogenspitzen knapp über dem
  Boden enden. Den Boden liefert das Tiefenbild neben dem Teil.
- Weil die Backen auch für eine andere Teilaufgabe dienen, gibt es zwei TCPs. Bin-Picking setzt seinen
  eigenen (`GREIFER_TCP`) zu Beginn per `set_tcp`.
- TCP vermessen und eintragen, Träger einlernen, `DORN_HUB_MM` am Träger abmessen.
- Robotertyp: UR5e (Annahme, morgen bestätigen). DH-Parameter als Konfiguration.

## Ausblick (nur wenn Zeit bleibt)

- Stehende Teile: Griff von oben, kein Kippen. Dieselbe Rechnung, nur andere Nominal-Lage im Greifer.
