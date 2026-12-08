# Bin-Picking Gummiteile – Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Ein Python-Programm, das über das Interpreter-Programm am Pendant ein liegendes Gummiteil aus der Kiste greift und auf den Warenträger stülpt.

**Architecture:** Neue Klasse `InterpreterRobot` (gleiche API wie `Robot`, sendet URScript an Port 30020, liest über RTDE) plus eine eigene UR5e-Kinematik in Python für die Erreichbarkeitsprüfung. Das Paket `robotik/bin_picking/` rechnet aus einem Vision-`Teil` Griff und Ablage (reine numpy-Mathe, testbar ohne Roboter). `robotik/programme/bin_picking.py` steuert den Zyklus mit Vorschau und Bestätigung.

**Tech Stack:** Python 3.11 (`.venv`), numpy, OpenCV, ur_rtde 1.6.6 (nur `RTDEReceiveInterface`), Socket auf Port 30020, pytest.

**Spec:** `docs/superpowers/specs/2026-12-08-bin-picking-design.md`

## Global Constraints

- Kommentare, Ausgaben und Fehlermeldungen auf **Deutsch**. Bezeichner wie im bestehenden Code (Robotik-API englisch: `move_j`, `move_l`; neue Module deutsch).
- `poses.json` und `config.py`: **mm und Grad**. Intern rechnen die neuen Module mit 4×4-Matrizen in **mm**. URScript bekommt m und rad.
- `ur_rtde getForwardKinematics(q)` **nie** verwenden (falsch mit PolyScope 5.25). FK kommt aus `ur/kinematik.py`.
- Der Bin-Picking-Pfad nutzt **kein** `RTDEControlInterface`, keinen Dashboard-Power-On und keinen Remote-Modus. Nur `RTDEReceiveInterface` und Port 30020.
- Jede Roboterfahrt im Bin-Picking-Programm erst nach Vorschau und Bestätigung (pro Zyklus, mit `--schritt` pro Fahrt).
- Roboter: **UR5e** (DH-Parameter in `config.py`, morgen bestätigen).
- Commits **ohne** Claude als Co-Autor.
- Tests: `.\.venv\Scripts\python -m pytest robotik/tests_unit -q` (aus dem Projektordner).

## Plan-Entscheidungen (Abweichungen vom Spec, bewusst)

- `Robot` bleibt unverändert. Statt einer zweiten Steuerart in `Robot` gibt es `InterpreterRobot` mit derselben API und die Fabrik `ur.verbinden()`, die nach `config.STEUERUNG` wählt. Das schützt den getesteten Remote-Pfad.
- `GRIFF_Z_OFFSET_MM` entfällt. Die symmetrischen Backen ziehen den Balg beim Schließen auf die TCP-Mitte. Darum ist `T_tcp_teil` eine reine Drehung (Teilachse durch den TCP), und der TCP wird auf die Backenmitte vermessen.
- `GREIFER_TCP` ist **Pflicht** (Vorschlag Nullen, „morgen messen“). Die IK braucht ihn, und Python setzt ihn immer per `set_tcp`.
- Eingelernte Posen werden über die **Gelenke** und die eigene FK in Matrizen umgerechnet, nicht über den am Pendant aktiven TCP. So spielt es keine Rolle, welcher TCP beim Joggen aktiv war.
- In der Sim startet Python das Interpreter-Programm selbst (Skript an Port 30002 mit Greifer-Stubs). Am echten Roboter kommt es vom Pendant.

## Review Focus

1. **Interpreter antwortet `discard` oder die Verbindung bricht mitten im Zyklus ab** → sofort mit klarer Meldung stoppen, keine weitere Fahrt senden. (Test in Task 3)
2. **Kein Teil oder keine Variante erlaubt** → Meldung mit Gründen, keine Fahrt, Enter = neues Foto. (Test in Task 7)
3. **Fahrt in die Fotopose nicht vollständig** → `pruefe_fotopose` schlägt an, das Foto wird nicht ausgewertet. (Test in Task 8)
4. **Handgelenk 3 nahe ±360°**: Die IK-Lösung muss die zu `q_nah` nächste sein (2π-Vielfache), nicht stur auf [−π, π] gefaltet, sonst dreht der Roboter eine volle Runde. (Test in Task 2)
5. **Nase nicht sichtbar** (`kp[2]`-Konfidenz unter `KP_SICHTBAR`, dann ist R um die Achse geraten) → Teil ist für die Ablage ungeeignet. (Test in Task 6)

---

### Task 1: Testumgebung + Posen-Geometrie

**Files:**
- Modify: `requirements.txt` (Zeile `pytest` ergänzen)
- Create: `robotik/tests_unit/conftest.py` (fügt `robotik/` und `vision/` in `sys.path` ein)
- Create: `robotik/bin_picking/__init__.py` (leer, Docstring)
- Create: `robotik/bin_picking/geometrie.py`
- Test: `robotik/tests_unit/test_geometrie.py`

**Interfaces:**
- Produces:
  - `pose_zu_matrix(pose: Sequence[float]) -> np.ndarray`: `[x, y, z mm, rx, ry, rz rad (Rotationsvektor)]` → 4×4 (mm)
  - `matrix_zu_pose(T: np.ndarray) -> list[float]`: Umkehrung
  - `urscript_pose(T: np.ndarray) -> str`: `"p[x_m, y_m, z_m, rx, ry, rz]"`, 6 Nachkommastellen
  - `urscript_gelenke(q_rad: Sequence[float]) -> str`: `"[q0, …, q5]"`, 6 Nachkommastellen
  - `rahmen(x, y, z, ursprung) -> np.ndarray`: 4×4 aus drei Achsvektoren (Spalten) und Ursprung
  - `einheit(v) -> np.ndarray` (wirft `ValueError` bei Länge ≈ 0)

- [ ] **Step 1:** `pytest` installieren (`.\.venv\Scripts\python -m pip install pytest`), in `requirements.txt` eintragen, `conftest.py` anlegen.
- [ ] **Step 2: Failing tests**

```python
def test_pose_rundreise():
    p = [100.0, -200.0, 300.0, 0.1, -2.0, 0.5]
    assert np.allclose(matrix_zu_pose(pose_zu_matrix(p)), p, atol=1e-9)

def test_pose_180_grad():
    T = pose_zu_matrix([0, 0, 0, np.pi, 0, 0])
    assert np.allclose(T[:3, :3], np.diag([1, -1, -1]), atol=1e-9)
    assert np.allclose(pose_zu_matrix(matrix_zu_pose(T)), T, atol=1e-9)

def test_urscript_pose_in_metern():
    T = pose_zu_matrix([100, -200, 300, 0, 0, 0])
    assert urscript_pose(T) == "p[0.100000, -0.200000, 0.300000, 0.000000, 0.000000, 0.000000]"
```

- [ ] **Step 3:** Ausführen, FAIL (Import-Fehler).
- [ ] **Step 4:** Implementieren. Rotationsvektor ↔ Matrix mit `cv2.Rodrigues`. Bei 180° den Vektor eindeutig machen, so dass die Rundreise klappt.
- [ ] **Step 5:** Ausführen, PASS.
- [ ] **Step 6:** Commit `"Bin-Picking: Testumgebung und Posen-Geometrie"`.

---

### Task 2: UR5e-Kinematik (FK/IK)

**Files:**
- Create: `robotik/ur/kinematik.py`
- Modify: `robotik/config.py` (neuer Abschnitt `# --- Bin-Picking ---`, hier zunächst `ROBOTER_DH`)
- Test: `robotik/tests_unit/test_kinematik.py`

**Interfaces:**
- Consumes: `geometrie.pose_zu_matrix`
- Produces:
  - `config.ROBOTER_DH = {"d1": 162.5, "a2": -425.0, "a3": -392.2, "d4": 133.3, "d5": 99.7, "d6": 99.6}` (UR5e, mm)
  - `fk(q_rad: Sequence[float], tcp: np.ndarray | None = None, dh: dict | None = None) -> np.ndarray`: 4×4 Base→TCP (mm). `tcp` = 4×4 Flansch→TCP, Standard Einheit.
  - `ik(T_base_tcp: np.ndarray, tcp=None, dh=None) -> list[np.ndarray]`: alle (bis 8) Lösungen in rad, in [−π, π]
  - `ik_naechste(T_base_tcp, q_nah: Sequence[float], tcp=None, dh=None, grenze_rad=2*np.pi) -> np.ndarray | None`: die Lösung mit der kleinsten max. Gelenkabweichung zu `q_nah`. Dabei wird jedes Gelenk um Vielfache von 2π verschoben, damit es möglichst nah an `q_nah` liegt, ohne ±`grenze_rad` zu verlassen. `None`, wenn es keine Lösung gibt.

- [ ] **Step 1: Failing tests**

```python
HOME = np.radians([0, -90, 90, -90, -90, 0])

def test_fk_home_wie_ursim():          # Wert aus poses.json (URSim UR5e)
    T = fk(HOME)
    assert np.allclose(T[:3, 3], [-491.8, -133.3, 487.8], atol=0.5)

def test_ik_findet_zufallsgelenke():
    rng = np.random.default_rng(1)
    for _ in range(50):
        q = rng.uniform(-np.pi, np.pi, 6)
        loes = ik(fk(q))
        assert any(np.allclose(np.angle(np.exp(1j*(l - q))), 0, atol=1e-6) for l in loes)

def test_ik_mit_tcp():
    tcp = pose_zu_matrix([0, 0, 150, 0, 0, 0])
    q = np.radians([10, -80, 100, -110, -90, 30])
    assert np.allclose(fk(ik_naechste(fk(q, tcp), q, tcp), tcp), fk(q, tcp), atol=1e-6)

def test_ik_naechste_handgelenk_ueber_180():   # Review Focus 4
    q = np.radians([10, -80, 100, -110, -90, 270])
    l = ik_naechste(fk(q), q)
    assert abs(l[5] - q[5]) < 1e-6         # nicht -90° (eine volle Drehung daneben)

def test_ik_unerreichbar():
    assert ik_naechste(pose_zu_matrix([2000, 0, 0, 0, 0, 0]), HOME) is None
```

- [ ] **Step 2:** Ausführen, FAIL.
- [ ] **Step 3:** Implementieren: die bekannte analytische UR-IK (Standard-DH, wie in der UR-Literatur und z. B. `ur_kinematics`). Singuläre Fälle (Handgelenk 2 ≈ 0) bekommen eine definierte Lösung (q6 = q_nah[5]).
- [ ] **Step 4:** Ausführen, PASS.
- [ ] **Step 5:** Commit `"Bin-Picking: UR5e-Kinematik"`.

---

### Task 3: Interpreter-Steuerung (`InterpreterRobot`, Greifer, Sim-Start)

**Files:**
- Create: `robotik/ur/interpreter.py`
- Modify: `robotik/ur/gripper.py` (Klasse `InterpreterGripper`)
- Modify: `robotik/ur/__init__.py` (Export `InterpreterRobot`, `verbinden`)
- Modify: `robotik/config.py` (`STEUERUNG = "interpreter"`, `GREIFER_TCP = [0, 0, 0, 0, 0, 0]  # mm + Rotationsvektor rad – morgen messen`, `INTERPRETER_TIMEOUT_S = 60`)
- Create: `robotik/tests/interpretertest.py` (Handtest für Sim/echt, Stil wie `greifertest.py`)
- Test: `robotik/tests_unit/test_interpreter.py`

**Interfaces:**
- Consumes: `geometrie.*`, `kinematik.fk`, `poses.*`, `resolve_ip`
- Produces:
  - `class InterpreterFehler(RuntimeError)`
  - `class Interpreter(ip: str, port: int = 30020, timeout: float = 10)`: `senden(zeile: str, timeout: float = 30) -> str` (gibt die `ack`-Zeile zurück; bei `discard` oder geschlossener Verbindung `InterpreterFehler`), `schliessen()`
  - `sim_interpreter_starten(ip: str) -> None`: schickt an Port 30002 ein Programm mit `def rq_open_and_wait(): textmsg("Greifer auf") end`, `def rq_close_and_wait(): textmsg("Greifer zu") end` und `interpreter_mode()`. Wartet, bis Port 30020 antwortet (max. 10 s).
  - `class InterpreterGripper(Gripper)`: `__init__(senden: Callable[[str], str])`, `open()` → `senden("rq_open_and_wait()")`, `close()` → `senden("rq_close_and_wait()")`. Wartet über das `ack` hinaus nicht. Der Roboter schließt erst und arbeitet danach die nächste Zeile ab. Deshalb wartet `InterpreterRobot.greifer_auf/zu()` mit `sync()` + Fahrt-fertig-Logik (siehe unten).
  - `class InterpreterRobot(target=None, interpreter=None, rr=None)`: dieselben Methoden wie `Robot`: `joints()`, `pose()`, `show()`, `speed(f)`, `move_j(target)`, `move_l(target, dx=0, dy=0, dz=0)`, `move_rel`, `up`, `down`, `wait`, `stop()`, `__enter__/__exit__`, `gripper`. Dazu:
    - `move_j_rad(q: Sequence[float], speed: float | None = None) -> None`
    - `move_l_matrix(T: np.ndarray, speed: float | None = None) -> None` (mm/s-Faktor wie `speed_factor`)
    - `T_tcp() -> np.ndarray` (4×4 mm aus `fk(getActualQ(), tcp)`)
    - `tcp: np.ndarray` (aus `config.GREIFER_TCP`, wird beim Verbinden per `set_tcp(p[...])` gesendet)
    - `greifer_auf()`, `greifer_zu()`: Greiferbefehl + Warten (`sync()` senden und dann auf Stillstand prüfen, max. 5 s)
    - `aufraeumen()`: `clear_interpreter()`
    - `abbrechen()`: sendet `abort`, danach keine weiteren Befehle mehr. Ob `abort` die laufende Bewegung stoppt, in URSim prüfen. Sonst `stopj(2.0)` über eine zweite Verbindung und im Code dokumentieren.
  - Fahrt fertig: bis `INTERPRETER_TIMEOUT_S` alle 20 ms prüfen, ob die Gelenke innerhalb `TOLERANCE_DEG` (bei `move_j`) bzw. die Position innerhalb `TOLERANCE_MM` (bei `move_l`) am Ziel sind **und** `norm(getActualTCPSpeed()[:3]) < 0.001`. Bei Zeitüberschreitung `InterpreterFehler` mit Ist/Soll. Bei `KeyboardInterrupt` oder `stop()` erst `abbrechen()`, dann weiterwerfen bzw. `StopRequested`.
  - Geschwindigkeiten aus `config.JOINT_SPEED/ACCEL`, `LINEAR_SPEED/ACCEL` × `speed_factor` (Sim `SPEED_SIM`, echt `SPEED_REAL`). URScript: `movej(<gelenke>, a=…, v=…)`, `movel(<pose>, a=…, v=…)`.
  - `verbinden(target=None)`: `InterpreterRobot` bei `config.STEUERUNG == "interpreter"`, sonst `Robot`. In der Sim ruft `InterpreterRobot` vorher `sim_interpreter_starten`, wenn 30020 nicht antwortet.

- [ ] **Step 1: Failing tests** (Fake-Server in einem Thread, `FakeRR` mit einstellbarem `getActualQ`/`getActualTCPSpeed`)

```python
def test_senden_ack(fake_server):            # Server antwortet "ack: 1: textmsg(...)"
    it = Interpreter("127.0.0.1", port=fake_server.port)
    assert it.senden('textmsg("x")').startswith("ack")

def test_senden_discard_wirft(fake_server):  # Review Focus 1
    fake_server.antwort = "discard: Compile error"
    with pytest.raises(InterpreterFehler):
        Interpreter("127.0.0.1", port=fake_server.port).senden("quatsch()")

def test_verbindung_weg_wirft(fake_server):
    it = Interpreter("127.0.0.1", port=fake_server.port)
    fake_server.schliessen()
    with pytest.raises(InterpreterFehler):
        it.senden("sync()")

def test_move_j_sendet_movej_und_wartet():
    it, rr = FakeInterpreter(), FakeRR(q=HOME_RAD)      # rr springt nach dem 3. Abruf ans Ziel
    r = InterpreterRobot(interpreter=it, rr=rr)
    r.move_j_rad(ZIEL_RAD)
    assert it.gesendet[-1].startswith("movej([") and "a=" in it.gesendet[-1]
    assert rr.abrufe >= 3

def test_move_timeout_bricht_ab(monkeypatch):
    monkeypatch.setattr(config, "INTERPRETER_TIMEOUT_S", 0.1)
    it, rr = FakeInterpreter(), FakeRR(q=HOME_RAD, bewegt_sich=False)
    with pytest.raises(InterpreterFehler):
        InterpreterRobot(interpreter=it, rr=rr).move_j_rad(ZIEL_RAD)
    assert "abort" in it.gesendet

def test_tcp_wird_gesetzt():
    it = FakeInterpreter()
    InterpreterRobot(interpreter=it, rr=FakeRR(q=HOME_RAD))
    assert any(z.startswith("set_tcp(p[") for z in it.gesendet)
```

- [ ] **Step 2:** Ausführen, FAIL.
- [ ] **Step 3:** Implementieren (Signaturen oben). `Interpreter.senden` liest zeilenweise wie `greifertest.Interpreter`, den dortigen Code hierher übernehmen. `greifertest.py` soll danach `ur.interpreter.Interpreter` importieren.
- [ ] **Step 4:** Ausführen, PASS.
- [ ] **Step 5:** `robotik/tests/interpretertest.py` schreiben: verbinden (Sim: selbst starten), TCP setzen, `move_rel` 20 mm hoch und zurück, Greifer auf/zu, `clear_interpreter()`. Den **URSim-Lauf** muss der Nutzer bestätigen, vorher fragen, ob die VM läuft und das UR5-Programm gestartet ist (siehe Memory: Bootzeit ca. 3 Min.).
  Run: `.\.venv\Scripts\python robotik\tests\interpretertest.py sim`
  Expected: „TEST ERFOLGREICH“, in der Sim fährt der Arm 20 mm hoch und zurück, das Log zeigt „Greifer auf/zu“. Dabei klären und im Code festhalten: Stoppt `abort` eine laufende Bewegung?
- [ ] **Step 6:** Commit `"Interpreter-Steuerung: InterpreterRobot, Greifer, Sim-Start"`.

---

### Task 4: Einlernen ohne Remote-Modus

**Files:**
- Create: `robotik/einlernen.py`
- Test: `robotik/tests_unit/test_einlernen.py`

**Interfaces:**
- Consumes: `poses.put`, `poses.tcp_from_robot`, `kinematik.fk`, `geometrie.matrix_zu_pose`
- Produces:
  - `pose_speichern(name: str, q_rad: Sequence[float], tcp: np.ndarray) -> dict`: speichert `joints` (Grad) und `tcp` (mm, RPY Grad), wobei `tcp` aus `fk(q, tcp)` gerechnet wird, nicht aus `getActualTCPPose`.
  - `pose_matrix(name: str, tcp: np.ndarray) -> np.ndarray`: 4×4 aus den gespeicherten `joints` via `fk` (für Task 7/8)
  - `main()`: verbindet nur `RTDEReceiveInterface`, Schleife: Name eingeben → speichern, Ausgabe der Pose, leer = Ende. Hinweistext: welche Posen nötig sind (`ueber_kiste`, `ueber_traeger`, `traeger_griff`) und wie `traeger_griff` eingelernt wird (Spec Abschnitt 4).

- [ ] **Step 1: Failing test**

```python
def test_pose_speichern_nutzt_fk(tmp_path, monkeypatch):
    monkeypatch.setattr(poses, "POSES_FILE", tmp_path / "p.json")
    q = np.radians([0, -90, 90, -90, -90, 0])
    e = pose_speichern("x", q, np.eye(4))
    assert np.allclose(e["joints"], [0, -90, 90, -90, -90, 0])
    assert np.allclose(e["tcp"][:3], [-491.8, -133.3, 487.8], atol=0.5)
    assert np.allclose(pose_matrix("x", np.eye(4)), fk(q), atol=1e-6)
```

- [ ] **Step 2:** FAIL. **Step 3:** Implementieren. **Step 4:** PASS.
- [ ] **Step 5:** Kurzer Abschnitt „Bin-Picking: Posen einlernen“ in `robotik/ANLEITUNG.md`: Joggen am Pendant, `einlernen.py` mit ▶, die drei Posen, Träger-Einlernregel, Hinweis „Teach-GUI nicht verwenden, solange das Interpreter-Programm läuft“.
- [ ] **Step 6:** Commit `"Einlernen von Posen ohne Remote-Modus"`.

---

### Task 5: Teile-Quelle (live oder aus Labels)

**Files:**
- Create: `robotik/bin_picking/quelle.py`
- Test: `robotik/tests_unit/test_quelle.py`

**Interfaces:**
- Consumes: `vision/erkennen.py` (`Vision`, `Teil`), `vision/kamera.py` (`Aufnahme`, `laden`, `aufnahmen_im_ordner`), `vision_config`
- Produces:
  - `class LabelQuelle(aufnahmen=vision_config.AUFNAHMEN, labels=vision_config.LABELS, muster="*")`: geht der Reihe nach durch alle Aufnahmen mit Label-Datei. `finde_teile() -> tuple[list[Teil], Aufnahme]` (`None, None` am Ende). Labels: YOLO-pose, `cls cx cy w h` + 3 × `kx ky v`, normiert. `v == 2` → Konfidenz 1.0, sonst 0.0. Sicherheit 1.0. Die Auswertung läuft über `Vision._auswerten`/`_bewerten` auf einer Instanz ohne Modell (`Vision.__new__(Vision)`), Sortierung wie `finde_teile`.
  - `class LiveQuelle()`: `Vision()` mit Kamera, `finde_teile()` → `(teile, vision.letzte)`. `schliessen()`.

- [ ] **Step 1: Failing test** (nutzt die echten Daten im Repo)

```python
def test_label_quelle_liefert_teile_mit_3d():
    q = LabelQuelle(muster="20261208_204448")
    teile, a = q.finde_teile()
    assert a is not None and len(teile) == 5          # 5 Zeilen in der Label-Datei
    assert any(t.pos_mm is not None for t in teile)
    assert teile == sorted(teile, key=lambda t: (not t.greifbar, -t.score))
```

- [ ] **Step 2:** FAIL. **Step 3:** Implementieren. **Step 4:** PASS.
- [ ] **Step 5:** Commit `"Bin-Picking: Teile-Quelle live oder aus Labels"`.

---

### Task 6: Griffberechnung + Freiraum

**Files:**
- Create: `robotik/bin_picking/greifen.py`
- Modify: `robotik/config.py` (Bin-Picking-Abschnitt: `GRIFF_ABSTAND_FUSS_MM = 25`, `GRIFF_MAX_NEIGUNG = 25`, `BACKE_BREITE_MM = 15`, `BACKE_DICKE_MM = 8`, `OEFFNUNG_MM = 50`, `FREIRAUM_TOLERANZ_MM = 10`, `FREIRAUM_MAX_ANTEIL = 0.03`, jeweils mit Kommentar „morgen messen/anpassen“)
- Test: `robotik/tests_unit/test_greifen.py`

**Interfaces:**
- Consumes: `Teil`, `Aufnahme`, `Kalibrierung` (`punkt`, `rotation`, `T`), `geometrie.rahmen/einheit`
- Produces:
  - `teil_pruefen(teil: Teil) -> list[str]`: Gründe gegen das Teil (`lage != "liegend"`, `not greifbar`, kein 3D, `neigung > GRIFF_MAX_NEIGUNG`, **Nase nicht sichtbar** (`kp[2,2] < vision_config.KP_SICHTBAR`))
  - `@dataclass Griff`: `teil`, `variante: int` (0 | 180), `T_base_tcp: np.ndarray`, `T_tcp_teil: np.ndarray`, `boden_z: float`, `backen_px: list[np.ndarray]` (2 Polygone 4×2), `gruende: list[str]`; Property `ok`.
  - `griffe_berechnen(teil: Teil, kal: Kalibrierung, aufnahme: Aufnahme) -> list[Griff]`: `[]`, wenn `teil_pruefen` Gründe liefert, sonst beide Varianten, jeweils mit Freiraumprüfung in `gruende`.
  - `kamera_punkt(kal, p_base) -> np.ndarray` (Umkehrung von `kal.punkt`)
- Rechnung (Spec 3, mit Plan-Entscheidung „kein Z-Offset“): Kopf/Fuß in Base. `â = einheit(Fuß − Kopf)`, `a_h = einheit(â mit z=0)`, Griffpunkt `g = Fuß − GRIFF_ABSTAND_FUSS_MM · â`. Werkzeug: `z_t = (0,0,−1)`, `x_t = ±a_h` (0° / 180°), `y_t = z_t × x_t`, Ursprung `g`. Teil-System (gerade gerichtet): `x_p = a_h`, `y_p` = Nasenrichtung (`kal.rotation(teil.R)[:,1]`) orthogonal zu `x_p`, Ursprung `g`. `T_tcp_teil = inv(T_base_tcp) @ T_base_teil` (reine Drehung). `boden_z = min(Kopf_z, Fuß_z) − vision_config.BALG_RADIUS_MM`.
- Freiraum: je Backe ein Rechteck in Base auf Höhe `boden_z`, quer `OEFFNUNG_MM/2 … OEFFNUNG_MM/2 + BACKE_DICKE_MM` entlang `±y_t`, längs `±BACKE_BREITE_MM/2` entlang `x_t`. In die Kamera projizieren (`kamera_punkt` + Intrinsik), Tiefenpixel im Polygon nach Base umrechnen. Liegt der Anteil mit `z > boden_z + FREIRAUM_TOLERANZ_MM` über `FREIRAUM_MAX_ANTEIL`, kommt der Grund `"Backe links blockiert"` bzw. `"Backe rechts blockiert"` dazu. Die Freiraumprüfung ist für beide Varianten gleich (symmetrische Backen), einmal rechnen genügt.

- [ ] **Step 1: Failing tests** (synthetische Szene: `FakeKal` mit `T` = Kamera 500 mm über dem Boden, Blick nach unten, d. h. `p_base = diag(1,−1,−1) @ p_cam + (0,0,500)`. Tiefenbild 1280×720 überall 500 mm. Intrinsik fx=fy=900, ppx=640, ppy=360. Teil-Objekt von Hand gebaut: Kopf (−31,0,17), Fuß (32,0,17) in Base, Nase nach oben (+z), lage „liegend“, greifbar, kp-Konfidenzen 1.)

```python
def test_griff_variante_0():
    g0, g180 = griffe_berechnen(teil, kal, aufnahme)
    assert np.allclose(g0.T_base_tcp[:3, 3], [32 - 25, 0, 17], atol=1e-6)
    assert np.allclose(g0.T_base_tcp[:3, 2], [0, 0, -1])
    assert np.allclose(g0.T_base_tcp[:3, 0], [1, 0, 0])
    assert np.allclose(g0.T_tcp_teil[:3, 0], [1, 0, 0])    # Achse entlang Werkzeug-x
    assert np.allclose(g0.T_tcp_teil[:3, 1], [0, 0, -1])   # Nase oben = Werkzeug −z
    assert np.allclose(g0.T_tcp_teil[:3, 3], 0)
    assert np.allclose(g180.T_base_tcp[:3, 0], [-1, 0, 0])

def test_freiraum_frei():
    assert all(g.ok for g in griffe_berechnen(teil, kal, aufnahme))

def test_freiraum_blockiert():                 # Klotz 50 mm hoch neben der Griffstelle (+y)
    tiefe_mit_klotz_bei(aufnahme, base_xy=(7, 30), hoehe=50)
    gr = griffe_berechnen(teil, kal, aufnahme)
    assert all(any("blockiert" in x for x in g.gruende) for g in gr)

def test_nase_unsichtbar_wird_abgelehnt():     # Review Focus 5
    teil.kp[2, 2] = 0.1
    assert griffe_berechnen(teil, kal, aufnahme) == []
    assert any("Nase" in x for x in teil_pruefen(teil))

def test_stehend_wird_abgelehnt():
    teil.lage = "stehend"
    assert griffe_berechnen(teil, kal, aufnahme) == []
```

- [ ] **Step 2:** FAIL. **Step 3:** Implementieren. **Step 4:** PASS.
- [ ] **Step 5:** Commit `"Bin-Picking: Griffberechnung mit Freiraumprüfung"`.

---

### Task 7: Bewegungsplan (Griff + Ablage, Variantenwahl)

**Files:**
- Create: `robotik/bin_picking/planung.py`
- Modify: `robotik/config.py` (`ANFAHRT_MM = 80`, `DORN_HUB_MM = 70`, `AUFSTECK_SPEED = 0.1` (Faktor), `RUECKZUG_MM = 60`, `TRAEGER_NASE_IM_WERKZEUG = "+z"`, `TRAEGER_ANFAHRT_SEKTOR = (-180, 180)` (Grad, Richtung des waagerecht projizierten Werkzeug-z in Base, Anfang→Ende gegen den Uhrzeigersinn), `HANDGELENK_MAX_GRAD = 170`, `MAX_GELENKSPRUNG_LINEAR_GRAD = 30`)
- Test: `robotik/tests_unit/test_planung.py`

**Interfaces:**
- Consumes: `Griff`, `kinematik.ik_naechste/fk`, `geometrie`, `einlernen.pose_matrix`
- Produces:
  - `traeger_teil(T_base_tcp_griff: np.ndarray, nase_im_werkzeug: str = config.TRAEGER_NASE_IM_WERKZEUG) -> np.ndarray`: `T_base_teil_auf_traeger`. `x_p` = Base −z im Werkzeugsystem (Fuß zeigt nach unten), `y_p` = Werkzeugachse aus dem String (`"+z"`, `"-z"`, `"+y"`, `"-y"`), orthogonalisiert, Ursprung = TCP. Fehler, wenn `y_p` fast parallel zu `x_p` ist.
  - `@dataclass Plan`: `griff: Griff`, `q_ueber_griff`, `q_griff`, `q_vor`, `q_ablage` (rad, `np.ndarray`), `T_ueber_griff`, `T_griff`, `T_vor`, `T_ablage` (4×4), `anfahrt_grad: float`, `gruende: list[str]`; Property `ok`; `kosten: float` (Summe |q_vor − q_ueber_traeger|).
  - `plan_erstellen(griff, T_traeger_teil, q_ueber_kiste, q_ueber_traeger, tcp) -> Plan`:
    - `T_ueber_griff = griff.T_base_tcp` + `ANFAHRT_MM` in Base-z. IK nächstgelegen zu `q_ueber_kiste`. `q_griff` nächstgelegen zu `q_ueber_griff`.
    - `T_ablage = T_traeger_teil @ inv(griff.T_tcp_teil)`, `T_vor = T_ablage` + `DORN_HUB_MM` in Base-z. `q_vor` nächstgelegen zu `q_ueber_traeger`, `q_ablage` nächstgelegen zu `q_vor`.
    - Gründe: „keine IK: <pose>“; `|q[5] − q_ueber_*[5]| > HANDGELENK_MAX_GRAD`; `|sin(q[4])| < sin(10°)` (Handgelenk-Singularität); max. Gelenksprung `q_ueber_griff→q_griff` bzw. `q_vor→q_ablage` > `MAX_GELENKSPRUNG_LINEAR_GRAD` (die lineare Fahrt würde klappen); `anfahrt_grad` außerhalb `TRAEGER_ANFAHRT_SEKTOR`.
  - `bester_plan(griffe: list[Griff], T_traeger_teil, q_ueber_kiste, q_ueber_traeger, tcp) -> tuple[Plan | None, list[Plan]]`: alle Pläne zu `ok`-Griffen. Der erste Wert ist der `ok`-Plan mit den kleinsten `kosten` oder `None`.

- [ ] **Step 1: Failing tests** (Träger-Szene: `q_ueber_traeger` = Gelenke über (300, −400, 300). `T_traeger_griff` = Werkzeug waagerecht bei (300, −400, 150), Werkzeug-z = Base +x. Griffe aus einem synthetischen Teil wie in Task 6, aber in Kistennähe (−200, −640, 20). `q_ueber_kiste` per IK über der Kiste.)

```python
def test_ablage_rundreise():
    T_tt = traeger_teil(T_traeger_griff)
    p = plan_erstellen(griff0, T_tt, q_ueber_kiste, q_ueber_traeger, np.eye(4))
    assert np.allclose(p.T_ablage @ griff0.T_tcp_teil, T_tt, atol=1e-6)
    assert np.allclose(p.T_vor[:3, 3] - p.T_ablage[:3, 3], [0, 0, config.DORN_HUB_MM])
    assert np.allclose(fk(p.q_ablage), p.T_ablage, atol=1e-6)

def test_traeger_fuss_zeigt_nach_unten():
    T_tt = traeger_teil(T_traeger_griff)
    assert np.allclose(T_tt[:3, 0], [0, 0, -1], atol=1e-9)

def test_sektor_sperrt(monkeypatch):           # Review Focus 2
    monkeypatch.setattr(config, "TRAEGER_ANFAHRT_SEKTOR", (170, 175))
    plan, alle = bester_plan([griff0, griff180], traeger_teil(T_traeger_griff),
                             q_ueber_kiste, q_ueber_traeger, np.eye(4))
    assert plan is None and all("Sektor" in " ".join(p.gruende) for p in alle)

def test_bester_plan_waehlt_eine_variante():
    plan, alle = bester_plan([griff0, griff180], traeger_teil(T_traeger_griff),
                             q_ueber_kiste, q_ueber_traeger, np.eye(4))
    assert plan is not None and plan.ok and len(alle) == 2
    assert plan.kosten == min(p.kosten for p in alle if p.ok)
```

- [ ] **Step 2:** FAIL. **Step 3:** Implementieren. **Step 4:** PASS.
- [ ] **Step 5:** Commit `"Bin-Picking: Bewegungsplan mit Variantenwahl"`.

---

### Task 8: Vorschau + Programm `bin_picking.py` + Sim-Lauf + Anleitung

**Files:**
- Create: `robotik/bin_picking/vorschau.py`
- Create: `robotik/programme/bin_picking.py`
- Modify: `robotik/ANLEITUNG.md` (Abschnitt „Bin-Picking“), `robotik/polyscope/README.md` (Abschnitt „Interpreter-Programm für Bin-Picking“)
- Test: `robotik/tests_unit/test_bin_picking.py`

**Interfaces:**
- Consumes: alles oben, `Kalibrierung.laden/pruefe_fotopose`, `erkennen.zeichnen`
- Produces:
  - `vorschau.zeichnen(aufnahme: Aufnahme, teile: list[Teil], plaene: list[Plan], gewaehlt: Plan | None, kal) -> np.ndarray`: Basis `erkennen.zeichnen`, dazu Griffpunkt, Backenpolygone (grün frei / rot blockiert), Text pro Teil mit erstem Grund bzw. „Variante 0°/180°, Anfahrt x°“.
  - `bin_picking.zyklus(robot, quelle, kal, tcp, posen: dict, bestaetigen: Callable[[str], str], trocken=False) -> str`: ein Durchlauf, Rückgabe `"abgelegt" | "nichts" | "abgebrochen"`. `posen` enthält `q_foto`, `q_ueber_kiste`, `q_ueber_traeger` (rad) und `T_traeger_teil`.
  - `main()`: Argumente `sim|real|IP`, `--labels` (`LabelQuelle`, sonst `LiveQuelle`), `--trocken`, `--schritt`. Lädt Kalibrierung und Posen (fehlende Posen → Meldung, welche einzulernen sind). Schleife über `zyklus`, `q` beendet.
- Ablauf in `zyklus` (Spec 5): `move_j_rad(q_foto)` → `kal.pruefe_fotopose(robot.joints())` (wirft → „nicht in der Fotopose“, Abbruch des Zyklus ohne Auswertung) → `quelle.finde_teile()` → je Teil `griffe_berechnen` → `bester_plan` über alle → Vorschau (`cv2`-Fenster). `bestaetigen("Enter = fahren, n = nächster, q = Ende")` → Fahrten: `move_j_rad(q_ueber_kiste)`, `move_j_rad(q_ueber_griff)`, `move_l_matrix(T_griff)`, `greifer_zu()`, `move_l_matrix(T_ueber_griff)`, `move_j_rad(q_ueber_kiste)`, `move_j_rad(q_ueber_traeger)`, `move_j_rad(q_vor)`, `move_l_matrix(T_ablage, speed=AUFSTECK_SPEED)`, `greifer_auf()`, `move_l_matrix(T_ablage + RUECKZUG_MM in Base-z)`, `move_j_rad(q_ueber_traeger)`, `aufraeumen()`. Mit `--schritt` vor jeder Fahrt `bestaetigen`. Bei `--trocken` werden keine Fahrten gesendet, sie erscheinen nur in der Ausgabe.
  - Hinweis zur Fotopose bei `--labels`: In der Sim fährt der Roboter dieselben Gelenke an wie die echte Fotopose (gleicher UR5e). Damit ist der Lauf in der Sim geometrisch derselbe wie am echten Roboter.

- [ ] **Step 1: Failing tests** (`FakeRobot`, protokolliert Aufrufe; `bestaetigen` aus einer Liste; `LabelQuelle(muster="20261208_204448")`; echte `Kalibrierung.laden()`; Posen per IK in der Nähe der Kiste bzw. eines angenommenen Trägers links vor der Kiste)

```python
def test_zyklus_trocken_faehrt_nicht():
    r = FakeRobot(q=q_foto)
    ergebnis = zyklus(r, quelle, kal, np.eye(4), posen, bestaetigen=lambda _: "", trocken=True)
    assert ergebnis in ("abgelegt", "nichts")
    assert r.fahrten == [("move_j_rad", q_foto)]          # nur die Fotopose

def test_nicht_in_fotopose_keine_auswertung():         # Review Focus 3
    r = FakeRobot(q=q_foto, bleibt_bei=q_foto + 0.05)    # kommt nicht an
    quelle = SpionQuelle()
    assert zyklus(r, quelle, kal, np.eye(4), posen, bestaetigen=lambda _: "") == "abgebrochen"
    assert quelle.aufrufe == 0

def test_nichts_greifbar():                            # Review Focus 2
    r = FakeRobot(q=q_foto)
    assert zyklus(r, LeereQuelle(), kal, np.eye(4), posen, bestaetigen=lambda _: "") == "nichts"
    assert len(r.fahrten) == 1

def test_ablauf_reihenfolge():
    r = FakeRobot(q=q_foto)
    if zyklus(r, quelle, kal, np.eye(4), posen, bestaetigen=lambda _: "") == "abgelegt":
        namen = [f[0] for f in r.fahrten]
        assert namen.index("greifer_zu") < namen.index("greifer_auf")
        assert namen[-1] == "aufraeumen"
```

- [ ] **Step 2:** FAIL. **Step 3:** Implementieren. **Step 4:** PASS, dazu die gesamte Suite: `.\.venv\Scripts\python -m pytest robotik/tests_unit -q`, alles grün.
- [ ] **Step 5: Trockenlauf mit Labels ohne Roboter:** `.\.venv\Scripts\python robotik\programme\bin_picking.py sim --labels --trocken`. Erwartet: Vorschaufenster pro Aufnahme mit Griffpunkten und Backen. Für die meisten Aufnahmen gibt es einen Plan, oder die Gründe sind nachvollziehbar.
- [ ] **Step 6: Sim-Lauf** (vorher Nutzer fragen, ob URSim läuft): Für die Sim `ueber_kiste`, `ueber_traeger` und `traeger_griff` mit `einlernen.py` in der Sim anlegen (Träger links vor der Kiste annehmen). Dann `bin_picking.py sim --labels --schritt`. Erwartet: ein voller Zyklus bis „abgelegt“ ohne Fehler, Arm fährt in der Sim sichtbar, keine Handgelenk-Volldrehung.
- [ ] **Step 7:** Anleitung schreiben. ANLEITUNG: Ablauf morgen (TCP messen → `config.GREIFER_TCP`, Posen einlernen, Parameter, erster Lauf `--trocken`, dann `--schritt` bei `SPEED_REAL`, dann normal). polyscope/README: Pendant-Programm „Gripper Activate“ + Script `interpreter_mode()`, starten, dann Python.
- [ ] **Step 8:** Commit `"Bin-Picking: Programm mit Vorschau, Sim-getestet, Anleitung"`.
