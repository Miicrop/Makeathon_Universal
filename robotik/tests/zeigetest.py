"""Zeigetest: Roboter fährt über den berechneten Griffpunkt (nicht hinunter), ohne Greifen und ohne Träger.

Prüft Kalibrierung, TCP und Griffrichtung, bevor die Backen da sind:
  - Werkzeugachse steht genau über der Balgmitte, GRIFF_ABSTAND_FUSS_MM vom Fuß
  - Hand-E-Finger fahren QUER zum Teil auf/zu (Werkzeug-Y = Schließrichtung)
  - Fahrt Fotopose -> über die Kiste -> über den Griff läuft sauber

Ablauf pro Runde: Fotopose -> Foto -> Teil wählen (Vorschau) -> über die Kiste -> über den Griff
(ANFAHRT_MM) -> runter auf Zeigehöhe (Standard 50 mm über der Teilachse) -> prüfen -> hoch -> über die Kiste.
Vor jeder Fahrt wird gefragt. Der Greifer wird nicht betätigt.

Auf Zeigehöhe: Live-Bild der Greiferkamera und Feinverfahren über Tasten (a/d, w/s im Bild, r/f Höhe,
+/- Schritt). Enter speichert den Versatz Plan -> passende Position in vision/daten/zeige_korrekturen.json;
--auswerten rechnet daraus die Korrektur und trägt sie auf Wunsch in die Kalibrierung ein.

Vorbereitung: Interpreter-Programm am Pendant läuft, Posen ueber_kiste in poses.json, Kalibrierung vorhanden.
Start (im Projektordner):
    .\\.venv\\Scripts\\python robotik\\tests\\zeigetest.py real [--hoehe 50] [--labels]
    .\\.venv\\Scripts\\python robotik\\tests\\zeigetest.py --auswerten
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # robotik/
import numpy as np  # noqa: E402

import config  # noqa: E402
from bin_picking import vorschau  # noqa: E402
from bin_picking.geometrie import verschoben  # noqa: E402
from bin_picking.greifen import griffe_berechnen, teil_pruefen  # noqa: E402
from bin_picking.planung import Plan  # noqa: E402
from ur import poses  # noqa: E402
from ur.kinematik import ik_naechste  # noqa: E402
from ur.robot import fmt  # noqa: E402

FENSTER = "Zeigetest"
HOEHE_STANDARD_MM = 50
FOTO_HOEHE_MM = 250     # Foto über dem Griff: Kamera ~40 cm vom Teil, ganzes Teil oberhalb der Backen im Bild


def zeige_plan(griff, q_ueber_kiste, tcp, hoehe_mm):
    """Plan nur für den Griff: über dem Griff (ANFAHRT_MM) und Zeigehöhe. Gleiche Prüfungen wie planung.py."""
    p = Plan(griff)
    g = p.gruende
    p.T_griff = griff.T_base_tcp
    p.T_ueber_griff = verschoben(p.T_griff, dz=max(config.ANFAHRT_MM, hoehe_mm, FOTO_HOEHE_MM))
    p.T_vor = verschoben(p.T_griff, dz=hoehe_mm)            # hier: Zeigepose
    p.q_ueber_griff = ik_naechste(p.T_ueber_griff, q_ueber_kiste, tcp)
    if p.q_ueber_griff is None:
        g.append("keine IK: über dem Griff")
        return p
    p.q_vor = ik_naechste(p.T_vor, p.q_ueber_griff, tcp)
    if p.q_vor is None:
        g.append("keine IK: Zeigehöhe")
        return p
    dreh = np.degrees(p.q_vor[5] - q_ueber_kiste[5])
    if abs(dreh) > config.HANDGELENK_MAX_GRAD:
        g.append(f"Handgelenk 3 dreht {dreh:.0f}° (max {config.HANDGELENK_MAX_GRAD}°)")
    if abs(np.sin(p.q_vor[4])) < np.sin(np.radians(10)):
        g.append(f"Handgelenk-Singularität (Gelenk 5 bei {np.degrees(p.q_vor[4]):.0f}°)")
    sprung = np.degrees(np.abs(p.q_vor - p.q_ueber_griff)).max()
    if sprung > config.MAX_GELENKSPRUNG_LINEAR_GRAD:
        g.append(f"Gelenksprung {sprung:.0f}° bei der Linearfahrt")
    p.kosten = float(np.abs(p.q_ueber_griff - np.asarray(q_ueber_kiste)).sum())
    return p


BODEN_TOLERANZ_MM = 25


def boden_kalibrierung(pfad=None):
    """Kistenboden (z, Base) aus den Kalibrierpunkten: Mittel der Punkte bis 20 mm über dem tiefsten. None = unbekannt."""
    import json
    pfad = pfad or Path(__file__).resolve().parents[2] / "vision" / "daten" / "kalibrierung.json"
    try:
        z = np.array([p["base_mm"][2] for p in json.loads(Path(pfad).read_text())["punkte"].values()])
    except (OSError, KeyError, ValueError):
        return None
    return float(z[z < z.min() + 20].mean()) if z.size else None


def kandidaten(teile, kal, aufnahme, q_ueber_kiste, tcp, hoehe_mm, boden_ref=None):
    """(gültige Pläne, bester zuerst; alle Griffe; alle Pläne) über alle Teile."""
    gueltig, alle_griffe, alle_plaene = [], [], []
    for t in teile:
        griffe = griffe_berechnen(t, kal, aufnahme)
        if boden_ref is not None:                # Sicherung: Boden aus dem Tiefenbild unplausibel -> nicht anfahren
            for gr in griffe:
                if abs(gr.boden_z - boden_ref) > BODEN_TOLERANZ_MM:
                    gr.gruende.append(f"Boden {gr.boden_z:.0f} statt ~{boden_ref:.0f} mm")
        alle_griffe += griffe
        plaene = [zeige_plan(gr, q_ueber_kiste, tcp, hoehe_mm) for gr in griffe if gr.ok]
        alle_plaene += plaene
        ok = [p for p in plaene if p.ok]
        if ok:
            gueltig.append(min(ok, key=lambda p: p.kosten))
    return gueltig, alle_griffe, alle_plaene


ZEIGEFOTO_ORDNER = Path(__file__).resolve().parents[2] / "vision" / "daten" / "zeigetest"


def zeigefoto_machen(quelle, kal, robot, plan, zeigen, foto_bild=None):
    """In der Zeigepose fotografieren, Werkzeugachse und erkannte Teilachse einzeichnen, Versatz ausgeben
    und alles in vision/daten/zeigetest/ speichern."""
    import json
    import time
    import cv2
    from bin_picking import zeigefoto
    try:
        a = quelle.vision.kamera.aufnahme()
        q = np.radians(robot.joints())
        T_bk = zeigefoto.kamera_pose(kal.T, np.radians(kal.fotopose_grad), q)
        bild, ergebnis = zeigefoto.auswerten(a, T_bk, plan.T_griff, quelle.vision.modell)
    except Exception as e:   # noqa: BLE001  (Test-Hilfe: nie den Ablauf abbrechen)
        print(f"  Zeigefoto fehlgeschlagen: {e}")
        return None
    ZEIGEFOTO_ORDNER.mkdir(parents=True, exist_ok=True)
    name = time.strftime("%Y%m%d_%H%M%S")
    cv2.imwrite(str(ZEIGEFOTO_ORDNER / f"{name}_roh.png"), a.farbe)
    cv2.imwrite(str(ZEIGEFOTO_ORDNER / f"{name}_achse.png"), bild)
    if foto_bild is not None:                   # Erkennung aus der Fotopose (für Ausreißer)
        cv2.imwrite(str(ZEIGEFOTO_ORDNER / f"{name}_fotopose.png"), foto_bild)
    (ZEIGEFOTO_ORDNER / f"{name}.json").write_text(json.dumps({
        "ergebnis": ergebnis, "gelenke_grad": [round(float(v), 3) for v in np.degrees(q)],
        "T_griff": np.round(plan.T_griff, 4).tolist(), "variante": plan.griff.variante,
        "griff_abstand_fuss_mm": config.GRIFF_ABSTAND_FUSS_MM, "korrektur_mm": list(config.GRIFF_KORREKTUR_MM),
        "intr": a.intr}, indent=1))
    zeigen(bild)
    if "quer_mm" in ergebnis:
        print(f"  KAMERA: quer {ergebnis['quer_mm']:+.1f} mm (+ = Teil liegt in Werkzeug-+Y), ab Fuß "
              f"{ergebnis['ab_fuss_mm']:.1f} mm (soll {config.GRIFF_ABSTAND_FUSS_MM:.0f}), "
              f"Winkel {ergebnis['winkel_grad']:.1f}°")
    else:
        print(f"  KAMERA: {ergebnis.get('hinweis', 'keine Auswertung')}")
    print(f"  gespeichert: vision/daten/zeigetest/{name}_achse.png")
    return ZEIGEFOTO_ORDNER / f"{name}.json"


def _zahl(text):
    while True:
        a = input(f"  {text} [mm, leer = überspringen] > ").strip().replace(",", ".")
        if not a:
            return None
        try:
            return float(a)
        except ValueError:
            print("  Bitte eine Zahl.")


def messung_abfragen(json_pfad):
    """Von Hand gemessene Lage des Balgs zwischen den Backen (bei der Zeigehöhe) zur Kamera-Messung speichern."""
    import json
    print("  Von Hand messen (Lineal), jeweils Luft zwischen Balg und Backen-INNENSEITE:")
    m = {"luft_dicke_backe_mm": _zahl("Luft Balg -> dicke Backe (60 mm)"),
         "luft_duenne_backe_mm": _zahl("Luft Balg -> dünne Backe (52 mm)"),
         "backenmitte_bis_fuss_mm": _zahl(f"Backenmitte bis Fußende (soll {config.GRIFF_ABSTAND_FUSS_MM:.0f})")}
    if m["luft_dicke_backe_mm"] is not None and m["luft_duenne_backe_mm"] is not None:
        v = (m["luft_dicke_backe_mm"] - m["luft_duenne_backe_mm"]) / 2
        print(f"  => Balg liegt {abs(v):.1f} mm Richtung {'dünne' if v > 0 else 'dicke'} Backe versetzt")
    if json_pfad is not None and json_pfad.exists():
        d = json.loads(json_pfad.read_text())
        d["hand"] = m
        json_pfad.write_text(json.dumps(d, indent=1))


KORREKTUR_DATEI = Path(__file__).resolve().parents[2] / "vision" / "daten" / "zeige_korrekturen.json"
SCHRITTE_MM = (0.5, 1.0, 2.0, 5.0, 10.0)
MAX_VERSATZ_MM = 40.0
MIN_UEBER_ACHSE_MM = 5.0


MAX_DREHUNG_GRAD = 30.0


def teil_richtungen(plan):
    """Waagerechte Base-Richtungen: (zum Kopf, quer = Werkzeug +Y) des geplanten Griffs."""
    x = plan.T_griff[:3, 0]                     # Variante 0: Kopf -> Fuß, Variante 180: Fuß -> Kopf
    kopf = -x if plan.griff.variante == 0 else x
    kopf = np.array([kopf[0], kopf[1], 0.0]) / np.linalg.norm(kopf[:2])
    quer = np.cross([0, 0, 1.0], kopf)          # waagerecht, senkrecht zur Achse
    return kopf, quer


def taste_zu_schritt(taste, schritt, kopf, quer):
    """Taste -> (Verschiebung Base mm, Drehung um z Grad) oder None.
    w/s = entlang Teilachse Richtung Kopf/Fuß, a/d = quer, r/f = höher/tiefer, j/l = drehen (von oben: gegen/mit Uhrzeiger)."""
    null = np.zeros(3)
    tabelle = {"w": (kopf, 0), "s": (-kopf, 0), "a": (-quer, 0), "d": (quer, 0),
               "r": (np.array([0, 0, 1.0]), 0), "f": (np.array([0, 0, -1.0]), 0), "j": (null, 1), "l": (null, -1)}
    if taste not in tabelle:
        return None
    richtung, dreh = tabelle[taste]
    return richtung * schritt, dreh * schritt


def drehen_um_z(T, grad):
    """T um die senkrechte Achse durch den TCP drehen."""
    w = np.radians(grad)
    Rz = np.array([[np.cos(w), -np.sin(w), 0], [np.sin(w), np.cos(w), 0], [0, 0, 1.0]])
    T2 = T.copy()
    T2[:3, :3] = Rz @ T[:3, :3]
    return T2


def gier_grad(T_ist, T_plan):
    """Drehung um z von T_plan nach T_ist (Grad, gegen Uhrzeiger positiv)."""
    a, b = T_plan[:3, 0], T_ist[:3, 0]
    return float(np.degrees(np.arctan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])))


def ziel_erlaubt(versatz, z_neu, z_achse, drehung=0.0):
    """(ok, Grund) für eine Feinverschiebung: höchstens MAX_VERSATZ_MM waagerecht, nicht unter Achse + Rand,
    höchstens MAX_DREHUNG_GRAD gedreht."""
    if np.linalg.norm(versatz[:2]) > MAX_VERSATZ_MM:
        return False, f"mehr als {MAX_VERSATZ_MM:.0f} mm vom Plan"
    if z_neu < z_achse + MIN_UEBER_ACHSE_MM:
        return False, f"tiefer als {MIN_UEBER_ACHSE_MM:.0f} mm über der Teilachse"
    if abs(drehung) > MAX_DREHUNG_GRAD:
        return False, f"mehr als {MAX_DREHUNG_GRAD:.0f}° gedreht"
    return True, ""


def _taste_lesen():
    """Taste aus dem Terminal (Windows, ohne Enter); blockiert bis zum Tastendruck."""
    import msvcrt
    while True:
        c = msvcrt.getwch()
        if c in ("\x00", "\xe0"):              # Sondertaste (Pfeile): zweites Zeichen verwerfen
            msvcrt.getwch()
            continue
        return "\r" if c in ("\r", "\n") else c.lower()


def _tasten_leeren():
    try:
        import msvcrt
        while msvcrt.kbhit():
            msvcrt.getwch()
    except ImportError:
        pass


def _status(v, drehung, schritt, meldung=""):
    print(f"\r  Versatz: quer {v[0]:+6.1f}  Richtung Kopf {v[1]:+6.1f}  Höhe {v[2]:+6.1f} mm  Drehung {drehung:+5.1f}°"
          f"  | Schritt {schritt} mm/°  {meldung:<40}", end="", flush=True)


def feinjustieren(robot, plan, nummer, taste_lesen=None):
    """Feinverfahren über Tasten im Terminal. Enter: Versatz speichern und zurückgeben, q: verwerfen (None)."""
    import json
    import time
    taste_lesen = taste_lesen or _taste_lesen

    T_start = robot.T_tcp()
    kopf, quer = teil_richtungen(plan)
    z_achse = plan.T_griff[2, 3]
    s = 2                                       # Index in SCHRITTE_MM
    print("\n  FEINJUSTIEREN (Tasten im Terminal, ohne Enter):\n"
          "    a/d = quer zum Teil       w/s = entlang Teilachse Richtung Kopf / Fuß     r/f = höher / tiefer\n"
          "    j/l = drehen (von oben gesehen gegen / mit dem Uhrzeiger)    +/- = Schrittweite\n"
          "    Enter = Position passt (speichern)    q = verwerfen")

    def versatz():
        T = robot.T_tcp()
        d = T[:3, 3] - plan.T_vor[:3, 3]
        return T, np.array([d @ quer, d @ kopf, d[2]]), gier_grad(T, plan.T_vor)

    T, v, drehung = versatz()
    _status(v, drehung, SCHRITTE_MM[s])
    while True:
        taste = taste_lesen()
        meldung = ""
        if taste == "q":
            print("\n  verworfen.")
            return None
        if taste == "\r":
            break
        if taste in ("+", "="):
            s = min(s + 1, len(SCHRITTE_MM) - 1)
        elif taste in ("-", "_"):
            s = max(s - 1, 0)
        else:
            schritt = taste_zu_schritt(taste, SCHRITTE_MM[s], kopf, quer)
            if schritt is None:
                continue
            d, dreh = schritt
            T_neu = drehen_um_z(T, dreh) if dreh else T.copy()
            T_neu[:3, 3] += d
            ok, grund = ziel_erlaubt(T_neu[:3, 3] - plan.T_vor[:3, 3], T_neu[2, 3], z_achse,
                                     gier_grad(T_neu, plan.T_vor))
            if ok:
                robot.move_l_matrix(T_neu, speed=0.1)
                _tasten_leeren()
            else:
                meldung = f"nicht gefahren: {grund}"
        T, v, drehung = versatz()
        _status(v, drehung, SCHRITTE_MM[s], meldung)
    print()

    T, v, drehung = versatz()
    d = T[:3, 3] - plan.T_vor[:3, 3]
    g = plan.T_griff
    eintrag = {"zeit": time.strftime("%H:%M:%S"), "teil": nummer,
               "soll_mm": np.round(g[:3, 3], 2).tolist(),
               "ist_mm": np.round(g[:3, 3] + [d[0], d[1], 0.0], 2).tolist(),
               "quer_mm": round(float(v[0]), 2), "entlang_mm": round(float(-v[1]), 2),   # entlang: Richtung Fuß +
               "z_mm": round(float(d[2]), 2), "drehung_grad": round(drehung, 2), "variante": plan.griff.variante,
               "start_mm": np.round(T_start[:3, 3], 2).tolist()}
    liste = json.loads(KORREKTUR_DATEI.read_text()) if KORREKTUR_DATEI.exists() else []
    liste.append(eintrag)
    KORREKTUR_DATEI.write_text(json.dumps(liste, indent=1))
    print(f"  gespeichert: Base x {d[0]:+.1f}  y {d[1]:+.1f} mm, Drehung {drehung:+.1f}° – "
          f"{len(liste)} Korrekturen in {KORREKTUR_DATEI.name}")
    return d


def korrekturen_auswerten():
    """Gespeicherte Feinkorrekturen auswerten und auf Wunsch in die Kalibrierung eintragen."""
    import json
    import time
    import griffe_lernen as gl
    if not KORREKTUR_DATEI.exists():
        print(f"Keine Korrekturen gespeichert ({KORREKTUR_DATEI.name}).")
        return
    paare = json.loads(KORREKTUR_DATEI.read_text())
    C = gl.auswerten(paare)
    dreh = np.array([p.get("drehung_grad", 0.0) for p in paare])
    print(f"Von Hand nachgedreht (Teilachse): {np.round(dreh, 1).tolist()} Grad, Mittel {dreh.mean():+.1f}°, "
          f"Streuung {dreh.std():.1f}°")
    if abs(dreh.mean()) > 2 * max(dreh.std(), 0.5):
        print("  -> die Erkennung verdreht die Teile im Mittel; mit d (Drehung aus den Positionen) prüfen, "
              "ob die Positionen das bestätigen.")
    soll = np.array([p["soll_mm"] for p in paare])
    ist = np.array([p["ist_mm"] for p in paare])
    v, _ = gl.nur_verschiebung(soll, ist)
    a = input("\nIn die Kalibrierung eintragen?  v = nur Verschiebung, d = Verschiebung + Drehung, "
              "Enter = nichts > ").strip().lower()
    if a == "v" or (a == "d" and C is None):
        C = np.eye(4)
        C[:2, 3] = v[:2]                        # Höhe nicht ändern
    elif a != "d":
        return
    else:
        C[2, 3] = 0.0                           # Höhe nicht ändern
    gl.kalibrierung_korrigieren(C)
    archiv = KORREKTUR_DATEI.with_name(f"zeige_korrekturen_eingetragen_{time.strftime('%Y%m%d_%H%M%S')}.json")
    KORREKTUR_DATEI.rename(archiv)
    print(f"Korrekturen archiviert als {archiv.name} (gelten für die alte Kalibrierung).")


def _frage(text, erlaubt=("", "n", "q")):
    while True:
        a = input(f"  {text} > ").strip().lower()
        if a in erlaubt:
            return a
        print(f"  Bitte nur {' / '.join(x or 'Enter' for x in erlaubt)}.")


def main():
    import cv2
    from kalibrieren import Kalibrierung
    from bin_picking.quelle import LabelQuelle, LiveQuelle
    from ur import verbinden
    import kamera as km

    if "--auswerten" in sys.argv:
        korrekturen_auswerten()
        return
    hoehe = HOEHE_STANDARD_MM
    if "--hoehe" in sys.argv:
        hoehe = float(sys.argv[sys.argv.index("--hoehe") + 1])
    if hoehe < 20:
        print("--hoehe mindestens 20 mm (über der Teilachse).")
        return

    kal = Kalibrierung.laden()
    if kal.fotopose_grad is None:
        print("Kalibrierung ohne Fotopose – neu kalibrieren mit Roboter.")
        return
    eintrag = poses.get("ueber_kiste")
    q_ueber_kiste = np.array(poses.joints_to_rad(eintrag["joints"]))
    q_foto = np.radians(kal.fotopose_grad)
    q_foto = q_foto + np.round((q_ueber_kiste - q_foto) / (2 * np.pi)) * 2 * np.pi

    robot = verbinden()
    if eintrag.get("sim") and not robot.is_sim:
        print("ueber_kiste stammt aus der Simulation – erst mit einlernen.py einlernen.")
        robot.disconnect()
        return
    tcp = robot.tcp
    boden_ref = boden_kalibrierung()
    print(f"Kistenboden laut Kalibrierung: {boden_ref:.0f} mm" if boden_ref is not None else
          "Kistenboden laut Kalibrierung unbekannt – Bodenprüfung aus.")
    quelle = LabelQuelle() if "--labels" in sys.argv else LiveQuelle()
    print(f"\nZEIGETEST: Zeigehöhe {hoehe:.0f} mm über der Teilachse, Geschwindigkeit {robot.speed_factor:.0%}. "
          "Hand am Not-Aus!")

    def zeigen(bild):
        km.anzeigen(FENSTER, bild)
        cv2.waitKey(1)

    runden = 0
    try:
        with robot:
            while True:
                if _frage("Fahrt in die Fotopose?  (Enter = ja, q = Ende)", ("", "q")) == "q":
                    break
                robot.move_j_rad(q_foto)
                try:
                    kal.pruefe_fotopose(robot.joints())
                except RuntimeError as e:
                    print(f"  {e}")
                    break
                teile, aufnahme = quelle.finde_teile()
                if aufnahme is None:
                    print("Keine weiteren Aufnahmen.")
                    break
                plaene, alle_griffe, alle_plaene = kandidaten(teile, kal, aufnahme, q_ueber_kiste, tcp, hoehe,
                                                              boden_ref)
                print(f"{len(teile)} Teile, {len(plaene)} anfahrbar")
                if not plaene:
                    for t in teile[:6]:
                        gruende = teil_pruefen(t) or [g for gr in alle_griffe if gr.teil is t for g in gr.gruende] \
                            or [g for p in alle_plaene if p.griff.teil is t for g in p.gruende]
                        print(f"  {t.lage}: {', '.join(dict.fromkeys(gruende)) or '?'}")
                    zeigen(vorschau.zeichnen(aufnahme, teile, alle_griffe, alle_plaene, None, kal,
                                             ["Nichts anfahrbar - Teile umlegen"]))
                    continue
                for plan in plaene:
                    foto_bild = vorschau.zeichnen(aufnahme, teile, alle_griffe, [], plan, kal,
                                                  ["Enter = hinfahren, n = naechstes Teil, q = neues Foto"])
                    zeigen(foto_bild)
                    g = plan.T_griff[:3, 3]
                    print(f"Teil {plan.griff.teil.lage}: Griffpunkt {fmt(g)} mm (Boden {plan.griff.boden_z:.0f}), "
                          f"Variante {plan.griff.variante}°")
                    antwort = _frage("Enter = hinfahren, n = nächstes Teil, q = neues Foto")
                    if antwort == "q":
                        break
                    if antwort == "n":
                        continue
                    ueber = plan.T_ueber_griff[2, 3] - plan.T_griff[2, 3]
                    fahrten = [
                        (robot.move_j_rad, q_ueber_kiste, "über die Kiste"),
                        (robot.move_j_rad, plan.q_ueber_griff, f"über den Griff ({ueber:.0f} mm, Foto)"),
                        (lambda T: robot.move_l_matrix(T, speed=0.3), plan.T_vor, f"runter auf {hoehe:.0f} mm"),
                    ]
                    erledigt = 0                    # Anzahl gefahrener Schritte
                    json_pfad = None
                    for fahrt, ziel, text in fahrten:
                        if _frage(f"Nächste Fahrt: {text}  (Enter = ja, q = abbrechen)", ("", "q")) == "q":
                            break
                        fahrt(ziel)
                        erledigt += 1
                        if erledigt == 2 and isinstance(quelle, LiveQuelle):
                            json_pfad = zeigefoto_machen(quelle, kal, robot, plan, zeigen, foto_bild)
                    if erledigt == len(fahrten):
                        print(f"\n  PRÜFEN: Werkzeugachse über der Balgmitte, {config.GRIFF_ABSTAND_FUSS_MM:.0f} mm "
                              "vom Fuß? Finger quer zum Teil?")
                        print(f"  TCP jetzt {fmt(robot.T_tcp()[:3, 3])} mm, Ziel {fmt(plan.T_vor[:3, 3])} mm")
                        if isinstance(quelle, LiveQuelle):
                            runden += 1
                            feinjustieren(robot, plan, runden)
                        else:
                            messung_abfragen(json_pfad)
                        _frage("Enter = zurück nach oben", ("",))
                    if erledigt >= 2:               # über oder am Griff: senkrecht hoch, dann über die Kiste
                        print("→ hoch und über die Kiste")
                        T_hoch = robot.T_tcp()      # (evtl. feinverschoben) senkrecht hoch
                        T_hoch[2, 3] = max(T_hoch[2, 3], plan.T_ueber_griff[2, 3])
                        robot.move_l_matrix(T_hoch, speed=0.3)
                        robot.move_j_rad(q_ueber_kiste)
                    break
            robot.aufraeumen()
    finally:
        quelle.schliessen()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "vision"))
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
