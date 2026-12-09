"""Greiftest: Teil aus der Kiste greifen, 300 mm senkrecht hoch, in die Fotopose – ohne Träger.

Ablauf pro Runde (vor JEDER Fahrt Enter, q = abbrechen):
  Fotopose -> Foto -> Teil wählen (Vorschau) -> Greifer auf -> über die Kiste -> über den Griff (ANFAHRT_MM)
  -> runter zum Griff -> Greifer zu -> 300 mm linear hoch -> Fotopose (Teil wird gehalten)
  -> Enter = Greifer öffnen (Teil fällt in die Kiste) -> nächste Runde.

--einlernen: nach dem Hochfahren Freedrive; von Hand Zwischenpunkte (Enter) und die Ablage auf dem Dorn (a)
             zeigen. Gespeichert wird der Weg und die Lage des Teils auf dem Dorn (robotik/ablage.json).
--ablegen:   nach dem Hochfahren den Weg abfahren, Teil mit waagerechtem Greifer auf den Dorn stecken (Greifer
             kommt wie beim Einlernen an, die Nase ist dabei noch verdreht), loslassen, 250 mm senkrecht hoch,
             Greifer senkrecht über den Nachgriff (Kamera prüft die Nase), oben am Kopf greifen, um z zurückdrehen
             (Nase wie beim Einlernen), runterdrücken, loslassen, hoch, Weg zurück, Fotopose.
             Beim ersten Mal: Nachgriff per Freedrive zeigen (wird senkrecht ausgerichtet und als feste Pose
             gespeichert), Drückweg per Tasten (f).

Vorbereitung: Interpreter-Programm am Pendant läuft (mit Gripper Activate), ueber_kiste eingelernt,
Kalibrierung vorhanden. Hand am Not-Aus.
Start (im Projektordner):
    .\\.venv\\Scripts\\python robotik\\tests\\greiftest.py real [--einlernen | --ablegen]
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

FENSTER = "Greiftest"
HUB_MM = 300            # nach dem Greifen so weit senkrecht hoch
LINEAR_SPEED = 0.3      # Faktor für die Linearfahrten (runter/hoch)
BAHN_SCHRITT_MM = 20    # Linearfahrt in diesen Abständen auf saubere IK prüfen
BAHN_MAX_SPRUNG_GRAD = 10


def bahn_pruefen(T_von, T_bis, q_start, tcp):
    """Linearfahrt T_von -> T_bis in Schritten per IK verfolgen. (q am Ende oder None, Grund)."""
    n = max(1, int(np.ceil(np.linalg.norm(T_bis[:3, 3] - T_von[:3, 3]) / BAHN_SCHRITT_MM)))
    q = np.asarray(q_start, float)
    for i in range(1, n + 1):
        T = T_von.copy()
        T[:3, 3] = T_von[:3, 3] + (T_bis[:3, 3] - T_von[:3, 3]) * i / n
        q_neu = ik_naechste(T, q, tcp)
        if q_neu is None:
            return None, "keine IK auf der Linearfahrt"
        sprung = np.degrees(np.abs(q_neu - q)).max()
        if sprung > BAHN_MAX_SPRUNG_GRAD:
            return None, f"Gelenksprung {sprung:.0f}° auf der Linearfahrt"
        q = q_neu
    return q, ""


MAX_MOVEJ_BASIS_GRAD = 60     # Gelenkfahrt: Basis darf sich höchstens so weit drehen ...
MAX_MOVEJ_GELENK_GRAD = 150   # ... und kein Gelenk weiter als das (sonst schwenkt der Arm in eine andere Stellung)


def movej_pruefen(q_von, q_nach, name, gruende):
    """Große Schwenks bei Gelenkfahrten verhindern. True = ok, sonst Grund an gruende."""
    d = np.degrees(np.abs(np.asarray(q_nach) - np.asarray(q_von)))
    if d[0] > MAX_MOVEJ_BASIS_GRAD:
        gruende.append(f"{name}: Basis würde {d[0]:.0f}° schwenken (max {MAX_MOVEJ_BASIS_GRAD}°)")
        return False
    if d.max() > MAX_MOVEJ_GELENK_GRAD:
        gruende.append(f"{name}: Gelenk {int(d.argmax()) + 1} würde {d.max():.0f}° drehen "
                       f"(max {MAX_MOVEJ_GELENK_GRAD}°)")
        return False
    return True


def greif_plan(griff, q_ueber_kiste, tcp):
    """Plan: über dem Griff (ANFAHRT_MM), Griff, HUB_MM hoch. Gleiche Prüfungen wie das Hauptprogramm."""
    p = Plan(griff)
    g = p.gruende
    p.T_griff = griff.T_base_tcp
    p.T_ueber_griff = verschoben(p.T_griff, dz=config.ANFAHRT_MM)
    p.T_vor = verschoben(p.T_griff, dz=HUB_MM)                     # hier: Pose nach dem Hochfahren
    p.q_ueber_griff = ik_naechste(p.T_ueber_griff, q_ueber_kiste, tcp)
    if p.q_ueber_griff is None:
        g.append("keine IK: über dem Griff")
        return p
    if not movej_pruefen(q_ueber_kiste, p.q_ueber_griff, "über den Griff", g):
        return p
    p.q_griff, grund = bahn_pruefen(p.T_ueber_griff, p.T_griff, p.q_ueber_griff, tcp)
    if p.q_griff is None:
        g.append(f"runter: {grund}")
        return p
    p.q_vor, grund = bahn_pruefen(p.T_griff, p.T_vor, p.q_griff, tcp)
    if p.q_vor is None:
        g.append(f"hoch: {grund}")
        return p
    dreh = np.degrees(p.q_griff[5] - q_ueber_kiste[5])
    if abs(dreh) > config.HANDGELENK_MAX_GRAD:
        g.append(f"Handgelenk 3 dreht {dreh:.0f}° (max {config.HANDGELENK_MAX_GRAD}°)")
    if abs(np.sin(p.q_griff[4])) < np.sin(np.radians(10)):
        g.append(f"Handgelenk-Singularität (Gelenk 5 bei {np.degrees(p.q_griff[4]):.0f}°)")
    p.kosten = float(np.abs(p.q_ueber_griff - np.asarray(q_ueber_kiste)).sum())
    return p


ABLAGE_DATEI = Path(__file__).resolve().parents[1] / "ablage.json"


def anfahrt_grad(T):
    """Richtung der Werkzeugachse (waagerecht, Base, Grad) – von welcher Seite der Greifer kommt."""
    z = T[:3, 2]
    return float(np.degrees(np.arctan2(z[1], z[0])))


def ablage_aus_einlernen(weg_q, q_ablage, T_ablage, T_tcp_teil):
    """Eingelernte Ablage -> speicherbares dict. traeger_teil = Lage des Teils auf dem Dorn (Base)."""
    return {"weg_gelenke_grad": [np.round(np.degrees(q), 3).tolist() for q in weg_q],
            "ablage_gelenke_grad": np.round(np.degrees(q_ablage), 3).tolist(),
            "traeger_teil": np.round(T_ablage @ T_tcp_teil, 6).tolist(),
            "anfahrt_grad": round(anfahrt_grad(T_ablage), 2)}


RUECKZUG_HOCH_MM = 250      # nach dem Loslassen auf dem Dorn so weit senkrecht hoch, dann senkrecht stellen
NACHGRIFF_ANFAHRT_MM = 80   # senkrechter Greifer kommt so weit über dem Nachgriff an (Kamerafoto dort)
DREH_SCHRITT_GRAD = 30      # Nachdrehen in Teilschritten (movel dreht sonst evtl. den falschen Weg)
DRUECKEN_MAX_MM = 25
NACHGRIFF_ORDNER = Path(__file__).resolve().parents[2] / "vision" / "daten" / "nachgriff"


def um_z(p, grad):
    """4x4: Drehung um die senkrechte Achse durch den Punkt p (Base)."""
    w = np.radians(grad)
    D = np.eye(4)
    D[:2, :2] = [[np.cos(w), -np.sin(w)], [np.sin(w), np.cos(w)]]
    D[:3, 3] = p - D[:3, :3] @ p
    return D


def _wrap(grad):
    return (grad + 180) % 360 - 180


def ablage_laden():
    import json
    if not ABLAGE_DATEI.exists():
        return None
    d = json.loads(ABLAGE_DATEI.read_text())
    d["weg_q"] = [np.radians(q) for q in d["weg_gelenke_grad"]]
    d["q_ablage"] = np.radians(d["ablage_gelenke_grad"])
    d["T_traeger_teil"] = np.array(d["traeger_teil"])
    if "nachgriff" in d and "T_base" in d["nachgriff"]:
        d["T_nachgriff"] = np.array(d["nachgriff"]["T_base"])
    return d


def ablage_speichern(ablage):
    import json
    roh = {k: v for k, v in ablage.items() if k not in ("weg_q", "q_ablage", "T_traeger_teil", "T_nachgriff")}
    ABLAGE_DATEI.write_text(json.dumps(roh, indent=1))


def dreh_bahn(T_start, p_achse, grad, q_start, tcp):
    """Drehung um die senkrechte Achse durch p_achse in Teilschritten: (Liste der Zwischenposen, q am Ende) oder
    (None, Grund)."""
    n = max(1, int(np.ceil(abs(grad) / DREH_SCHRITT_GRAD)))
    posen, q = [], np.asarray(q_start, float)
    for i in range(1, n + 1):
        T = um_z(p_achse, grad * i / n) @ T_start
        for k in range(1, 4):                       # feiner prüfen
            q_neu = ik_naechste(um_z(p_achse, grad * (i - 1 + k / 3) / n) @ T_start, q, tcp)
            if q_neu is None:
                return None, "keine IK beim Nachdrehen"
            if np.degrees(np.abs(q_neu - q)).max() > 2 * DREH_SCHRITT_GRAD / 3 + 5:
                return None, "Gelenksprung beim Nachdrehen"
            q = q_neu
        posen.append(T)
    return posen, q


def ablage_plan(p, ablage, tcp):
    """Ablage für den Griff p: Teil so auf den Dorn stecken, dass der Greifer wie beim Einlernen ankommt
    (Nase dabei um 'nase_fehler' verdreht), dann von oben nachgreifen und zurückdrehen. Ergebnis in p.ablage."""
    T_tt = ablage["T_traeger_teil"]
    p_dorn = T_tt[:3, 3]
    T_abl0 = T_tt @ np.linalg.inv(p.griff.T_tcp_teil)
    theta = _wrap(ablage["anfahrt_grad"] - anfahrt_grad(T_abl0))    # Drehung um den Dorn, damit Anfahrt passt
    T_abl = um_z(p_dorn, theta) @ T_abl0
    T_vor = verschoben(T_abl, dz=config.DORN_HUB_MM)
    q_nah = ablage["weg_q"][-1] if ablage["weg_q"] else ablage["q_ablage"]
    q_vor = ik_naechste(T_vor, q_nah, tcp)
    if q_vor is None:
        p.gruende.append("Ablage: keine IK über dem Dorn")
        return
    kette = [p.q_vor] + list(ablage["weg_q"])                         # nach 300 mm hoch -> Zwischenpunkte
    for i, (q1, q2) in enumerate(zip(kette, kette[1:]), 1):
        if not movej_pruefen(q1, q2, f"zu Zwischenpunkt {i}", p.gruende):
            return
    if not movej_pruefen(kette[-1], q_vor, "über den Dorn", p.gruende):
        return
    q_abl, grund = bahn_pruefen(T_vor, T_abl, q_vor, tcp)
    if q_abl is None:
        p.gruende.append(f"Aufstecken: {grund}")
        return
    T_rueck = verschoben(T_abl, dz=RUECKZUG_HOCH_MM)                 # senkrecht hoch, Backen offen
    q_rueck, grund = bahn_pruefen(T_abl, T_rueck, q_abl, tcp)
    if q_rueck is None:
        p.gruende.append(f"Rückzug hoch: {grund}")
        return
    T_teil = um_z(p_dorn, theta) @ T_tt                              # Teil auf dem Dorn (Nase um theta verdreht)
    gelernt = "T_nachgriff" in ablage
    p.ablage = {"T_ablage": T_abl, "T_vor": T_vor, "q_vor": q_vor, "T_rueck": T_rueck, "T_teil": T_teil,
                "p_dorn": p_dorn, "nase_fehler_grad": theta, "nachgriff_gelernt": gelernt}
    if gelernt:                                                      # fester, eingelernter Nachgriff (Base)
        T_nach = ablage["T_nachgriff"]
        T_nach_vor = verschoben(T_nach, dz=NACHGRIFF_ANFAHRT_MM)
        q_nach_vor = ik_naechste(T_nach_vor, np.radians(ablage["nachgriff"]["gelenke_grad"]), tcp)
        if q_nach_vor is None:
            p.gruende.append("Nachgriff: keine IK über dem Teil")
            return
        if not movej_pruefen(q_rueck, q_nach_vor, "Greifer senkrecht stellen", p.gruende):
            return
        q_nach, grund = bahn_pruefen(T_nach_vor, T_nach, q_nach_vor, tcp)
        if q_nach is None:
            p.gruende.append(f"Nachgriff runter: {grund}")
            return
        posen, q_dreh = dreh_bahn(T_nach, p_dorn, -theta, q_nach, tcp)
        if posen is None:
            p.gruende.append(f"Nachdrehen {-theta:+.0f}°: {q_dreh}")
            return
        p.ablage.update({"T_nach": T_nach, "T_nach_vor": T_nach_vor, "q_nach_vor": q_nach_vor})
    # Variante wird nach dem Griff gewählt (wenig Drehung über der Kiste); am Dorn darf das Handgelenk aber nicht
    # zu weit von der eingelernten Ablage weg sein, sonst ist der Plan ungültig und die andere Variante kommt dran
    dreh_abl = np.degrees(q_abl[5] - ablage["q_ablage"][5])
    if abs(dreh_abl) > config.HANDGELENK_MAX_GRAD:
        p.gruende.append(f"Ablage: Handgelenk 3 {dreh_abl:+.0f}° gegenüber dem Einlernen")
        return


def kandidaten(teile, kal, aufnahme, q_ueber_kiste, tcp, boden_ref=None, ablage=None):
    """(gültige Pläne, je Teil der beste; alle Griffe; alle Pläne). ablage: dann auch die Ablage prüfen."""
    from zeigetest import BODEN_TOLERANZ_MM
    gueltig, alle_griffe, alle_plaene = [], [], []
    for t in teile:
        griffe = griffe_berechnen(t, kal, aufnahme)
        if boden_ref is not None:
            for gr in griffe:
                if abs(gr.boden_z - boden_ref) > BODEN_TOLERANZ_MM:
                    gr.gruende.append(f"Boden {gr.boden_z:.0f} statt ~{boden_ref:.0f} mm")
        alle_griffe += griffe
        plaene = [greif_plan(gr, q_ueber_kiste, tcp) for gr in griffe if gr.ok]
        if ablage is not None:
            for p in plaene:
                if p.ok:
                    ablage_plan(p, ablage, tcp)
        alle_plaene += plaene
        ok = [p for p in plaene if p.ok]
        if ok:
            gueltig.append(min(ok, key=lambda p: p.kosten))
    return gueltig, alle_griffe, alle_plaene


def tasten_verfahren(robot, titel, grenze, nur_z=False, taste_lesen=None):
    """Roboter per Tasten verfahren (Werkzeug senkrecht): a/d = Werkzeug-Y (Schließrichtung), w/s = Werkzeug-X,
    r/f = höher/tiefer, j/l = um z drehen, +/- = Schritt. Enter = fertig (True), q = abbrechen (False).
    grenze(T_neu) -> (ok, Grund)."""
    import zeigetest as zt
    taste_lesen = taste_lesen or zt._taste_lesen
    s = 2
    erlaubt = "rf" if nur_z else "adwsrfjl"
    print(f"\n  {titel}\n    " + ("r/f = höher/tiefer" if nur_z else
                                 "a/d = quer (Schließrichtung)   w/s = längs   r/f = höher/tiefer   j/l = drehen")
          + "   +/- = Schritt   Enter = passt   q = abbrechen")
    T0 = robot.T_tcp()
    while True:
        T = robot.T_tcp()
        d = T[:3, 3] - T0[:3, 3]
        print(f"\r    Verschoben x {d[0]:+6.1f}  y {d[1]:+6.1f}  z {d[2]:+6.1f} mm, gedreht "
              f"{zt.gier_grad(T, T0):+5.1f}°  | Schritt {zt.SCHRITTE_MM[s]}   ", end="", flush=True)
        taste = taste_lesen()
        if taste == "\r":
            print()
            return True
        if taste == "q":
            print()
            return False
        if taste in ("+", "="):
            s = min(s + 1, len(zt.SCHRITTE_MM) - 1)
            continue
        if taste in ("-", "_"):
            s = max(s - 1, 0)
            continue
        if taste not in erlaubt:
            continue
        w = zt.SCHRITTE_MM[s]
        x, y = T[:3, 0].copy(), T[:3, 1].copy()
        x[2] = y[2] = 0.0
        x, y = x / (np.linalg.norm(x) or 1), y / (np.linalg.norm(y) or 1)
        T_neu = T.copy()
        if taste in "jl":
            T_neu = zt.drehen_um_z(T, w if taste == "j" else -w)
        else:
            T_neu[:3, 3] += {"a": -y, "d": y, "w": x, "s": -x, "r": np.array([0, 0, 1.0]),
                             "f": np.array([0, 0, -1.0])}[taste] * w
        ok, grund = grenze(T_neu)
        if not ok:
            print(f"\n    nicht gefahren: {grund}")
            continue
        robot.move_l_matrix(T_neu, speed=0.1)
        zt._tasten_leeren()


MAX_NEIGUNG_FREEDRIVE_GRAD = 15


def senkrecht(T):
    """T mit exakt senkrecht nach unten zeigendem Werkzeug; Position und Drehung um z bleiben."""
    x = T[:3, 0].copy()
    x[2] = 0.0
    if np.linalg.norm(x) < 1e-6:                    # Werkzeug-x fast senkrecht: y nehmen
        y = T[:3, 1].copy()
        y[2] = 0.0
        x = np.cross(y, [0, 0, -1.0])
    x /= np.linalg.norm(x)
    z = np.array([0, 0, -1.0])
    T2 = np.eye(4)
    T2[:3, 0], T2[:3, 1], T2[:3, 2], T2[:3, 3] = x, np.cross(z, x), z, T[:3, 3]
    return T2


def nachgriff_zeigen(robot, T_teil, p_dorn, frage):
    """Freedrive: Greifer von Hand an den Nachgriff führen, dann exakt senkrecht ausrichten. False bei Abbruch."""
    robot.freedrive_an()
    try:
        a = input("\n  FREEDRIVE AN – Greifer von Hand senkrecht über das Teil führen, Backen offen mittig um das "
                  "obere Ende (Kopf).\n  Enter = Position übernehmen, q = abbrechen > ").strip().lower()
    finally:
        robot.freedrive_aus()
        print("  Freedrive aus.")
    if a == "q":
        return False
    T = robot.T_tcp()
    neigung = float(np.degrees(np.arccos(np.clip(-T[2, 2], -1, 1))))
    abstand = float(np.linalg.norm(T[:2, 3] - p_dorn[:2]))
    print(f"  Übernommen: TCP {fmt(T[:3, 3])} mm, Werkzeug {neigung:.1f}° geneigt, {abstand:.1f} mm neben der "
          f"Dornachse, {T[2, 3] - p_dorn[2]:+.1f} mm über dem Ablage-Griffpunkt")
    if neigung > MAX_NEIGUNG_FREEDRIVE_GRAD:
        print(f"  Zu schief (mehr als {MAX_NEIGUNG_FREEDRIVE_GRAD}°) – bitte nochmal, Greifer senkrechter halten.")
        return nachgriff_zeigen(robot, T_teil, p_dorn, frage)
    if abstand > 30:
        print("  Hinweis: mehr als 30 mm neben der Dornachse – sitzt das Teil wirklich dort?")
    if neigung > 0.5:
        if frage(f"Nächste Fahrt: exakt senkrecht ausrichten ({neigung:.1f}°)  (Enter = ja, q = abbrechen)",
                 ("", "q")) == "q":
            return False
        robot.move_l_matrix(senkrecht(T), speed=0.1)
    return True


def nase_kamera(quelle, kal, robot, ablage, a):
    """Foto aus der senkrechten Pose: Kopf und Nase des Teils auf dem Dorn suchen -> nötige Drehung um z (Grad,
    damit die Nase wie beim Einlernen steht) oder None. Bild wird in vision/daten/nachgriff/ gespeichert."""
    import time
    import cv2
    import vision_config
    from bin_picking import zeigefoto
    try:
        aufn = quelle.vision.kamera.aufnahme()
        T_bk = zeigefoto.kamera_pose(kal.T, np.radians(kal.fotopose_grad), np.radians(robot.joints()))
        r = quelle.vision.modell.predict(aufn.farbe, conf=0.2, verbose=False)[0]
    except Exception as e:   # noqa: BLE001  (Prüfung darf den Ablauf nicht abbrechen)
        print(f"  Kamera-Prüfung fehlgeschlagen: {e}")
        return None
    p_dorn = a["p_dorn"]
    z_kopf = p_dorn[2] + vision_config.TEIL_LAENGE_MM - config.GRIFF_ABSTAND_FUSS_MM
    z_nase = p_dorn[2] - config.GRIFF_ABSTAND_FUSS_MM
    uv_dorn = zeigefoto.projizieren(T_bk, aufn.intr, [p_dorn[0], p_dorn[1], z_kopf])
    bild = aufn.farbe.copy()
    cv2.drawMarker(bild, tuple(int(v) for v in uv_dorn), (0, 255, 255), cv2.MARKER_CROSS, 30, 2)
    beste = None
    if r.keypoints is not None:
        for box, kp in zip(r.boxes.xyxy.cpu().numpy(), r.keypoints.data.cpu().numpy()):
            if kp[0, 2] < 0.5 or kp[2, 2] < 0.5:                      # Kopf und Nase nötig
                continue
            d = np.linalg.norm(np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2]) - uv_dorn)
            if beste is None or d < beste[0]:
                beste = (d, kp)
    winkel = None
    if beste is not None:
        kp = beste[1]
        kopf = zeigefoto.strahl_auf_ebene(T_bk, aufn.intr, kp[0, :2], z_kopf)
        nase = zeigefoto.strahl_auf_ebene(T_bk, aufn.intr, kp[2, :2], z_nase)
        if kopf is not None and nase is not None:
            n = (nase - kopf)[:2]
            soll = ablage["T_traeger_teil"][:2, 1]                   # Nase-Richtung beim Einlernen
            if np.linalg.norm(n) > 1e-6 and np.linalg.norm(soll) > 1e-6:
                winkel = float(np.degrees(np.arctan2(n[0] * soll[1] - n[1] * soll[0], n @ soll)))
        for i, farbe in ((0, (0, 0, 255)), (2, (255, 0, 255))):
            cv2.circle(bild, (int(kp[i, 0]), int(kp[i, 1])), 8, farbe, -1)
    NACHGRIFF_ORDNER.mkdir(parents=True, exist_ok=True)
    name = time.strftime("%Y%m%d_%H%M%S")
    cv2.imwrite(str(NACHGRIFF_ORDNER / f"{name}.png"), bild)
    print(f"  Kamera: {'Nase gefunden' if winkel is not None else 'Kopf/Nase nicht erkannt'} "
          f"(Bild: vision/daten/nachgriff/{name}.png)")
    return winkel


def nachgriff_speichern(robot, ablage, p_dorn):
    T = robot.T_tcp()
    druck_alt = ablage.get("nachgriff", {}).get("druecken_mm")
    ablage["nachgriff"] = {"T_base": np.round(T, 6).tolist(),
                           "gelenke_grad": np.round(robot.joints(), 3).tolist()}
    if druck_alt is not None:
        ablage["nachgriff"]["druecken_mm"] = druck_alt
    ablage["T_nachgriff"] = T
    ablage_speichern(ablage)
    print(f"  Nachgriff gespeichert: TCP {fmt(T[:3, 3])} mm (Base), "
          f"{np.linalg.norm(T[:2, 3] - p_dorn[:2]):.1f} mm neben der Dornachse.")


def nachgreifen(robot, plan, ablage, frage, quelle=None, kal=None):
    """Senkrechter Greifer am Teil auf dem Dorn. Gelernt: steht über dem Nachgriff (Foto), fährt runter.
    Ungelernt: sofort Freedrive, von Hand zeigen, senkrecht ausrichten, speichern (Foto). Dann Nase prüfen,
    greifen, um z zurückdrehen, runterdrücken (beim ersten Mal per Tasten). False bei Abbruch."""
    a = plan.ablage
    p_dorn, T_teil = a["p_dorn"], a["T_teil"]
    kamera_ok = quelle is not None and kal is not None and hasattr(quelle, "vision")
    winkel_kamera = None
    if a["nachgriff_gelernt"]:
        if kamera_ok:
            winkel_kamera = nase_kamera(quelle, kal, robot, ablage, a)
        if frage("Nächste Fahrt: runter zum Nachgriff  (Enter = ja, q = abbrechen)", ("", "q")) == "q":
            return False
        robot.move_l_matrix(a["T_nach"], speed=LINEAR_SPEED)
        neu_zeigen = frage("Nachgriff passt?  (Enter = greifen, k = per Freedrive neu zeigen)", ("", "k")) == "k"
    else:
        neu_zeigen = True
    if neu_zeigen:
        if not nachgriff_zeigen(robot, T_teil, p_dorn, frage):
            return False
        nachgriff_speichern(robot, ablage, p_dorn)
        if kamera_ok and winkel_kamera is None:
            winkel_kamera = nase_kamera(quelle, kal, robot, ablage, a)
    winkel = -a["nase_fehler_grad"]
    if winkel_kamera is not None:
        print(f"  Nachdrehen laut Kamera {winkel_kamera:+.0f}°, laut Erkennung in der Kiste {winkel:+.0f}°")
        if frage("Welchen Wert?  (Enter = Kamera, k = Kiste)", ("", "k")) == "":
            winkel = winkel_kamera
    mm = config.NACHGRIFF_OEFFNUNG_MM
    prozent = 100.0 * (1 - mm / config.GREIFER_HUB_MM)
    if not config.GREIFER_POSITION_BEFEHL and not robot.is_sim:
        print(f"  Greifer darf hier nur auf {mm} mm zufahren, aber config.GREIFER_POSITION_BEFEHL ist nicht gesetzt "
              "(erst tests/greifer_position_test.py). Abbruch vor dem Schließen.")
        return False
    if frage(f"Nächste Fahrt: Greifer auf {mm:.0f} mm zufahren  (Enter = ja, q = abbrechen)", ("", "q")) == "q":
        return False
    robot.greifer_prozent(prozent)
    a["greifer_zu"] = True                                   # für die Abfrage am Ende bei Abbruch
    if frage(f"Nächste Fahrt: um z nachdrehen ({winkel:+.0f}°)  (Enter = ja, q = abbrechen)", ("", "q")) == "q":
        return False
    posen, grund = dreh_bahn(robot.T_tcp(), p_dorn, winkel, np.radians(robot.joints()), robot.tcp)
    if posen is None:
        print(f"  Nachdrehen nicht möglich: {grund}")
        return False
    for T in posen:
        robot.move_l_matrix(T, speed=LINEAR_SPEED)
    druck = ablage.get("nachgriff", {}).get("druecken_mm")
    T_oben = robot.T_tcp()
    if druck is None:
        def grenze_druck(T):
            if T[2, 3] > T_oben[2, 3] + 1:
                return False, "höher als der Start"
            if T_oben[2, 3] - T[2, 3] > DRUECKEN_MAX_MM:
                return False, f"mehr als {DRUECKEN_MAX_MM} mm"
            return True, ""
        if not tasten_verfahren(robot, "RUNTERDRÜCKEN JUSTIEREN: mit f runter, bis das Teil ganz sitzt, dann Enter",
                                grenze_druck, nur_z=True):
            return False
        ablage.setdefault("nachgriff", {})["druecken_mm"] = round(float(T_oben[2, 3] - robot.T_tcp()[2, 3]), 1)
        ablage_speichern(ablage)
        print(f"  Runterdrücken gespeichert: {ablage['nachgriff']['druecken_mm']} mm")
    else:
        if frage(f"Nächste Fahrt: {druck:.0f} mm runterdrücken  (Enter = ja, q = abbrechen)", ("", "q")) == "q":
            return False
        robot.move_l_matrix(verschoben(T_oben, dz=-druck), speed=config.AUFSTECK_SPEED)
    return True


def ablage_einlernen(robot, plan):
    """Freedrive: Zwischenpunkte (Enter) und Ablage auf dem Dorn (a) von Hand. Speichert ablage.json.
    Rückgabe: Liste der Zwischenpunkte (q) oder None bei Abbruch. Roboter steht danach auf der Ablage."""
    import json
    import time
    robot.freedrive_an()
    print("\n  FREEDRIVE AN – Arm von Hand führen.\n"
          "    Enter = Zwischenpunkt speichern   a = Ablage speichern (Teil sitzt richtig auf dem Dorn, letzter Punkt)\n"
          "    u = letzten Zwischenpunkt löschen   q = abbrechen (nichts speichern)\n"
          "  Tipp: letzter Zwischenpunkt 10-15 cm über dem Dorn, dann aufstecken und a.")
    weg = []
    try:
        while True:
            a = input(f"  [{len(weg)} Zwischenpunkte] > ").strip().lower()
            if a == "q":
                print("  abgebrochen, nichts gespeichert.")
                return None
            if a == "u":
                if weg:
                    weg.pop()
                continue
            q = np.radians(robot.joints())
            if a == "a":
                break
            if a == "":
                weg.append(q)
                print(f"  Zwischenpunkt {len(weg)}: TCP {fmt(robot.T_tcp()[:3, 3])} mm")
    finally:
        robot.freedrive_aus()
        print("  Freedrive aus.")
    T_abl = robot.T_tcp()
    d = ablage_aus_einlernen(weg, q, T_abl, plan.griff.T_tcp_teil)
    d.update({"datum": time.strftime("%Y-%m-%d %H:%M"), "griff_abstand_fuss_mm": config.GRIFF_ABSTAND_FUSS_MM,
              "greifer_tcp": list(config.GREIFER_TCP)})
    ABLAGE_DATEI.write_text(json.dumps(d, indent=1))
    print(f"  Ablage gespeichert ({len(weg)} Zwischenpunkte, Anfahrt {d['anfahrt_grad']:.0f}°): {ABLAGE_DATEI.name}")
    if not weg:
        print("  Hinweis: keine Zwischenpunkte – beim Ablegen geht es direkt von oben über der Kiste zum Dorn.")
    return weg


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
    from zeigetest import boden_kalibrierung
    import kamera as km

    einlernen, ablegen = "--einlernen" in sys.argv, "--ablegen" in sys.argv
    if einlernen and ablegen:
        print("Entweder --einlernen oder --ablegen.")
        return
    ablage = ablage_laden() if ablegen else None
    if ablegen and ablage is None:
        print(f"Keine Ablage eingelernt ({ABLAGE_DATEI.name}) – erst mit --einlernen.")
        return
    if ablage is not None and ablage.get("griff_abstand_fuss_mm") != config.GRIFF_ABSTAND_FUSS_MM:
        print(f"Hinweis: Ablage mit Griffabstand {ablage.get('griff_abstand_fuss_mm')} mm eingelernt, jetzt "
              f"{config.GRIFF_ABSTAND_FUSS_MM} mm – Teil sitzt dann entsprechend anders auf dem Dorn.")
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
    quelle = LabelQuelle() if "--labels" in sys.argv else LiveQuelle()
    modus = "Ablage einlernen (Freedrive)" if einlernen else "greifen und auf den Dorn stecken" if ablegen \
        else "greifen, Fotopose"
    print(f"\nGREIFTEST ({modus}): {HUB_MM} mm hoch nach dem Greifen. Griff {config.GRIFF_ABSTAND_FUSS_MM:.0f} mm "
          f"vom Fuß, Geschwindigkeit {robot.speed_factor:.0%}. Hand am Not-Aus!")

    def zeigen(bild):
        km.anzeigen(FENSTER, bild)
        cv2.waitKey(1)

    greifer_zu = False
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
                plaene, alle_griffe, alle_plaene = kandidaten(teile, kal, aufnahme, q_ueber_kiste, tcp, boden_ref,
                                                              ablage)
                print(f"{len(teile)} Teile, {len(plaene)} greifbar")
                if not plaene:
                    for t in teile[:6]:
                        gruende = teil_pruefen(t) or [g for gr in alle_griffe if gr.teil is t for g in gr.gruende] \
                            or [g for p in alle_plaene if p.griff.teil is t for g in p.gruende]
                        print(f"  {t.lage}: {', '.join(dict.fromkeys(gruende)) or '?'}")
                    zeigen(vorschau.zeichnen(aufnahme, teile, alle_griffe, alle_plaene, None, kal,
                                             ["Nichts greifbar - Teile umlegen"]))
                    continue
                for plan in plaene:
                    zeigen(vorschau.zeichnen(aufnahme, teile, alle_griffe, [], plan, kal,
                                             ["Enter = greifen, n = naechstes Teil, q = neues Foto"]))
                    g = plan.T_griff[:3, 3]
                    print(f"Teil {plan.griff.teil.lage}: Griffpunkt {fmt(g)} mm (Boden {plan.griff.boden_z:.0f}), "
                          f"Variante {plan.griff.variante}°")
                    antwort = _frage("Enter = greifen, n = nächstes Teil, q = neues Foto")
                    if antwort == "q":
                        break
                    if antwort == "n":
                        continue
                    fahrten = [
                        ("greifer_auf", lambda: robot.greifer_auf(), "Greifer auf"),
                        ("kiste", lambda: robot.move_j_rad(q_ueber_kiste), "über die Kiste"),
                        ("ueber", lambda: robot.move_j_rad(plan.q_ueber_griff),
                         f"über den Griff ({config.ANFAHRT_MM:.0f} mm)"),
                        ("runter", lambda: robot.move_l_matrix(plan.T_griff, speed=LINEAR_SPEED), "runter zum Griff"),
                        ("zu", lambda: robot.greifer_zu(), "Greifer zu"),
                        ("hoch", lambda: robot.move_l_matrix(plan.T_vor, speed=LINEAR_SPEED), f"{HUB_MM} mm hoch"),
                    ]
                    if ablegen:
                        a = plan.ablage
                        weg = ablage["weg_q"]
                        fahrten += [("weg", (lambda q: lambda: robot.move_j_rad(q))(q), f"Zwischenpunkt {i}")
                                    for i, q in enumerate(weg, 1)]
                        fahrten += [
                            ("dorn", lambda: robot.move_j_rad(a["q_vor"]),
                             f"über den Dorn ({config.DORN_HUB_MM:.0f} mm; Nase noch {a['nase_fehler_grad']:+.0f}° "
                             "verdreht)"),
                            ("aufstecken", lambda: robot.move_l_matrix(a["T_ablage"], speed=config.AUFSTECK_SPEED),
                             "aufstecken"),
                            ("auf", lambda: robot.greifer_auf(), "Greifer auf (Teil bleibt auf dem Dorn)"),
                            ("rueck", lambda: robot.move_l_matrix(a["T_rueck"], speed=LINEAR_SPEED),
                             f"Rückzug {RUECKZUG_HOCH_MM} mm senkrecht hoch")]
                        if a["nachgriff_gelernt"]:
                            fahrten += [("kippen", lambda: robot.move_j_rad(a["q_nach_vor"]),
                                         f"Greifer senkrecht, {NACHGRIFF_ANFAHRT_MM} mm über den Nachgriff (Foto)"),
                                        ("nachgriff", None, "Nase mit der Kamera prüfen")]
                        else:
                            fahrten += [("nachgriff", None, "FREEDRIVE: Nachgriff von Hand zeigen")]
                        fahrten += [
                            ("los", lambda: robot.greifer_auf(), "Greifer auf"),
                            ("hoch2", lambda: robot.move_l_matrix(verschoben(robot.T_tcp(), dz=NACHGRIFF_ANFAHRT_MM),
                                                                  speed=LINEAR_SPEED),
                             f"{NACHGRIFF_ANFAHRT_MM} mm hoch")]
                        fahrten += [("zurueck", (lambda q: lambda: robot.move_j_rad(q))(q), f"zurück Zwischenpunkt {i}")
                                    for i, q in reversed(list(enumerate(weg, 1)))]
                        fahrten += [("foto", lambda: robot.move_j_rad(q_foto), "in die Fotopose")]
                    elif not einlernen:
                        fahrten += [("foto", lambda: robot.move_j_rad(q_foto), "in die Fotopose (Teil wird gehalten)")]
                    erledigt = []
                    for name, fahrt, text in fahrten:
                        if _frage(f"Nächste Fahrt: {text}  (Enter = ja, q = abbrechen)", ("", "q")) == "q":
                            break
                        if name == "nachgriff":
                            ok = nachgreifen(robot, plan, ablage, _frage,
                                             quelle if isinstance(quelle, LiveQuelle) else None, kal)
                            greifer_zu = plan.ablage.get("greifer_zu", False)   # nur wenn wirklich geschlossen
                            if not ok:
                                print("  Nachgreifen abgebrochen – Roboter bleibt stehen.")
                                break
                            erledigt.append(name)
                            continue
                        fahrt()
                        erledigt.append(name)
                        if name == "zu":
                            greifer_zu = True
                        if name in ("auf", "los"):
                            greifer_zu = False
                    if einlernen and erledigt and erledigt[-1] == "hoch":
                        weg = ablage_einlernen(robot, plan)
                        if weg is not None:
                            if _frage("Greifer öffnen? Teil bleibt auf dem Dorn  (Enter = ja)", ("",)) == "":
                                robot.greifer_auf()
                                greifer_zu = False
                            schritte = [(lambda: robot.move_l_matrix(verschoben(robot.T_tcp(), dz=config.RUECKZUG_MM),
                                                                     speed=LINEAR_SPEED),
                                         f"Rückzug {config.RUECKZUG_MM:.0f} mm hoch")]
                            schritte += [((lambda q: lambda: robot.move_j_rad(q))(q), f"zurück Zwischenpunkt {i}")
                                         for i, q in reversed(list(enumerate(weg, 1)))]
                            schritte += [(lambda: robot.move_j_rad(q_foto), "in die Fotopose")]
                            for fahrt, text in schritte:
                                if _frage(f"Nächste Fahrt: {text}  (Enter = ja, q = abbrechen)", ("", "q")) == "q":
                                    print("  Roboter steht, wo er ist – am Pendant wegfahren.")
                                    break
                                fahrt()
                        else:
                            print("  Roboter steht, wo ihr ihn hingeführt habt – am Pendant oder neu starten.")
                    elif "hoch" in erledigt and "foto" not in erledigt:
                        print("  Abgebrochen nach dem Hochfahren – Roboter bleibt stehen.")
                    if "foto" in erledigt and not ablegen:
                        print(f"  In der Fotopose, Teil im Greifer. TCP {fmt(robot.T_tcp()[:3, 3])} mm")
                        if _frage("Enter = Greifer öffnen (Teil fällt in die Kiste)", ("",)) == "":
                            robot.greifer_auf()
                            greifer_zu = False
                    elif "ueber" in erledigt and "hoch" not in erledigt:
                        # abgebrochen über/am Griff: senkrecht hoch auf Anfahrhöhe, dann über die Kiste
                        print("→ abgebrochen: senkrecht hoch und über die Kiste")
                        T_hoch = robot.T_tcp()
                        T_hoch[2, 3] = max(T_hoch[2, 3], plan.T_ueber_griff[2, 3])
                        robot.move_l_matrix(T_hoch, speed=LINEAR_SPEED)
                        robot.move_j_rad(q_ueber_kiste)
                    if greifer_zu and _frage("Greifer ist zu. Öffnen?  (Enter = ja, n = nein)", ("", "n")) == "":
                        robot.greifer_auf()
                        greifer_zu = False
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
