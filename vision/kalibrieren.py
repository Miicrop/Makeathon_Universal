"""Kalibrierung Kamera -> Roboterbasis durch Antippen von Markern (für EINE feste Fotoposition).

Vorbereitung
- marker_a4.pdf drucken (100 %), Marker auf eine steife Platte kleben, in die Kiste legen:
  einige auf den Boden, einige 5–10 cm erhöht (Klötze), über die ganze Fläche verteilt. Festkleben!
- Antipp-Spitze am Roboter, TCP am Pendant auf die Spitze eingestellt.

Ablauf (Start mit ▶; Argumente wie bei robotik: sim | real | IP, optional --manuell, --pruefen)
1. Roboter in die Fotoposition fahren -> Leertaste: Foto, Marker werden gesucht und in 3D vermessen.
2. Für jeden Marker (gelb markiert) die Spitze auf die Pfeil-Ecke fahren -> Enter übernimmt die TCP-Position
   (s = Marker überspringen, u = letzten Punkt zurücknehmen). Platte dabei nicht verschieben!
3. Nach dem letzten Marker (oder f bei >= 3 Punkten) wird gerechnet und gespeichert. Restfehler pro Punkt
   in mm wird angezeigt.
4. Prüfen: Roboter zurück in die Fotoposition -> Leertaste (neues Foto). Dann die Spitze auf eine beliebige
   Markerecke fahren (am besten eine OHNE Pfeil, die ist unabhängig) -> t zeigt die Abweichung in mm.

--manuell: ohne ur_rtde; die TCP-Position wird vom Pendant abgelesen und in der Konsole eingegeben
           (Pendant muss die Position im Koordinatensystem „Base“ anzeigen).
--pruefen: vorhandene Kalibrierung laden und direkt Schritt 4.
--neu-rechnen: gespeicherte Punkte neu auswerten (ohne Kamera/Roboter, ohne neu anzutippen).

Verwendung im Code:
    from kalibrieren import Kalibrierung
    k = Kalibrierung.laden()
    p_base = k.punkt(teil.pos_mm)          # mm, Roboterbasis
    R_base = k.rotation(teil.R)
    k.pruefe_fotopose(gelenke_grad)        # Fehler, wenn der Roboter nicht in der Fotopose steht
"""
import json
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

import vision_config as config
from kamera import Kamera, anzeigen, deprojizieren, punkt_3d

FENSTER = "Kalibrierung"
GELB, GRUEN, ROT, OFFEN = (0, 220, 255), (0, 200, 0), (0, 0, 255), (255, 0, 255)


# --- Ergebnis laden / anwenden -----------------------------------------------
@dataclass
class Kalibrierung:
    T: np.ndarray                    # 4x4, mm: p_base = T @ [p_kamera, 1] (3x3-Teil = Skala * Rotation)
    fotopose_grad: list | None       # Gelenkwinkel der Fotopose (None = unbekannt, manuell kalibriert)
    rms_mm: float

    @classmethod
    def laden(cls, datei=None):
        datei = Path(datei or config.KALIBRIERUNG)
        if not datei.exists():
            raise RuntimeError(f"Keine Kalibrierung gefunden ({datei}). Erst kalibrieren.py ausführen.")
        d = json.loads(datei.read_text())
        return cls(np.array(d["T_base_kamera"]), d.get("fotopose_gelenke_grad"), d["rms_mm"])

    def punkt(self, p_kamera_mm):
        """3D-Punkt (mm) Kamerasystem -> Roboterbasis (mm)."""
        return self.T[:3, :3] @ np.asarray(p_kamera_mm, float) + self.T[:3, 3]

    def rotation(self, R_kamera):
        """Ausrichtung (3x3) Kamerasystem -> Roboterbasis."""
        M = self.T[:3, :3]
        return (M / np.cbrt(np.linalg.det(M))) @ np.asarray(R_kamera, float)   # evtl. Skala herausrechnen

    def pruefe_fotopose(self, gelenke_grad):
        """Die Kalibrierung gilt nur in der Fotopose: Abweichung prüfen, sonst Fehler."""
        if self.fotopose_grad is None:
            return
        d = (np.subtract(gelenke_grad, self.fotopose_grad) + 180) % 360 - 180   # volle Umdrehungen egal
        abw = float(np.max(np.abs(d)))
        if abw > config.MAX_GELENK_ABWEICHUNG:
            raise RuntimeError(f"Roboter steht nicht in der Fotopose der Kalibrierung (Abweichung {abw:.2f}°). "
                               "Erst in die Fotopose fahren.")


# --- Mathematik -----------------------------------------------------------------
def starre_transformation(p_kam, p_base):
    """Kabsch: R, t mit p_base ≈ R @ p_kam + t (beide N x 3, N >= 3, nicht auf einer Linie)."""
    a, b = np.asarray(p_kam, float), np.asarray(p_base, float)
    ca, cb = a.mean(0), b.mean(0)
    U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])   # keine Spiegelung
    R = Vt.T @ D @ U.T
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, cb - R @ ca
    return T


def aehnliche_transformation(p_kam, p_base):
    """Wie starre_transformation, zusätzlich mit einem Skalierungsfaktor s (Umeyama):
    p_base ≈ s * R @ p_kam + t. Gleicht einen kleinen Maßstabsfehler der Kameratiefe aus."""
    a, b = np.asarray(p_kam, float), np.asarray(p_base, float)
    ca, cb = a.mean(0), b.mean(0)
    U, S, Vt = np.linalg.svd((a - ca).T @ (b - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    skala = np.trace(np.diag(S) @ D) / np.sum((a - ca) ** 2)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = skala * R, cb - skala * R @ ca
    return T, float(skala)


def ebene_anpassen(punkte):
    """Ebene durch Punkte (N x 3): (Schwerpunkt, Normale). Ein Durchgang Ausreißer (> 3 mm) entfernen."""
    for _ in range(2):
        c = punkte.mean(0)
        n = np.linalg.svd(punkte - c)[2][2]
        abstand = np.abs((punkte - c) @ n)
        gut = abstand < 3.0
        if gut.sum() < 30 or gut.all():
            break
        punkte = punkte[gut]
    return c, n


def ecke_3d(ecken_px, tiefe, intr, index=0):
    """3D-Punkt (mm, Kamerasystem) der Antipp-Ecke eines Markers.

    Statt der Tiefe genau an der Ecke (Kante, evtl. Klotzrand) wird eine Ebene durch die Tiefe INNERHALB
    des Markers gelegt und der Sehstrahl durch die Ecke mit ihr geschnitten -> subpixelgenau, rauscharm.
    """
    if tiefe is None or intr is None:
        return None
    maske = np.zeros(tiefe.shape, np.uint8)
    mitte = ecken_px.mean(0)
    innen = mitte + 0.85 * (ecken_px - mitte)                  # Rand meiden
    cv2.fillPoly(maske, [np.round(innen).astype(np.int32)], 1)
    v, u = np.nonzero((maske > 0) & (tiefe > 0))
    if len(u) < 50:
        return None
    z = tiefe[v, u].astype(float)
    pts = np.stack([(u - intr["ppx"]) / intr["fx"] * z, (v - intr["ppy"]) / intr["fy"] * z, z], 1)
    c, n = ebene_anpassen(pts)
    eu, ev = ecken_px[index]
    strahl = np.array([(eu - intr["ppx"]) / intr["fx"], (ev - intr["ppy"]) / intr["fy"], 1.0])
    nenner = n @ strahl
    if abs(nenner) < 1e-6:
        return None
    return strahl * (n @ c) / nenner


def marker_finden(farbe):
    """{id: 4x2 Eckpunkte (px)}; Ecke 0 = Antipp-Ecke (oben links auf dem Ausdruck)."""
    woerterbuch = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, config.MARKER_DICT))
    param = cv2.aruco.DetectorParameters()
    param.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    ecken, ids, _ = cv2.aruco.ArucoDetector(woerterbuch, param).detectMarkers(
        cv2.cvtColor(farbe, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return {}
    return {int(i): e.reshape(4, 2) for i, e in sorted(zip(ids.ravel(), ecken))}


# --- Roboter (nur lesen) -------------------------------------------------------
class RoboterLesen:
    """Liest TCP-Position (mm, Base) und Gelenkwinkel; ohne Verbindung: Eingabe in der Konsole."""

    def __init__(self, manuell):
        self.rr = None
        if manuell:
            print("Manueller Modus: TCP-Position wird vom Pendant abgelesen (Koordinatensystem Base!).")
            return
        sys.path.insert(0, str(config.ORDNER.parent / "robotik"))
        try:
            from rtde_receive import RTDEReceiveInterface
            from ur.robot import resolve_ip
            ip = resolve_ip()
            print(f"Verbinde (nur lesen) mit {ip} ...")
            self.rr = RTDEReceiveInterface(ip)
            print("Roboter verbunden.")
        except Exception as e:   # noqa: BLE001 – jede Verbindungsstörung -> manuell weiter
            print(f"Keine Verbindung zum Roboter ({e}).\n-> Manueller Modus: Werte vom Pendant eingeben "
                  "(Koordinatensystem Base).")

    def daten_aktuell(self):
        """True, wenn der RTDE-Datenstrom läuft (Zeitstempel zählt hoch). Hängt er, wird neu verbunden.

        ur_rtde liefert bei einem hängenden Strom ohne Fehlermeldung immer den letzten Wert weiter –
        z. B. nachdem am Pendant Freedrive/Bewegen umgeschaltet wurde.
        """
        for versuch in range(3):
            try:
                t0 = self.rr.getTimestamp()
                time.sleep(0.1)
                if self.rr.isConnected() and self.rr.getTimestamp() > t0:
                    return True
                print("  Roboterdaten hängen (Zeitstempel steht) -> verbinde neu ...")
                self.rr.reconnect()
                time.sleep(0.5)
            except RuntimeError as e:
                print(f"  Neuverbinden fehlgeschlagen ({e}).")
                time.sleep(0.5)
        return False

    def live_text(self):
        """Kurztext mit der aktuellen TCP-Position für die Anzeige (ohne Prüfung, schnell)."""
        if self.rr is None:
            return "manuell: Position vom Pendant (Base) eingeben"
        p = np.array(self.rr.getActualTCPPose()[:3]) * 1000
        return f"TCP live: x {p[0]:.1f}  y {p[1]:.1f}  z {p[2]:.1f} mm   (t = {self.rr.getTimestamp():.1f} s)"

    def tcp(self):
        """(Position mm, Rotationsvektor rad oder None) des TCP in Base; None bei Abbruch."""
        if self.rr is not None:
            if self.daten_aktuell():
                pose = self.rr.getActualTCPPose()
                return np.array(pose[:3]) * 1000, np.array(pose[3:])
            print("  Keine aktuellen Roboterdaten -> Position bitte vom Pendant ablesen.")
        while True:
            text = input("  TCP-Position vom Pendant „x y z“ in mm (leer = abbrechen): ").replace(",", " ")
            if not text.strip():
                return None
            try:
                werte = [float(w) for w in text.split()]
                if len(werte) == 3:
                    return np.array(werte), None
            except ValueError:
                pass
            print("  Bitte drei Zahlen, z. B.: -412.5 133.0 85.2")

    def gelenke_grad(self):
        return None if self.rr is None else list(np.degrees(self.rr.getActualQ()))


# --- Anzeige -------------------------------------------------------------------
def zeichnen(farbe, marker, p_kam, aktuell=None, fertig=(), fehler=None, zeilen=()):
    bild = farbe.copy()
    for mid, e in marker.items():
        if mid == aktuell:
            col = GELB
        elif mid in fertig:
            col = GRUEN
        else:
            col = OFFEN if p_kam.get(mid) is not None else ROT
        cv2.polylines(bild, [np.round(e).astype(np.int32)], True, col, 2)
        ex, ey = np.round(e[0]).astype(int)
        cv2.circle(bild, (ex, ey), 9 if mid == aktuell else 5, col, 2)
        text = f"ID {mid}"
        if p_kam.get(mid) is None:
            text += " keine Tiefe"
        if fehler and mid in fehler:
            text += f"  {fehler[mid]:.1f} mm"
        cv2.putText(bild, text, (ex + 8, ey - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    for i, z in enumerate(zeilen):
        cv2.putText(bild, z, (10, 28 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 0), 4)
        cv2.putText(bild, z, (10, 28 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.75, GELB, 2)
    return bild


def taste():
    return cv2.waitKey(30) & 0xFF


# --- Ablauf --------------------------------------------------------------------
def foto_machen(kamera):
    """Live-Bild bis Leertaste; liefert (Aufnahme, Marker, 3D-Ecken) oder None bei q."""
    while True:
        a = kamera.bild()
        marker = marker_finden(a.farbe)
        anzeigen(FENSTER, zeichnen(a.farbe, marker, {m: 0 for m in marker}, zeilen=[
            f"{len(marker)} Marker sichtbar. Roboter in die Fotoposition -> Leertaste = Foto, q = Ende"]))
        k = taste()
        if k in (ord("q"), 27):
            return None
        if k != 32:
            continue
        print("Foto (Tiefe wird gemittelt) ...")
        a = kamera.aufnahme()
        marker = marker_finden(a.farbe)
        p_kam = {m: ecke_3d(e, a.tiefe, a.intr) for m, e in marker.items()}
        gueltig = [m for m, p in p_kam.items() if p is not None]
        print(f"  {len(marker)} Marker gefunden, {len(gueltig)} mit Tiefe: {gueltig}")
        for m in gueltig:
            print(f"    ID {m}: Kamera {np.round(p_kam[m], 1)} mm")
        if len(gueltig) < 3:
            print("  Zu wenige Marker mit Tiefe (mind. 3, besser 5–6). Marker/Licht prüfen und nochmal.")
            continue
        return a, marker, p_kam


def antippen(a, marker, p_kam, roboter):
    """Punktpaare sammeln. Liefert {id: (p_kam, p_base)} oder None bei q."""
    reihe = [m for m in marker if p_kam[m] is not None]
    paare, i = {}, 0
    print("\nJetzt die Spitze nacheinander auf die gelb markierte Ecke fahren.")
    while True:
        aktuell = reihe[i] if i < len(reihe) else None
        zeilen = ([f"Spitze auf Ecke von ID {aktuell} -> Enter   (s = ueberspringen, u = zurueck, q = Ende)"]
                  if aktuell is not None else [])
        zeilen.append(f"{len(paare)} Punkte" + ("   f = fertig rechnen" if len(paare) >= 3 else ""))
        zeilen.append(roboter.live_text())   # muss sich beim Verfahren ändern, sonst hängt die Verbindung
        anzeigen(FENSTER, zeichnen(a.farbe, marker, p_kam, aktuell, paare.keys(), zeilen=zeilen))
        if aktuell is None and len(paare) >= 3:
            return paare
        k = taste()
        if k in (ord("q"), 27):
            return None
        if k == ord("f") and len(paare) >= 3:
            return paare
        if k == ord("u") and i > 0:
            i -= 1
            paare.pop(reihe[i], None)
            print(f"  ID {reihe[i]} zurückgenommen.")
        elif k == ord("s") and aktuell is not None:
            print(f"  ID {aktuell} übersprungen.")
            i += 1
        elif k == 13 and aktuell is not None:
            tcp = roboter.tcp()
            if tcp is None:
                continue
            p_base, rotvec = tcp
            gleich = [m for m, v in paare.items() if np.linalg.norm(v[1] - p_base) < 5]
            if gleich:
                print(f"  ABGELEHNT: Position fast gleich wie bei ID {gleich[0]} ({np.round(p_base, 1)} mm). "
                      "Spitze wirklich auf die neue Ecke gefahren? Ändert sich „TCP live“ im Bild?")
                continue
            paare[aktuell] = (p_kam[aktuell], p_base, rotvec)
            print(f"  ID {aktuell}: Base {np.round(p_base, 1)} mm")
            i += 1
        elif aktuell is None and k in (13, ord("s")):
            print("  Mindestens 3 Punkte nötig – mit u zurück und weitere Marker antippen.")


def werkzeug_pruefen(a, b, rotvecs, rms_aktuell):
    """Werkzeugneigung beim Antippen prüfen und schätzen, wie weit der TCP neben der Spitze liegt.

    Sitzt der TCP nicht genau auf der Spitze, entsteht bei unterschiedlicher Neigung ein Fehler von
    Abstand × sin(Winkel) – z. B. 100 mm daneben und 15° anders geneigt -> 26 mm Fehler.
    Modell: Spitze_i = p_i + R_i @ d (d = Versatz TCP -> Spitze im Werkzeugsystem, unbekannt).
    """
    if any(r is None for r in rotvecs):
        return
    Rs = [cv2.Rodrigues(np.asarray(r, float))[0] for r in rotvecs]
    winkel = max(np.degrees(np.arccos(np.clip((np.trace(Ri.T @ Rj) - 1) / 2, -1, 1)))
                 for Ri in Rs for Rj in Rs)
    print(f"Werkzeugneigung: größter Unterschied zwischen den Punkten {winkel:.1f}°")
    if winkel < 3:
        return
    print("  Hinweis: Beim Antippen das Werkzeug möglichst immer gleich (senkrecht) halten.")
    if winkel < 8 or len(rotvecs) < 5:
        return
    d = np.zeros(3)
    for _ in range(300):
        spitze = b + np.einsum("nij,j->ni", Rs, d)
        T = starre_transformation(a, spitze)
        ziel = a @ T[:3, :3].T + T[:3, 3]
        d = np.mean([Ri.T @ (z - p) for Ri, z, p in zip(Rs, ziel, b)], axis=0)
    spitze = b + np.einsum("nij,j->ni", Rs, d)
    T = starre_transformation(a, spitze)
    rest = np.linalg.norm(a @ T[:3, :3].T + T[:3, 3] - spitze, axis=1)
    rms = np.sqrt(np.mean(rest ** 2))
    print(f"  Schätzung: Spitze liegt {np.linalg.norm(d):.0f} mm neben dem TCP (Werkzeugsystem x {d[0]:.0f}, "
          f"y {d[1]:.0f}, z {d[2]:.0f} mm). Mit dieser Korrektur wäre der RMS {rms:.1f} mm.")
    if np.linalg.norm(d) > 5 and rms < 0.6 * rms_aktuell:
        print("  -> Sehr wahrscheinlich stimmt der TCP nicht. TCP am Pendant korrigieren und neu kalibrieren.")
    else:
        print("  -> Kein Hinweis auf einen falschen TCP (die Korrektur bringt keine deutliche Verbesserung).")


def auswerten(paare):
    ids = list(paare)
    a = np.array([paare[m][0] for m in ids])
    b = np.array([paare[m][1] for m in ids])
    def restfehler(T):
        r = np.linalg.norm((a @ T[:3, :3].T + T[:3, 3]) - b, axis=1)
        return r, float(np.sqrt(np.mean(r ** 2)))

    T = starre_transformation(a, b)
    rest, rms = restfehler(T)
    if len(ids) >= 5:   # mit genug Punkten: Maßstabsfehler der Kameratiefe mit ausgleichen, wenn es sich lohnt
        T_s, skala = aehnliche_transformation(a, b)
        rest_s, rms_s = restfehler(T_s)
        print(f"\nOhne Maßstab: RMS {rms:.1f} mm. Mit Maßstab {skala:.4f} "
              f"(Kamera misst {abs(1 - skala):.1%} zu {'groß' if skala < 1 else 'klein'}): RMS {rms_s:.1f} mm")
        if 0.97 < skala < 1.03 and rms_s < 0.8 * rms:
            print("-> Maßstab wird verwendet.")
            T, rest, rms = T_s, rest_s, rms_s
    fehler = dict(zip(ids, rest))
    print("\nRestfehler pro Punkt:")
    for m in ids:
        print(f"  ID {m}: {fehler[m]:5.1f} mm")
    print(f"RMS: {rms:.1f} mm, max: {rest.max():.1f} mm")
    if len(ids) == 3:
        print("Hinweis: Mit genau 3 Punkten ist der Restfehler kaum aussagekräftig – besser 5–6 Punkte.")
    werkzeug_pruefen(a, b, [paare[m][2] for m in ids], rms)
    hoehe = np.ptp(b[:, 2])
    if hoehe < 20:
        print(f"Hinweis: Alle Punkte liegen fast auf einer Höhe ({hoehe:.0f} mm Unterschied). Für eine "
              "genaue Höhe einige Marker 5–10 cm erhöht legen.")
    if rms < 2:
        print("-> gut")
    elif rms < 4:
        print("-> brauchbar. Besser wird es mit sauberer Spitze/TCP und mehr Punkten.")
    else:
        print("-> schlecht. TCP auf der Spitze? Platte verrutscht? Richtige Ecke angetippt? Punkte mit großem "
              "Fehler mit u wiederholen bzw. neu kalibrieren.")
    return T, rms, fehler


def speichern(T, rms, paare, fehler, gelenke, a):
    config.KALIBRIERUNG.parent.mkdir(parents=True, exist_ok=True)
    daten = {
        "T_base_kamera": np.round(T, 6).tolist(),
        "einheit": "mm; p_base = T @ [x, y, z, 1] mit p im Kamerasystem (x rechts, y unten, z Blickrichtung)",
        "rms_mm": round(rms, 2),
        "fotopose_gelenke_grad": None if gelenke is None else [round(g, 3) for g in gelenke],
        "punkte": {str(m): {"kamera_mm": np.round(p[0], 2).tolist(), "base_mm": np.round(p[1], 2).tolist(),
                            "tcp_rotvec": None if p[2] is None else np.round(p[2], 5).tolist(),
                            "fehler_mm": round(float(fehler[m]), 2)} for m, p in paare.items()},
        "datum": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    config.KALIBRIERUNG.write_text(json.dumps(daten, indent=2))
    if a is not None:
        cv2.imwrite(str(config.KALIBRIERUNG.with_name("kalibrierung_foto.png")), a.farbe)
    print(f"Gespeichert: {config.KALIBRIERUNG}")
    if gelenke is None:
        print("Hinweis: Fotopose unbekannt (manueller Modus) – die Fotoposition unbedingt als feste Pose "
              "am Pendant/in poses.json speichern und immer genau diese anfahren.")


def bild_zustand(a, kal, roboter):
    """Statuszeile: Tiefe vorhanden? Roboter in der Fotopose?"""
    gueltig = a.tiefe[a.tiefe > 0] if a.tiefe is not None else np.array([])
    anteil = gueltig.size / max(1, a.farbe.shape[0] * a.farbe.shape[1])
    text = f"Tiefe gueltig {anteil:.0%}"
    if gueltig.size:
        text += f", Abstand ca. {np.median(gueltig):.0f} mm"
    if anteil < 0.3:
        text += "  -> kaum Tiefe: Kamera zu nah (< 30 cm)? Roboter in die Fotopose, dann Leertaste"
    if roboter is not None and roboter.rr is not None and kal.fotopose_grad is not None:
        try:
            kal.pruefe_fotopose(roboter.gelenke_grad())
        except RuntimeError:
            text += "  ACHTUNG: nicht in der Fotopose!"
    return text


def alle_ecken(a):
    """Alle 4 Ecken aller sichtbaren Marker in 3D (Kamerasystem): [(id, ecke, p_kam, px)]."""
    ecken = []
    for mid, e in marker_finden(a.farbe).items():
        for i in range(4):
            p = ecke_3d(e, a.tiefe, a.intr, i)
            if p is not None:
                ecken.append((mid, i, p, e[i]))
    return ecken


def ecken_test(kal, ecken, roboter):
    """Spitze steht auf einer Markerecke -> Abweichung zur Vorhersage der Kalibrierung."""
    if not ecken:
        return ["Keine Markerecken im Foto - in der Fotopose Leertaste druecken"]
    tcp = roboter.tcp()
    if tcp is None:
        return ["abgebrochen"]
    p = tcp[0]
    abst = [np.linalg.norm(kal.punkt(pk) - p) for _, _, pk, _ in ecken]
    j = int(np.argmin(abst))
    mid, i, pk, _ = ecken[j]
    if abst[j] > 30:
        return [f"Keine Markerecke in der Naehe der Spitze (naechste {abst[j]:.0f} mm entfernt)"]
    dx, dy, dz = p - kal.punkt(pk)
    art = "Pfeil-Ecke, wurde zum Kalibrieren benutzt" if i == 0 else "unabhaengige Ecke"
    print(f"  Test ID {mid} Ecke {i} ({art}): Abweichung {abst[j]:.1f} mm  "
          f"(dx {dx:.1f}, dy {dy:.1f}, dz {dz:.1f})")
    return [f"Test ID {mid} Ecke {i}: Abweichung {abst[j]:.1f} mm  (dx {dx:.1f} dy {dy:.1f} dz {dz:.1f})"]


def pruefen(kamera, kal, roboter=None):
    """Genauigkeit prüfen.

    t: Spitze auf eine beliebige Markerecke fahren, t drücken -> Abweichung in mm. Ecken ohne Pfeil sind
       unabhängig von der Kalibrierung und daher der ehrlichste Test.
    Klick: Base-Koordinaten des angeklickten Punkts.
    Leertaste: neues Foto (Roboter muss dafür in der Fotopose stehen). q: Ende.
    """
    klick = {"f": 1.0, "px": None, "neu": False}

    def maus(ereignis, x, y, *_):
        if ereignis == cv2.EVENT_LBUTTONDOWN:
            klick["px"], klick["neu"] = (x / klick["f"], y / klick["f"]), True

    print("\nPrüfen: Roboter in der Fotopose -> Leertaste (neues Foto). Dann die Spitze auf eine beliebige "
          "Markerecke fahren -> t zeigt die Abweichung in mm. Am besten Ecken OHNE Pfeil nehmen "
          "(unabhängiger Test). Klick ins Bild = Base-Koordinaten. q = Ende.")
    a = kamera.aufnahme()
    ecken = alle_ecken(a)
    cv2.namedWindow(FENSTER)
    cv2.setMouseCallback(FENSTER, maus)
    zeilen = ["t = Spitze steht auf Markerecke -> Abweichung    Klick = Base-Koordinaten",
              "Leertaste = neues Foto (nur in der Fotopose)    q = Ende"]
    zustand = bild_zustand(a, kal, roboter)
    while True:
        if klick["neu"]:
            klick["neu"] = False
            p = punkt_3d(*klick["px"], a.tiefe, a.intr)
            if p is None:
                zeilen = ["Keine Tiefe an dieser Stelle"]
            else:
                b = kal.punkt(p)
                zeilen = [f"Base: x {b[0]:.1f}  y {b[1]:.1f}  z {b[2]:.1f} mm"]
                print(f"  Pixel ({klick['px'][0]:.0f}, {klick['px'][1]:.0f}) -> Base {np.round(b, 1)} mm")
        bild = zeichnen(a.farbe, {}, {}, zeilen=zeilen + [zustand])
        for _, i, _, (u, v) in ecken:   # grün = Pfeil-Ecke, magenta = unabhängige Ecken
            cv2.circle(bild, (int(round(u)), int(round(v))), 5, OFFEN if i else GRUEN, 2)
        if klick["px"] is not None:
            cv2.drawMarker(bild, tuple(int(c) for c in klick["px"]), GELB, cv2.MARKER_CROSS, 24, 2)
        klick["f"] = anzeigen(FENSTER, bild)
        k = taste()
        if k in (ord("q"), 27):
            return
        if k == ord("t"):
            zeilen = ecken_test(kal, ecken, roboter) if roboter is not None else ["t braucht den Roboter"]
        if k == 32:
            a = kamera.aufnahme()
            ecken = alle_ecken(a)
            zustand = bild_zustand(a, kal, roboter)
            klick["neu"] = klick["px"] is not None


def neu_rechnen():
    """Gespeicherte Punktpaare mit der aktuellen Auswertung neu rechnen (ohne neu anzutippen)."""
    d = json.loads(config.KALIBRIERUNG.read_text())
    paare = {int(m): (np.array(v["kamera_mm"]), np.array(v["base_mm"]),
                      None if v.get("tcp_rotvec") is None else np.array(v["tcp_rotvec"]))
             for m, v in d["punkte"].items()}
    T, rms, fehler = auswerten(paare)
    speichern(T, rms, paare, fehler, d.get("fotopose_gelenke_grad"), None)


def main():
    if "--neu-rechnen" in sys.argv:
        neu_rechnen()
        return
    manuell = "--manuell" in sys.argv
    nur_pruefen = "--pruefen" in sys.argv
    with Kamera() as kamera:
        if nur_pruefen:
            pruefen(kamera, Kalibrierung.laden(), RoboterLesen(manuell))
            return
        roboter = RoboterLesen(manuell)
        print("Wichtig: TCP am Pendant auf die Antipp-Spitze eingestellt?")
        while True:
            foto = foto_machen(kamera)
            if foto is None:
                return
            a, marker, p_kam = foto
            gelenke = roboter.gelenke_grad()     # Fotopose merken, bevor der Roboter wegfährt
            paare = antippen(a, marker, p_kam, roboter)
            if paare is None:
                return
            T, rms, fehler = auswerten(paare)
            anzeigen(FENSTER, zeichnen(a.farbe, marker, p_kam, None, paare.keys(), fehler, zeilen=[
                f"RMS {rms:.1f} mm   Enter = speichern, r = neu kalibrieren, q = verwerfen"]))
            while (k := taste()) not in (13, ord("r"), ord("q"), 27):
                pass
            if k == 13:
                speichern(T, rms, paare, fehler, gelenke, a)
                print("Roboter zurück in die Fotopose fahren, dann im Bild Leertaste für ein neues Foto.")
                pruefen(kamera, Kalibrierung(T, gelenke, rms), roboter)
                return
            if k != ord("r"):
                return


if __name__ == "__main__":
    try:
        main()
    finally:
        cv2.destroyAllWindows()
