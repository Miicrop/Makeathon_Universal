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
4. Prüfen: Roboter zurück in die Fotoposition, ins Bild klicken -> Base-Koordinaten des Punkts.
   Mit der Spitze hinfahren und vergleichen.

--manuell: ohne ur_rtde; die TCP-Position wird vom Pendant abgelesen und in der Konsole eingegeben
           (Pendant muss die Position im Koordinatensystem „Base“ anzeigen).
--pruefen: vorhandene Kalibrierung laden und direkt Schritt 4.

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
    T: np.ndarray                    # 4x4, mm: p_base = T @ [p_kamera, 1]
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
        return self.T[:3, :3] @ np.asarray(R_kamera, float)

    def pruefe_fotopose(self, gelenke_grad):
        """Die Kalibrierung gilt nur in der Fotopose: Abweichung prüfen, sonst Fehler."""
        if self.fotopose_grad is None:
            return
        abw = float(np.max(np.abs(np.subtract(gelenke_grad, self.fotopose_grad))))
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


def ecke_3d(ecken_px, tiefe, intr):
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
    eu, ev = ecken_px[0]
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

    def tcp_mm(self):
        if self.rr is not None:
            return np.array(self.rr.getActualTCPPose()[:3]) * 1000
        while True:
            text = input("  TCP-Position vom Pendant „x y z“ in mm (leer = abbrechen): ").replace(",", " ")
            if not text.strip():
                return None
            try:
                werte = [float(w) for w in text.split()]
                if len(werte) == 3:
                    return np.array(werte)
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
            p_base = roboter.tcp_mm()
            if p_base is None:
                continue
            paare[aktuell] = (p_kam[aktuell], p_base)
            print(f"  ID {aktuell}: Base {np.round(p_base, 1)} mm")
            i += 1
        elif aktuell is None and k in (13, ord("s")):
            print("  Mindestens 3 Punkte nötig – mit u zurück und weitere Marker antippen.")


def auswerten(paare):
    ids = list(paare)
    a = np.array([paare[m][0] for m in ids])
    b = np.array([paare[m][1] for m in ids])
    T = starre_transformation(a, b)
    rest = np.linalg.norm((a @ T[:3, :3].T + T[:3, 3]) - b, axis=1)
    fehler = dict(zip(ids, rest))
    rms = float(np.sqrt(np.mean(rest ** 2)))
    print("\nRestfehler pro Punkt:")
    for m in ids:
        print(f"  ID {m}: {fehler[m]:5.1f} mm")
    print(f"RMS: {rms:.1f} mm, max: {rest.max():.1f} mm")
    if len(ids) == 3:
        print("Hinweis: Mit genau 3 Punkten ist der Restfehler kaum aussagekräftig – besser 5–6 Punkte.")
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
                            "fehler_mm": round(float(fehler[m]), 2)} for m, p in paare.items()},
        "datum": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    config.KALIBRIERUNG.write_text(json.dumps(daten, indent=2))
    cv2.imwrite(str(config.KALIBRIERUNG.with_name("kalibrierung_foto.png")), a.farbe)
    print(f"Gespeichert: {config.KALIBRIERUNG}")
    if gelenke is None:
        print("Hinweis: Fotopose unbekannt (manueller Modus) – die Fotoposition unbedingt als feste Pose "
              "am Pendant/in poses.json speichern und immer genau diese anfahren.")


def pruefen(kamera, kal):
    """Ins Bild klicken -> Base-Koordinaten. Leertaste = neues Bild, q = Ende."""
    klick = {"f": 1.0, "px": None, "neu": False}

    def maus(ereignis, x, y, *_):
        if ereignis == cv2.EVENT_LBUTTONDOWN:
            klick["px"], klick["neu"] = (x / klick["f"], y / klick["f"]), True

    print("\nPrüfen: Roboter in die Fotoposition, ins Bild klicken -> Base-Koordinaten. "
          "Mit der Spitze hinfahren und vergleichen. Leertaste = neues Bild, q = Ende.")
    a = kamera.aufnahme()
    cv2.namedWindow(FENSTER)
    cv2.setMouseCallback(FENSTER, maus)
    zeilen = ["Klick = Base-Koordinaten des Punkts, Leertaste = neues Bild, q = Ende"]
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
        bild = zeichnen(a.farbe, {}, {}, zeilen=zeilen)
        if klick["px"] is not None:
            cv2.drawMarker(bild, tuple(int(c) for c in klick["px"]), GELB, cv2.MARKER_CROSS, 24, 2)
        klick["f"] = anzeigen(FENSTER, bild)
        k = taste()
        if k in (ord("q"), 27):
            return
        if k == 32:
            a = kamera.aufnahme()
            klick["neu"] = klick["px"] is not None


def main():
    manuell = "--manuell" in sys.argv
    nur_pruefen = "--pruefen" in sys.argv
    with Kamera() as kamera:
        if nur_pruefen:
            pruefen(kamera, Kalibrierung.laden())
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
                pruefen(kamera, Kalibrierung(T, gelenke, rms))
                return
            if k != ord("r"):
                return


if __name__ == "__main__":
    try:
        main()
    finally:
        cv2.destroyAllWindows()
