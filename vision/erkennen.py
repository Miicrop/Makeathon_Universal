"""Gummiteile in der Kiste erkennen: 3 Keypoints (KI) + Tiefe -> Lage im Raum, beste greifbare zuerst.

Für die Robotik:
    from vision.erkennen import Vision
    with Vision() as v:                    # öffnet die Kamera aus vision_config
        teile = v.finde_teile()            # sortiert: greifbare zuerst, bestes zuerst
        t = teile[0]
        if t.greifbar:
            t.pos_mm, t.R                  # Griffpunkt + Ausrichtung im KAMERASYSTEM (mm)

Direkt starten (▶): Live-Erkennung.   python erkennen.py <ordner oder bild>: gespeicherte Aufnahmen.

Kamerasystem: x rechts, y unten, z in Blickrichtung (mm). Umrechnung in Roboterkoordinaten kommt später
(Hand-Auge-Kalibrierung + TCP-Pose bei der Aufnahme).
Teil-System (Spalten von R): x = Achse Kopf -> Fuß, y = Richtung zur Nase (senkrecht zur Achse), z = x × y.
"""
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))  # vision/ finden, auch beim Import von außen

import cv2  # noqa: E402
import numpy as np  # noqa: E402

import kamera as km  # noqa: E402
import vision_config as config  # noqa: E402

NOETIG = {"liegend": [0, 1, 2], "schraeg": [0, 1, 2], "stehend": [0], "kopfueber": [1], "unklar": [0, 1, 2]}


@dataclass
class Teil:
    x: float                    # Griffpunkt im Bild (Pixel)
    y: float
    winkel: float               # im Bild: liegend Kopf -> Fuß, stehend/kopfüber Mitte -> Nase (0° = rechts,
                                # positiv im Uhrzeigersinn)
    lage: str                   # liegend / schraeg / stehend / kopfueber / unklar
    nase_seite: str | None      # liegend: "links"/"rechts" der Achse (Blick von Kopf nach Fuß)
    sicherheit: float
    box: tuple                  # x0, y0, x1, y1 (Pixel)
    kp: np.ndarray              # (3, 3): x, y, Konfidenz für kopf, fuss, nase
    pos_mm: np.ndarray | None = None    # Griffpunkt 3D (Kamerasystem)
    R: np.ndarray | None = None         # 3x3, Spalten = Teil-Achsen (siehe oben)
    kopf_mm: np.ndarray | None = None
    fuss_mm: np.ndarray | None = None
    neigung: float | None = None        # Achse gegen die Bildebene (Grad), 0 = flach liegend
    ueberlapp: float = 0.0
    score: float = 0.0
    greifbar: bool = False
    gruende: list = field(default_factory=list)


def _einheit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else None


def oberkante(tiefe, u, v, r):
    """Tiefe der Oberfläche um (u, v): unteres Quantil im Fenster (ignoriert Löcher/Boden dahinter)."""
    if tiefe is None:
        return None
    h, w = tiefe.shape
    u, v, r = int(round(u)), int(round(v)), max(2, int(r))
    f = tiefe[max(0, v - r):min(h, v + r + 1), max(0, u - r):min(w, u + r + 1)]
    g = f[f > 0]
    return float(np.percentile(g, 20)) if g.size >= 5 else None


class Vision:
    def __init__(self, modell=None, kamera=None):
        from ultralytics import YOLO
        pfad = Path(modell or config.MODELL)
        if not pfad.exists():
            raise FileNotFoundError(f"Kein Modell {pfad} – erst labeln.py + trainieren.py")
        self.modell = YOLO(str(pfad))
        self.kamera = kamera

    def finde_teile(self, aufnahme=None):
        if aufnahme is None:
            if self.kamera is None:
                self.kamera = km.Kamera()
            aufnahme = self.kamera.aufnahme()
        self.letzte = aufnahme
        r = self.modell.predict(aufnahme.farbe, imgsz=self.modell.overrides.get("imgsz", config.BILDGROESSE), conf=config.MIN_SICHERHEIT * 0.5,
                                verbose=False)[0]
        if r.keypoints is None or len(r.boxes) == 0:
            return []
        teile = [self._auswerten(b, c, k, aufnahme) for b, c, k in
                 zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy(), r.keypoints.data.cpu().numpy())]
        self._bewerten(teile, aufnahme)
        teile.sort(key=lambda t: (not t.greifbar, -t.score))
        return teile

    # --- Lage eines Teils ------------------------------------------------------
    def _auswerten(self, box, konf, kp, a):
        sicht = kp[:, 2] >= config.KP_SICHTBAR
        p = kp[:, :2].astype(float)
        t = Teil(0, 0, 0, "unklar", None, float(konf), tuple(map(float, box)), kp)
        mitte = np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])
        hat_3d = a.tiefe is not None and a.intr is not None

        if sicht[0] and sicht[1] and hat_3d and self._achse_kurz(p, a):
            sicht = sicht.copy()                        # Kopf und Fuß fast übereinander -> steht:
            sicht[1] = False                            # der obere (sichtbare) Punkt ist der Kopf
        if sicht[0] and sicht[1]:                       # Achse im Bild sichtbar
            achse = p[1] - p[0]
            t.winkel = float(np.degrees(np.arctan2(achse[1], achse[0])))
            t.lage = "liegend"
            if sicht[2]:
                kreuz = achse[0] * (p[2, 1] - p[0, 1]) - achse[1] * (p[2, 0] - p[0, 0])
                t.nase_seite = "rechts" if kreuz > 0 else "links"     # Bild-y zeigt nach unten
            t.x, t.y = p[0] + config.GRIFF_ANTEIL * achse
            if hat_3d:
                self._achse_3d(t, p, sicht, a)
        elif sicht[0] or sicht[1]:                      # nur Kopf oder nur Fuß -> steht / kopfüber
            j = 0 if sicht[0] else 1
            t.lage = "stehend" if j == 0 else "kopfueber"
            t.x, t.y = p[j]
            if sicht[2]:
                t.winkel = float(np.degrees(np.arctan2(*(p[2] - p[j])[::-1])))
            if hat_3d:
                self._senkrecht_3d(t, p, sicht, j, a)
        else:
            t.x, t.y = mitte
        return t

    @staticmethod
    def _achse_kurz(p, a):
        """Ist die Achse im Bild viel kürzer als ein flach liegendes Teil in dieser Entfernung wäre?"""
        z = oberkante(a.tiefe, *((p[0] + p[1]) / 2), 10)
        if z is None:
            return False
        laenge_flach_px = config.TEIL_LAENGE_MM * a.intr["fx"] / z
        return np.linalg.norm(p[1] - p[0]) < 0.35 * laenge_flach_px

    def _achse_3d(self, t, p, sicht, a):
        """Liegend/schräg: Oberfläche etwas innerhalb von Kopf und Fuß messen (an den Enden ist oft schon
        Boden), um ACHSE_UNTER_OBERFLAECHE_MM nach hinten auf die Achse schieben, auf volle Länge verlängern."""
        innen = 0.25                                    # bei steilen Teilen sonst schon Deckel/Flansch
        stuetz = [p[0] + innen * (p[1] - p[0]), p[1] - innen * (p[1] - p[0])]
        r_px = max(3, 0.04 * np.linalg.norm(p[1] - p[0]))
        oberflaeche = []
        for u, v in stuetz:
            z = oberkante(a.tiefe, u, v, r_px)
            if z is None:
                return
            oberflaeche.append(km.deprojizieren(u, v, z, a.intr))
        # Achse liegt entlang des Sehstrahls R / sin(Winkel Strahl-Achse) hinter der Oberfläche. R ist nicht der
        # Balgradius, sondern der gemessene Abstand Tiefenbild-Oberfläche -> Achse (Kamera misst die Wölbung zu tief).
        # Der Winkel hängt von der gesuchten Achse ab -> mit flacher Annahme starten, 4x nachbessern.
        verl = innen / (1 - 2 * innen)
        d = None
        for _ in range(4):
            punkte = []
            for s in oberflaeche:
                strahl = s / np.linalg.norm(s)
                sin_w = 1.0 if d is None else np.sqrt(max(0.25, 1 - np.dot(strahl, d) ** 2))
                punkte.append(s + config.ACHSE_UNTER_OBERFLAECHE_MM / sin_w * strahl)
            ak, af = punkte
            kopf, fuss = ak - verl * (af - ak), af + verl * (af - ak)
            d = _einheit(fuss - kopf)
            if d is None:
                return
        t.kopf_mm, t.fuss_mm = kopf, fuss
        t.neigung = float(np.degrees(np.arcsin(min(1.0, abs(d[2])))))
        if t.neigung >= config.STEHEND_MIN_GRAD:
            t.lage = "stehend" if kopf[2] < fuss[2] else "kopfueber"
        elif t.neigung > config.LIEGEND_MAX_GRAD:
            t.lage = "schraeg"
        t.pos_mm = kopf + config.GRIFF_ANTEIL * (fuss - kopf)
        t.R = self._rotation(d, kopf, self._nase_liegend(p, kopf, fuss, a) if sicht[2] else None)

    def _senkrecht_3d(self, t, p, sicht, j, a):
        """Stehend/kopfüber: Oberkante am sichtbaren Ende messen, Achse ~ Blickrichtung."""
        r_px = np.linalg.norm(p[2] - p[j]) * 0.5 if sicht[2] else 15
        z = oberkante(a.tiefe, *p[j], r_px)
        if z is None:
            return
        oben = km.deprojizieren(*p[j], z, a.intr)
        blick = oben / np.linalg.norm(oben)
        d = blick if j == 0 else -blick                 # Kopf -> Fuß zeigt bei stehend vom Betrachter weg
        if j == 0:
            t.kopf_mm, t.fuss_mm = oben, oben + config.TEIL_LAENGE_MM * blick
        else:
            t.fuss_mm, t.kopf_mm = oben, oben + config.TEIL_LAENGE_MM * blick
        t.neigung = 90.0
        t.pos_mm = oben
        # Achse ~ Blickrichtung: für die Drehung zählt nur die Richtung im Bild -> Nase auf Höhe der Oberkante
        nase = km.deprojizieren(*p[2], z, a.intr) if sicht[2] else None
        t.R = self._rotation(d, oben, nase)

    @staticmethod
    def _nase_liegend(p, kopf, fuss, a):
        """3D-Punkt der Nase bei liegenden Teilen. Die Spitze liegt auf der Silhouettenkante -> 30 % Richtung
        Achse versetzt messen. Liegt der Wert unter der Achse (Boden/Balgseite), Achshöhe nehmen (Nase zeigt seitlich)."""
        ab = p[1] - p[0]
        s = float(np.clip(np.dot(p[2] - p[0], ab) / max(1e-9, np.dot(ab, ab)), 0, 1))
        u, v = p[2] + 0.3 * (p[0] + s * ab - p[2])
        z_achse = float((kopf + s * (fuss - kopf))[2])
        z = km.tiefe_bei(a.tiefe, u, v, r=3)
        if z is None or z > z_achse + 0.3 * config.BALG_RADIUS_MM:
            z = z_achse                                 # unter der Achse gemessen = Boden/Balgseite
        return km.deprojizieren(u, v, z, a.intr)

    @staticmethod
    def _rotation(d, kopf, nase):
        """Rotationsmatrix aus Achse d und Richtung zur Nase (ohne Nase: beliebige Senkrechte)."""
        n = None
        if nase is not None:
            w = nase - kopf
            n = _einheit(w - np.dot(w, d) * d)
        if n is None:
            hilf = np.array([0, 0, 1.0]) if abs(d[2]) < 0.9 else np.array([1.0, 0, 0])
            n = _einheit(np.cross(d, hilf))
        return np.column_stack([d, n, np.cross(d, n)])

    # --- Bewertung -------------------------------------------------------------
    def _bewerten(self, teile, a):
        x0, y0, x1, y1 = km.bereich(a.farbe.shape)
        for i, t in enumerate(teile):
            b = t.box
            flaeche = max(1.0, (b[2] - b[0]) * (b[3] - b[1]))
            t.ueberlapp = max([max(0, min(b[2], o.box[2]) - max(b[0], o.box[0])) *
                               max(0, min(b[3], o.box[3]) - max(b[1], o.box[1])) / flaeche
                               for j, o in enumerate(teile) if j != i] or [0.0])
            kp_konf = t.kp[NOETIG[t.lage], 2]
            if t.sicherheit < config.MIN_SICHERHEIT:
                t.gruende.append("unsicher")
            if t.lage not in config.GREIFBARE_LAGEN:
                t.gruende.append(f"Lage {t.lage}")
            if (kp_konf < config.KP_SICHTBAR).any():
                t.gruende.append("Keypoints verdeckt")
            if min(t.x - x0, x1 - t.x, t.y - y0, y1 - t.y) < config.RAND_PX:
                t.gruende.append("zu nah am Rand")
            if t.ueberlapp > config.UEBERLAPP_MAX:
                t.gruende.append("überlappt")
            if a.tiefe is not None and t.pos_mm is None and t.lage != "unklar":
                t.gruende.append("keine Tiefe")
            if t.pos_mm is not None and self._etwas_drueber(t, a.tiefe):
                t.gruende.append("etwas liegt höher")
            t.greifbar = not t.gruende
            t.score = float(t.sicherheit * kp_konf.mean() * (1 - t.ueberlapp))

    @staticmethod
    def _etwas_drueber(t, tiefe):
        """Liegt in der Box des Teils etwas deutlich näher an der Kamera als die Teil-Oberseite?"""
        x0, y0, x1, y1 = (int(v) for v in t.box)
        f = tiefe[max(0, y0):y1, max(0, x0):x1]
        g = f[f > 0]
        if g.size == 0:
            return False
        if t.lage in ("stehend", "kopfueber") and t.neigung == 90.0:
            oberseite = t.pos_mm[2]                     # gemessener Punkt ist schon die Oberseite
        else:
            oberseite = min(t.kopf_mm[2], t.fuss_mm[2]) - config.BALG_RADIUS_MM
        return (g < oberseite - config.OBEN_TOLERANZ_MM).mean() > 0.03

    def schliessen(self):
        if self.kamera is not None:
            self.kamera.schliessen()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.schliessen()


# --- Anzeige -----------------------------------------------------------------
def zeichnen(bild, teile, n_beste=2):
    b = bild.copy()
    x0, y0, x1, y1 = km.bereich(b.shape)
    cv2.rectangle(b, (x0, y0), (x1, y1), (0, 255, 255), 1)
    for t in reversed(teile):
        farbe = (0, 200, 0) if t.greifbar else (0, 0, 220)
        cv2.rectangle(b, (int(t.box[0]), int(t.box[1])), (int(t.box[2]), int(t.box[3])), farbe, 1)
        for (px, py, c), kf in zip(t.kp, [(0, 0, 255), (0, 200, 0), (255, 0, 255)]):
            if c >= config.KP_SICHTBAR:
                cv2.circle(b, (int(px), int(py)), 4, kf, -1)
        if t.kp[0, 2] >= config.KP_SICHTBAR and t.kp[1, 2] >= config.KP_SICHTBAR:
            cv2.arrowedLine(b, tuple(t.kp[0, :2].astype(int)), tuple(t.kp[1, :2].astype(int)), farbe, 1)
    for rang, t in enumerate([t for t in teile if t.greifbar][:n_beste], 1):
        cv2.drawMarker(b, (int(t.x), int(t.y)), (0, 255, 0), cv2.MARKER_CROSS, 30, 3)
        text = f"{rang}: {t.lage}"
        if t.pos_mm is not None:
            text += f" z={t.pos_mm[2]:.0f}mm {t.neigung:.0f}deg"
        cv2.putText(b, text, (int(t.box[0]), int(t.box[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
        cv2.putText(b, text, (int(t.box[0]), int(t.box[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1)
    return b


def ausgeben(teile, n=2):
    greifbar = [t for t in teile if t.greifbar]
    print(f"{len(teile)} Teile erkannt, {len(greifbar)} greifbar")
    for i, t in enumerate(greifbar[:n], 1):
        pos = "ohne Tiefe" if t.pos_mm is None else "pos ({:.0f}, {:.0f}, {:.0f}) mm".format(*t.pos_mm)
        print(f"  {i}: {t.lage:9s} Bild ({t.x:.0f}, {t.y:.0f}) {t.winkel:6.1f}°  {pos}  score {t.score:.2f}")
    nicht = [t for t in teile if not t.greifbar]
    if nicht:
        print("  nicht greifbar: " + "; ".join(f"{t.lage} ({', '.join(t.gruende)})" for t in nicht[:6]))


def main():
    quelle = sys.argv[1] if len(sys.argv) > 1 else None
    einzel = quelle and Path(quelle).is_file()
    kamera = None if einzel else km.Kamera(quelle)
    with Vision(kamera=kamera) as v:
        while True:
            a = km.laden(quelle) if einzel else kamera.aufnahme()
            teile = v.finde_teile(a)
            ausgeben(teile)
            km.anzeigen("Erkennung (q = Ende, andere Taste = weiter)", zeichnen(a.farbe, teile))
            live = not einzel and kamera.dateien is None
            if cv2.waitKey(1 if live else 0) & 0xFF in (ord("q"), 27) or einzel:
                break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
