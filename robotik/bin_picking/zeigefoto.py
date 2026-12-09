"""Foto aus der Zeigepose auswerten: wo trifft die Werkzeugachse das Teil?

Die Kamera sitzt fest am Greifer. Ihre Lage zum Flansch folgt aus der Kalibrierung (gilt in der Fotopose):
T_flansch_kamera = inv(fk(q_foto)) @ T_base_kamera. Damit ist die Kamera in jeder Pose bekannt.
Ohne Tiefe (aus der Nähe unbrauchbar): Kopf/Fuß-Pixel werden mit der Ebene der Teilachse (z des Griffs)
geschnitten. Ergebnis: Versatz des Griffpunkts quer zur Teilachse, Abstand vom Fuß, Winkelfehler.
"""
import numpy as np

import config
from ur.kinematik import fk

GELB, ROT, CYAN, GRUEN, HELLGRUEN, MAGENTA = (0, 255, 255), (0, 0, 255), (255, 255, 0), (0, 200, 0), \
    (0, 255, 0), (255, 0, 255)


def kamera_pose(T_base_kamera_foto, q_foto, q_jetzt):
    """4x4 (mm, evtl. mit Skala wie die Kalibrierung): Kamera -> Base in der Pose q_jetzt."""
    return fk(q_jetzt) @ np.linalg.inv(fk(q_foto)) @ T_base_kamera_foto


def projizieren(T_bk, intr, p_base):
    c = np.linalg.inv(T_bk) @ np.append(np.asarray(p_base, float), 1.0)
    return np.array([c[0] / c[2] * intr["fx"] + intr["ppx"], c[1] / c[2] * intr["fy"] + intr["ppy"]])


def strahl_auf_ebene(T_bk, intr, uv, z):
    """Pixel -> Punkt in Base auf der waagerechten Ebene z (mm); None, wenn der Strahl sie nicht trifft."""
    d = np.array([(uv[0] - intr["ppx"]) / intr["fx"], (uv[1] - intr["ppy"]) / intr["fy"], 1.0])
    o, r = T_bk[:3, 3], T_bk[:3, :3] @ d
    if abs(r[2]) < 1e-9:
        return None
    s = (z - o[2]) / r[2]
    return o + s * r if s > 0 else None


def versatz(T_griff, kopf, fuss):
    """Griffpunkt gegen die gemessene Teilachse (kopf, fuss in Base, gleiche Höhe wie der Griff).
    quer: + = Teil liegt in Werkzeug-+Y-Richtung neben dem Griff; ab_fuss: Griff -> Fuß entlang der Achse."""
    a = fuss - kopf
    a[2] = 0
    a /= np.linalg.norm(a)                         # Kopf -> Fuß
    g = T_griff[:3, 3]
    vom_fuss = g - fuss
    ab_fuss = -float(vom_fuss @ a)                 # Griff liegt kopfseitig vom Fuß -> positiv
    lot = fuss + (vom_fuss @ a) * a                # nächster Punkt der Achse
    quer = float((lot - g) @ T_griff[:3, 1])
    x = T_griff[:3, 0]
    winkel = float(np.degrees(np.arccos(np.clip(abs(x[:2] @ a[:2]) / np.linalg.norm(x[:2]), -1, 1))))
    return {"quer_mm": quer, "ab_fuss_mm": ab_fuss, "winkel_grad": winkel}


def auswerten(aufnahme, T_bk, T_griff, modell=None):
    """(Bild mit Einzeichnungen, Ergebnis-dict). modell: YOLO-pose (wie erkennen.Vision) oder None."""
    import cv2
    intr = aufnahme.intr
    bild = aufnahme.farbe.copy()
    g = T_griff[:3, 3]
    x, y = T_griff[:3, 0], T_griff[:3, 1]
    px = lambda p: tuple(int(round(v)) for v in projizieren(T_bk, intr, p))   # noqa: E731

    # Soll: Achse, Schließrichtung, Backen (auf Höhe der Teilachse)
    cv2.line(bild, px(g - 40 * x), px(g + 40 * x), CYAN, 2)
    cv2.line(bild, px(g - 45 * y), px(g + 45 * y), HELLGRUEN, 2)
    r0, r1, b = config.OEFFNUNG_MM / 2, config.OEFFNUNG_MM / 2 + config.BACKE_DICKE_MM, config.BACKE_BREITE_MM / 2
    for s in (-1, 1):
        poly = [g + s * r * y + l * x for r, l in ((r0, -b), (r1, -b), (r1, b), (r0, b))]
        cv2.polylines(bild, [np.array([px(p) for p in poly], np.int32)], True, GRUEN, 1)
    ergebnis = {"griff_mm": [round(float(v), 1) for v in g]}

    if modell is not None:
        r = modell.predict(aufnahme.farbe, conf=0.2, verbose=False)[0]
        uv_g = projizieren(T_bk, intr, g)
        beste = None
        for box, kp in zip(r.boxes.xyxy.cpu().numpy(), r.keypoints.data.cpu().numpy()):
            if kp[0, 2] < 0.5 or kp[1, 2] < 0.5:                       # Kopf und Fuß nötig
                continue
            rand = 15                                                  # Rahmen muss den Griffpunkt enthalten
            if not (box[0] - rand <= uv_g[0] <= box[2] + rand and box[1] - rand <= uv_g[1] <= box[3] + rand):
                continue                                               # (sonst z. B. eine Backe erkannt)
            mitte = np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])
            d = np.linalg.norm(mitte - uv_g)
            if beste is None or d < beste[0]:
                beste = (d, kp)
        if beste is None:
            ergebnis["hinweis"] = "Teil nicht erkannt (Kopf und Fuß nötig)"
        else:
            kp = beste[1]
            kopf = strahl_auf_ebene(T_bk, intr, kp[0, :2], g[2])
            fuss = strahl_auf_ebene(T_bk, intr, kp[1, :2], g[2])
            if kopf is None or fuss is None:
                ergebnis["hinweis"] = "Kopf/Fuß nicht auf die Ebene projizierbar"
            else:
                ergebnis.update({k: round(v, 1) for k, v in versatz(T_griff, kopf, fuss).items()})
                for i, farbe in ((0, ROT), (1, GRUEN)):
                    cv2.circle(bild, (int(kp[i, 0]), int(kp[i, 1])), 7, farbe, -1)
                cv2.line(bild, (int(kp[0, 0]), int(kp[0, 1])), (int(kp[1, 0]), int(kp[1, 1])), MAGENTA, 2)
    cv2.drawMarker(bild, px(g), GELB, cv2.MARKER_CROSS, 30, 2)
    zeilen = [f"quer {ergebnis['quer_mm']:+.1f} mm   ab Fuss {ergebnis['ab_fuss_mm']:.1f} mm "
              f"(soll {config.GRIFF_ABSTAND_FUSS_MM:.0f})   Winkel {ergebnis['winkel_grad']:.1f} Grad"] \
        if "quer_mm" in ergebnis else [ergebnis.get("hinweis", "")]
    for i, z in enumerate(zeilen):
        cv2.putText(bild, z, (10, 30 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(bild, z, (10, 30 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8, GELB, 2)
    return bild, ergebnis
