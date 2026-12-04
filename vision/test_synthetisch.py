"""Kompletter Testlauf ohne Kamera und ohne echte Teile – mit künstlich gezeichneten 18650-Zellen.

Testet beide Aufbauten:
  stirnseite  (ENDEN_PRO_SLOT = 1): Zellen schräg von vorn, nur eine Stirnseite sichtbar
  quer        (ENDEN_PRO_SLOT = 2): Zellen liegen quer, beide Enden sichtbar
Je Aufbau: Ausschnitte -> Training -> KI-Erkennung, klassischer Weg (+ Plausibilitätsprüfung bei "quer").
Alles landet in daten/synth/<aufbau>/ (echte Daten, Slots und Modell bleiben unberührt).

Testbilder live ansehen: in vision_config.py vorübergehend
    KAMERA = ORDNER / "daten" / "synth" / "stirnseite" / "test"
    SLOTS_DATEI = ORDNER / "daten" / "synth" / "stirnseite" / "slots.json"
    MODELL = ORDNER / "daten" / "synth" / "stirnseite" / "terminal.pt"
"""
import math
import random
import shutil

import cv2
import numpy as np

import vision_config as config

SYNTH = config.DATEN / "synth"
import ausschnitte  # noqa: E402
import klassisch  # noqa: E402
import trainieren  # noqa: E402

B, H = 1280, 720
rnd = random.Random(1)
GRUEN = [(60, 160, 40), (40, 40, 200), (200, 80, 30), (150, 40, 150)]


def untergrund():
    bild = np.full((H, B, 3), 90, np.uint8)
    return bild + np.random.randint(0, 25, bild.shape, dtype=np.uint8)


# --- Aufbau "stirnseite": Zelle schräg von vorn, eine Stirnseite sichtbar -------
SLOTS_STIRN = [(110 + i * 290, 380, 200, 200) for i in range(4)]


def zeichne_stirnseite(bild, cx, cy, plus, farbe):
    ax, ay, winkel = 62, 80, -25                    # Ellipse der Stirnseite (perspektivisch)
    d = np.array([-0.75, -0.66])                    # Richtung, in die der Körper nach hinten läuft
    p = np.array([math.cos(math.radians(winkel)), math.sin(math.radians(winkel))]) * ay
    c = np.array([cx, cy], float)
    koerper = np.array([c + p, c + p + d * 300, c - p + d * 300, c - p], np.int32)
    cv2.fillConvexPoly(bild, koerper, tuple(int(v * 0.8) for v in farbe))
    cv2.line(bild, tuple((c + d * 300 - p * 0.3).astype(int)), tuple((c - p * 0.3).astype(int)),
             tuple(min(255, int(v * 1.3)) for v in farbe), 6)                  # Glanzlicht
    cv2.ellipse(bild, (cx, cy), (ax, ay), winkel, 0, 360, farbe, -1)       # Hülle (umgebördelt)
    if plus:
        cv2.ellipse(bild, (cx, cy), (int(ax * .8), int(ay * .8)), winkel, 0, 360, (225, 225, 225), -1)  # Isolierring
        cv2.ellipse(bild, (cx, cy), (int(ax * .5), int(ay * .5)), winkel, 0, 360, (175, 175, 180), -1)  # Kappe
        cv2.ellipse(bild, (cx, cy), (int(ax * .3), int(ay * .3)), winkel, 0, 360, (215, 215, 220), -1)  # Knopf
        for a in range(0, 360, 90):                                                                  # Entlüftung
            r = math.radians(a + winkel)
            cv2.circle(bild, (int(cx + ax * .4 * math.cos(r)), int(cy + ay * .4 * math.sin(r))), 3, (90, 90, 90), -1)
    else:
        cv2.ellipse(bild, (cx, cy), (int(ax * .82), int(ay * .82)), winkel, 0, 360, (195, 195, 200), -1)  # Boden
        cv2.ellipse(bild, (cx - 8, cy - 10), (int(ax * .4), int(ay * .3)), winkel, 0, 360, (215, 215, 220), -1)


def bild_stirnseite(belegung, licht=1.0):
    bild = untergrund()
    for (x, y, w, h), b in zip(SLOTS_STIRN, belegung):
        cv2.rectangle(bild, (x, y), (x + w, y + h), (70, 70, 70), 2)
        if b != "leer":
            zeichne_stirnseite(bild, x + w // 2 + rnd.randint(-12, 12), y + h // 2 + rnd.randint(-12, 12),
                               b == "plus", rnd.choice(GRUEN))
    return cv2.GaussianBlur(cv2.convertScaleAbs(bild, alpha=licht, beta=rnd.randint(-15, 15)), (3, 3), 0)


# --- Aufbau "quer": Zelle liegt quer, beide Enden sichtbar ---------------------
SLOTS_QUER = [(330, 80 + i * 150, 620, 130) for i in range(4)]


def zeichne_quer(bild, cx, cy, plus_links, farbe, zwei_plus=False):
    L, D = 480, 92
    x0, y0 = cx - L // 2, cy - D // 2
    for r in range(D):  # zylindrische Schattierung
        f = 0.55 + 0.45 * np.sin(np.pi * r / D)
        cv2.line(bild, (x0, y0 + r), (x0 + L, y0 + r), tuple(int(c * f) for c in farbe), 1)
    metall = (200, 200, 205)
    cv2.rectangle(bild, (x0 - 6, y0 + 4), (x0, y0 + D - 4), metall, -1)
    cv2.rectangle(bild, (x0 + L, y0 + 4), (x0 + L + 6, y0 + D - 4), metall, -1)
    for links in ([True, False] if zwei_plus else [plus_links]):
        nase_x = x0 - 18 if links else x0 + L + 6
        cv2.rectangle(bild, (nase_x, cy - 18), (nase_x + 12, cy + 18), (230, 230, 235), -1)
        rx = x0 + 8 if links else x0 + L - 14
        cv2.rectangle(bild, (rx, y0), (rx + 6, y0 + D), (40, 40, 40), -1)


def bild_quer(belegung, licht=1.0):
    bild = untergrund()
    for (x, y, w, h), b in zip(SLOTS_QUER, belegung):
        cv2.rectangle(bild, (x, y), (x + w, y + h), (70, 70, 70), 2)
        if b != "leer":
            zeichne_quer(bild, x + w // 2 + rnd.randint(-15, 15), y + h // 2 + rnd.randint(-6, 6),
                         b == "plus_links", rnd.choice(GRUEN), zwei_plus=b == "zwei_plus")
    return cv2.GaussianBlur(cv2.convertScaleAbs(bild, alpha=licht, beta=rnd.randint(-15, 15)), (3, 3), 0)


AUFBAUTEN = {"stirnseite": (1, SLOTS_STIRN, bild_stirnseite), "quer": (2, SLOTS_QUER, bild_quer)}


def teste(aufbau):
    enden, slots, zeichne = AUFBAUTEN[aufbau]
    ordner = SYNTH / aufbau
    shutil.rmtree(ordner, ignore_errors=True)
    ordner.mkdir(parents=True)
    config.ENDEN_PRO_SLOT = enden
    config.SLOTS_DATEI = ordner / "slots.json"
    config.KLASSEN_ORDNER = ordner / "klassen"
    config.REFERENZ_ORDNER = ordner / "referenz"
    config.MODELL = ordner / "terminal.pt"
    ausschnitte.speichere_slots(slots)
    namen = [n for n, _ in ausschnitte.belegungen(slots[0])]        # z. B. plus, minus, leer
    zufall = lambda: [rnd.choice(namen[:2] * 2 + ["leer"]) for _ in slots]  # noqa: E731

    print(f"\n##### Aufbau '{aufbau}' #####\n1) Trainingsdaten erzeugen ...")
    for k in config.KLASSEN:
        (config.KLASSEN_ORDNER / k).mkdir(parents=True)
    for n in range(40):
        bel = zufall()
        bild = zeichne(bel, licht=rnd.uniform(0.8, 1.2))
        for i, slot in enumerate(slots):
            klassen = dict(ausschnitte.belegungen(slot))[bel[i]]
            for j, (a, k) in enumerate(zip(ausschnitte.enden(bild, slot), klassen)):
                cv2.imwrite(str(config.KLASSEN_ORDNER / k / f"{n:03d}_s{i + 1}_e{j + 1}.png"), a)

    print("2) Training ...")
    trainieren.SPLIT = ordner / "split"
    trainieren.EPOCHEN = 10
    trainieren.main()

    print("3) Testbilder erkennen ...")
    (ordner / "test").mkdir()
    bilder = []
    for n in range(20):
        bel = zufall()
        bild = zeichne(bel, rnd.uniform(0.8, 1.2))
        cv2.imwrite(str(ordner / "test" / f"test_{n:02d}.png"), bild)
        bilder.append((bild, bel))
    falsch_bild = zeichne(["plus_links", "zwei_plus", "plus_rechts", "leer"]) if enden == 2 else None

    from erkennen import Vision
    ergebnisse = {}
    for methode in ("ki", "klassisch"):
        if methode == "klassisch":
            for idx in range(3):  # Referenz: alle Belegung 0 (plus), alle Belegung 1, alle leer
                klassisch.referenz_aufnehmen(zeichne([namen[idx]] * len(slots)), slots, idx)
        v = Vision(methode=methode, kamera=False)
        antworten = [(v.lese(bild)[i + 1][0], bel[i]) for bild, bel in bilder for i in range(len(slots))]
        richtig = sum(a == w for a, w in antworten)
        falsch = sum(a != w and a != "unsicher" for a, w in antworten)  # gefährlich: falsche Antwort
        pruefung = v.lese(falsch_bild)[2][0] if falsch_bild is not None else "-"
        ergebnisse[methode] = (richtig, falsch, len(antworten), pruefung)
        cv2.imwrite(str(ordner / f"ergebnis_{methode}.png"),
                    ausschnitte.zeichne(bilder[0][0], slots, v.end_klassen(bilder[0][0]),
                                        list(v.lese(bilder[0][0]).values())))
    return ergebnisse


def main():
    alle = {a: teste(a) for a in AUFBAUTEN}
    print("\n=== Ergebnis ===")
    for aufbau, ergebnisse in alle.items():
        for methode, (richtig, falsch, gesamt, pruefung) in ergebnisse.items():
            zusatz = f" | Slot mit zwei Pluspolen -> '{pruefung}' (erwartet: unsicher)" if pruefung != "-" else ""
            print(f"{aufbau:10s} {methode:10s}: {richtig}/{gesamt} richtig, {falsch} falsch, "
                  f"{gesamt - richtig - falsch} unsicher{zusatz}")


if __name__ == "__main__":
    main()
