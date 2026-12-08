"""Aufnahmen labeln (▶ starten): pro Teil eine Box und 3 Punkte – Kopf, Fuß, Nase.

    Kopf = Mitte der Oberseite (kleines Loch)   Fuß = Mitte der großen Öffnung   Nase = Spitze des Flansches

Maus
    Ziehen (auf freier Fläche)   neues Teil: Box aufziehen, danach Kopf, Fuß, Nase anklicken
    Punkt ziehen                 Punkt verschieben
    Klick in eine Box            Teil auswählen (gelb)
Tasten
    x               beim Setzen: aktueller Punkt ist NICHT sichtbar (verdeckt / zeigt nach unten)
    k / f / n       ausgewähltes Teil: Kopf / Fuß / Nase sichtbar <-> unsichtbar umschalten
    Entf / d        ausgewähltes Teil löschen
    u, Strg+Z       rückgängig (beim Punktesetzen: nur den letzten Punkt)
    Enter / Leer    speichern + nächstes Bild        (Bild ohne Teile -> keine Datei, zählt nicht)
    a / Pfeil links zurück (ohne Speichern),   Pfeil rechts = speichern + weiter
    h               Hilfe ein/aus
    v               Bild unbrauchbar (Hand, unscharf ...) -> nach daten/aussortiert/ verschieben
    q / Esc         Ende; speichert, was du geändert hast (ungeänderte Vorschläge nicht)

Regeln: jedes Teil labeln, das zu mehr als etwa 30 % sichtbar ist. Verdeckte Punkte mit x überspringen.
Liegt schon ein Modell vor (modelle/teile_pose.pt), schlägt es die Boxen vor (orange). Das Tool springt
von Box zu Box: K, F, N klicken (x = verdeckt), d = Box ist kein Teil. Fehlende Teile danach selbst aufziehen.
Nicht bearbeitete Vorschläge werden nicht gespeichert.

    python labeln.py <ordner>     # anderer Bilderordner als daten/aufnahmen
    python labeln.py 150501 150507   # nur diese Bilder (Teil des Namens reicht)
"""
import copy
import sys
from pathlib import Path

import cv2

import kamera as km
import vision_config as config

FARBEN = [(0, 0, 255), (0, 200, 0), (255, 0, 255)]   # Kopf rot, Fuß grün, Nase magenta
KUERZEL = ["K", "F", "N"]
PFEIL_LINKS, PFEIL_RECHTS, ENTF = 2424832, 2555904, 3014656
GREIF_RADIUS = 12      # Pixel (Anzeige), in denen ein Klick einen Punkt "trifft"
FENSTER = "Labeln"
# Punkte vom Modell übernehmen? Erst einschalten, wenn das Modell die Punkte zuverlässig trifft.
# Aus: das Modell schlägt nur Boxen vor, das Tool springt von Box zu Box und man klickt K, F, N.
VORSCHLAG_PUNKTE = False


# --- Labels lesen / schreiben (YOLO-pose) -------------------------------------
def label_pfad(bild_pfad):
    return config.LABELS / f"{km.name_von(bild_pfad)}.txt"


def labels_laden(pfad, w, h):
    teile = []
    for zeile in pfad.read_text().splitlines():
        z = [float(v) for v in zeile.split()]
        if len(z) < 14:
            continue
        cx, cy, bw, bh = z[1] * w, z[2] * h, z[3] * w, z[4] * h
        kp = [[z[5 + 3 * i] * w, z[6 + 3 * i] * h, int(z[7 + 3 * i])] for i in range(3)]
        teile.append({"box": [cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2], "kp": kp})
    return teile


def labels_speichern(pfad, teile, w, h):
    zeilen = []
    for t in teile:
        if t.get("offen"):      # Vorschlag nicht bearbeitet -> nicht speichern
            continue
        x0, y0, x1, y1 = t["box"]
        x0, x1 = sorted((max(0, x0), min(w, x1)))
        y0, y1 = sorted((max(0, y0), min(h, y1)))
        werte = [f"{(x0 + x1) / 2 / w:.6f}", f"{(y0 + y1) / 2 / h:.6f}", f"{(x1 - x0) / w:.6f}", f"{(y1 - y0) / h:.6f}"]
        for x, y, v in t["kp"]:
            werte += [f"{x / w:.6f}", f"{y / h:.6f}", "2"] if v else ["0", "0", "0"]
        zeilen.append("0 " + " ".join(werte))
    if not zeilen:              # nichts gelabelt (übersprungen) -> keine Datei, sonst lernt das Modell "keine Teile"
        pfad.unlink(missing_ok=True)
        return
    pfad.parent.mkdir(parents=True, exist_ok=True)
    pfad.write_text("\n".join(zeilen))


def iou(a, b):
    x0, y0, x1, y1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    schnitt = max(0, x1 - x0) * max(0, y1 - y0)
    return schnitt / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - schnitt + 1e-9)


def vorschlaege(modell, bild):
    groesse = modell.overrides.get("imgsz", config.BILDGROESSE)     # Bildgröße wie im Training
    r = modell.predict(bild, imgsz=groesse, conf=0.35, verbose=False)[0]
    if r.keypoints is None:
        return []
    teile = []
    for box, kp in zip(r.boxes.xyxy.cpu().numpy(), r.keypoints.data.cpu().numpy()):
        if VORSCHLAG_PUNKTE:
            teile.append({"box": [float(v) for v in box],
                          "kp": [[float(x), float(y), 2] if c >= config.KP_SICHTBAR else [0.0, 0.0, 0]
                                 for x, y, c in kp]})
        else:   # nur die Box; "offen" = Punkte müssen noch geklickt werden
            teile.append({"box": [float(v) for v in box], "kp": [[0.0, 0.0, 0] for _ in range(3)],
                          "offen": True})
    return teile


# --- Editor --------------------------------------------------------------------
class Editor:
    def __init__(self, bild, teile, f):
        self.bild, self.teile, self.f = bild, teile, f
        self.auswahl = None          # Index des ausgewählten Teils
        self.setzen = None           # (Teil-Index, nächster Punkt 0..2) während ein neues Teil entsteht
        self.start = self.ziehen = self.rahmen = None
        self.verlauf = []
        self.hilfe = False
        self.geaendert = False       # wurde irgendetwas angefasst? (für q = nur Geändertes speichern)
        self.naechstes_offenes()

    def naechstes_offenes(self):
        """Zum nächsten Box-Vorschlag ohne Punkte springen (dort direkt K, F, N klicken)."""
        offen = [i for i, t in enumerate(self.teile) if t.get("offen")]
        self.setzen = (offen[0], 0) if offen else None
        self.auswahl = offen[0] if offen else self.auswahl

    def merken(self):
        self.geaendert = True
        self.verlauf.append(copy.deepcopy(self.teile))

    def rueckgaengig(self):
        if self.verlauf:
            self.teile = self.verlauf.pop()
            self.auswahl = self.setzen = None
            self.naechstes_offenes()

    def punkt_unter(self, x, y):
        bester, dist = None, GREIF_RADIUS / self.f
        for i, t in enumerate(self.teile):
            for j, (px, py, v) in enumerate(t["kp"]):
                d = ((px - x) ** 2 + (py - y) ** 2) ** 0.5
                if v and d < dist:
                    bester, dist = (i, j), d
        return bester

    def teil_unter(self, x, y):
        treffer = [(abs((t["box"][2] - t["box"][0]) * (t["box"][3] - t["box"][1])), i)
                   for i, t in enumerate(self.teile)
                   if min(t["box"][0], t["box"][2]) <= x <= max(t["box"][0], t["box"][2])
                   and min(t["box"][1], t["box"][3]) <= y <= max(t["box"][1], t["box"][3])]
        return min(treffer)[1] if treffer else None     # kleinste Box gewinnt (überlappende Teile)

    def maus(self, ereignis, mx, my, *_):
        x, y = mx / self.f, my / self.f
        if ereignis == cv2.EVENT_LBUTTONDOWN:
            self.start = (x, y)
            if self.setzen is None:
                self.ziehen = self.punkt_unter(x, y)
                if self.ziehen:
                    self.merken()
                    self.auswahl = self.ziehen[0]
        elif ereignis == cv2.EVENT_MOUSEMOVE and self.start is not None:
            if self.ziehen:
                i, j = self.ziehen
                self.teile[i]["kp"][j][:2] = [x, y]
            elif self.setzen is None or self.setzen[1] == 0:
                self.rahmen = (*self.start, x, y)
        elif ereignis == cv2.EVENT_LBUTTONUP and self.start is not None:
            weg = ((x - self.start[0]) ** 2 + (y - self.start[1]) ** 2) ** 0.5 * self.f
            # Ziehen = neue Box. Auch während ein Vorschlag auf seinen Kopf wartet: der Vorschlag
            # bleibt dann offen und kommt nach dem neuen Teil wieder dran.
            neue_box = not self.ziehen and weg > 6 and (self.setzen is None or self.setzen[1] == 0)
            if self.setzen is not None and not neue_box:  # Punkte eines Teils setzen (Klick)
                i, j = self.setzen
                self.teile[i]["kp"][j] = [x, y, 2]
                self._naechster_punkt()
            elif self.ziehen:
                pass
            elif neue_box:                                # neue Box
                self.merken()
                x0, y0 = self.start
                self.teile.append({"box": [min(x0, x), min(y0, y), max(x0, x), max(y0, y)],
                                   "kp": [[0.0, 0.0, 0] for _ in range(3)]})
                self.auswahl = len(self.teile) - 1
                self.setzen = (self.auswahl, 0)
            else:
                self.auswahl = self.teil_unter(x, y)
            self.start = self.ziehen = self.rahmen = None

    def _naechster_punkt(self):
        self.geaendert = True
        i, j = self.setzen
        if j < 2:
            self.setzen = (i, j + 1)
        else:
            self.teile[i].pop("offen", None)
            self.setzen = None
            self.naechstes_offenes()

    def taste(self, t):
        """Gibt 'weiter', 'zurueck', 'ende' oder None zurück."""
        z = chr(t) if 0 < t < 256 else ""
        if self.setzen is not None and z == "x":
            i, j = self.setzen
            self.teile[i]["kp"][j] = [0.0, 0.0, 0]
            self._naechster_punkt()
        elif z in "kfn" and z and self.auswahl is not None and self.setzen is None:
            self.merken()
            j = "kfn".index(z)
            kp = self.teile[self.auswahl]["kp"][j]
            if kp[2]:
                self.teile[self.auswahl]["kp"][j] = [0.0, 0.0, 0]
            else:   # wieder sichtbar: in die Boxmitte setzen, dann an die richtige Stelle ziehen
                b = self.teile[self.auswahl]["box"]
                self.teile[self.auswahl]["kp"][j] = [(b[0] + b[2]) / 2, (b[1] + b[3]) / 2, 2]
        elif (t == ENTF or z == "d") and self.auswahl is not None:
            self.merken()
            del self.teile[self.auswahl]
            self.auswahl = self.setzen = None
            self.naechstes_offenes()
        elif z == "u" or t in (8, 26):                   # u, Rücktaste, Strg+Z
            if self.setzen is not None and self.setzen[1] > 0:   # beim Punktesetzen: nur letzten Punkt zurück
                i, j = self.setzen
                self.teile[i]["kp"][j - 1] = [0.0, 0.0, 0]
                self.setzen = (i, j - 1)
            else:
                self.rueckgaengig()
        elif z == "h":
            self.hilfe = not self.hilfe
        elif t in (13, 32, PFEIL_RECHTS):
            return "weiter"
        elif t == PFEIL_LINKS or z == "a":
            return "zurueck"
        elif z == "v":
            return "verwerfen"
        elif z == "q" or t == 27:
            return "ende"
        return None

    def zeichnen(self, kopfzeile):
        b = cv2.resize(self.bild, None, fx=self.f, fy=self.f) if self.f != 1 else self.bild.copy()
        for i, t in enumerate(self.teile):
            x0, y0, x1, y1 = (int(v * self.f) for v in t["box"])
            farbe = (0, 255, 255) if i == self.auswahl else (0, 140, 255) if t.get("offen") else (0, 220, 0)
            cv2.rectangle(b, (x0, y0), (x1, y1), farbe, 2 if i == self.auswahl else 1)
            sichtbar = [(int(px * self.f), int(py * self.f)) if v else None for px, py, v in t["kp"]]
            if sichtbar[0] and sichtbar[1]:
                cv2.line(b, sichtbar[0], sichtbar[1], farbe, 1)
            for j, p in enumerate(sichtbar):
                if p:
                    cv2.circle(b, p, 5, FARBEN[j], -1)
                    cv2.circle(b, p, 5, (255, 255, 255), 1)
                    cv2.putText(b, KUERZEL[j], (p[0] + 6, p[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, FARBEN[j], 2)
        if self.rahmen:
            x0, y0, x1, y1 = (int(v * self.f) for v in self.rahmen)
            cv2.rectangle(b, (x0, y0), (x1, y1), (0, 255, 255), 1)
        if self.setzen is not None:
            hinweis = f"klicke {config.KEYPOINTS[self.setzen[1]].upper()}   (x = nicht sichtbar, d = kein Teil)"
            offen = sum(1 for t in self.teile if t.get("offen"))
            if offen:
                hinweis += f"   noch {offen} Vorschlaege"
        else:
            hinweis = "Box ziehen = neues Teil | Enter = weiter | h = Hilfe"
        cv2.rectangle(b, (0, 0), (b.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(b, f"{kopfzeile}   Teile: {len(self.teile)}   {hinweis}", (8, 21),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
        if self.hilfe:
            for n, zeile in enumerate(__doc__.splitlines()[2:20]):
                cv2.putText(b, zeile, (10, 60 + 22 * n), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
                cv2.putText(b, zeile, (10, 60 + 22 * n), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        return b


def main():
    args = sys.argv[1:]
    ordner = Path(args.pop(0)) if args and Path(args[0]).is_dir() else config.AUFNAHMEN
    bilder = km.aufnahmen_im_ordner(ordner) if ordner.is_dir() else []
    if args:    # nur bestimmte Bilder, z. B.  python labeln.py 150501 150507
        bilder = [b for b in bilder if any(a in b.name for a in args)]
    if not bilder:
        print(f"Keine Aufnahmen in {ordner} – erst aufnehmen.py.")
        return
    modell = None
    if config.MODELL.exists():
        from ultralytics import YOLO
        modell = YOLO(str(config.MODELL))
        print(f"Vorschläge vom Modell {config.MODELL}")
    offen = [i for i, p in enumerate(bilder) if not label_pfad(p).exists()]
    i = offen[0] if offen else 0
    print(__doc__)
    cv2.namedWindow(FENSTER)
    while 0 <= i < len(bilder):
        pfad = bilder[i]
        bild = cv2.imread(str(pfad))
        h, w = bild.shape[:2]
        lp = label_pfad(pfad)
        if lp.exists():
            teile, quelle = labels_laden(lp, w, h), "gelabelt"
            if modell is not None:      # Teile, die das Modell sieht, die aber noch kein Label haben
                teile += [v for v in vorschlaege(modell, bild)
                          if max([iou(v["box"], t["box"]) for t in teile] or [0]) < 0.3]
        elif modell is not None:
            teile, quelle = vorschlaege(modell, bild), "VORSCHLAG"
        else:
            teile, quelle = [], "neu"
        ed = Editor(bild, teile, min(1.0, 1600 / w, 900 / h))
        cv2.setMouseCallback(FENSTER, ed.maus)
        fertig = len([p for p in bilder if label_pfad(p).exists()])
        aktion = None
        while aktion is None:
            cv2.imshow(FENSTER, ed.zeichnen(f"[{i + 1}/{len(bilder)}] {km.name_von(pfad)} ({quelle}) "
                                            f"- {fertig} gelabelt"))
            t = cv2.waitKeyEx(20)
            if t != -1:
                aktion = ed.taste(t)
            if cv2.getWindowProperty(FENSTER, cv2.WND_PROP_VISIBLE) < 1:
                aktion = "ende"
        if aktion == "verwerfen":
            ziel = config.DATEN / "aussortiert"
            ziel.mkdir(parents=True, exist_ok=True)
            for datei in pfad.parent.glob(f"{km.name_von(pfad)}_*"):
                datei.rename(ziel / datei.name)
            lp.unlink(missing_ok=True)
            print(f"aussortiert: {km.name_von(pfad)} -> {ziel}")
            del bilder[i]
            continue
        # Weiter = bestätigt. Beim Beenden nur speichern, was angefasst wurde (sonst landen
        # ungeprüfte Vorschläge im Training).
        if aktion == "weiter" or (aktion == "ende" and (ed.geaendert or quelle == "gelabelt")):
            labels_speichern(lp, ed.teile, w, h)
        if aktion == "ende":
            break
        i += 1 if aktion == "weiter" else -1
        i = max(i, 0)
    cv2.destroyAllWindows()
    gelabelt = len([p for p in bilder if label_pfad(p).exists()])
    print(f"{gelabelt} von {len(bilder)} Bildern gelabelt ({config.LABELS})")


if __name__ == "__main__":
    main()
