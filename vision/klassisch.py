"""Klassischer Weg ohne KI: Vergleich mit Referenzbildern (für festen Aufbau, gleiches Licht).

Mit ▶ starten. Bedienung im Fenster:
  p   Referenz: ALLE Slots mit Pluspol zur Kamera (bei 2 Enden: Pluspol links bzw. oben)
  m   Referenz: ALLE Slots mit Minuspol zur Kamera (bei 2 Enden: Pluspol rechts bzw. unten)
  l   Referenz: alle Slots LEER (nötig, damit leere Slots erkannt werden)
  c   alle Referenzen löschen
  q   beenden
Sobald Referenzen da sind, wird live erkannt.
"""
import cv2

import ausschnitte
import vision_config as config

MIN_ABSTAND = 0.03   # so viel besser muss die beste Klasse als die zweitbeste sein
RAND = 0.12          # Referenz wird um diesen Anteil beschnitten -> darf im Ausschnitt verrutschen


def _vorbereiten(ausschnitt):
    """Kantenbild statt Farbe: unabhängig von Farbe der Hülle und Helligkeit."""
    g = cv2.GaussianBlur(cv2.cvtColor(ausschnitt, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0)
    gy = cv2.Sobel(g, cv2.CV_32F, 0, 1)
    return cv2.magnitude(gx, gy)


def _mitte(bild):
    h, w = bild.shape[:2]
    dy, dx = int(h * RAND), int(w * RAND)
    return bild[dy:h - dy, dx:w - dx]


def lade_referenzen(slots):
    """refs[slot_index][klasse] = Liste von Graubildern"""
    refs = [{k: [] for k in config.KLASSEN} for _ in slots]
    for pfad in config.REFERENZ_ORDNER.glob("s*_*.png"):
        s, klasse = pfad.stem.split("_")[:2]
        i = int(s[1:]) - 1
        if i < len(slots) and klasse in refs[i]:
            refs[i][klasse].append(_mitte(_vorbereiten(cv2.imread(str(pfad)))))
    return refs


def referenz_aufnehmen(bild, slots, belegung_index):
    """belegung_index: 0 = plus (links/oben), 1 = minus (bzw. plus rechts/unten), 2 = leer"""
    config.REFERENZ_ORDNER.mkdir(exist_ok=True)
    for i, slot in enumerate(slots):
        name, klassen = ausschnitte.belegungen(slot)[belegung_index]
        for j, (a, k) in enumerate(zip(ausschnitte.enden(bild, slot), klassen)):
            cv2.imwrite(str(config.REFERENZ_ORDNER / f"s{i + 1}_{k}_b{belegung_index}_e{j + 1}.png"), a)
    print(f"Referenz '{ausschnitte.belegungen(slots[0])[belegung_index][0]}' gespeichert.")


def klassifiziere(bild, slots, refs):
    """-> je Slot eine Liste [(klasse, score), ...] je Ende"""
    alle = []
    for i, slot in enumerate(slots):
        je_ende = []
        # Leer-Erkennung über die Kantenstärke (leerer Slot = wenig Kanten), falls Leer-Referenz da
        e_leer = [float(r.mean()) for r in refs[i]["leer"]]
        e_voll = [float(r.mean()) for k in ("plus", "minus") for r in refs[i][k]]
        for a in ausschnitte.enden(bild, slot):
            kanten = _vorbereiten(a)
            if e_leer and e_voll:
                e, el, ev = float(_mitte(kanten).mean()), sum(e_leer) / len(e_leer), sum(e_voll) / len(e_voll)
                if abs(e - el) < abs(e - ev):
                    je_ende.append(("leer", 1 - abs(e - el) / (abs(ev - el) + 1e-6)))
                    continue
            scores = {}
            for k, bilder in refs[i].items():
                if k == "leer":
                    continue
                for ref in bilder:
                    if ref.shape[0] > kanten.shape[0] or ref.shape[1] > kanten.shape[1]:
                        continue  # Slot wurde neu eingerichtet -> Referenz passt nicht mehr
                    # beste Übereinstimmung über alle Verschiebungen
                    s = float(cv2.matchTemplate(kanten, ref, cv2.TM_CCOEFF_NORMED).max())
                    scores[k] = max(scores.get(k, -1.0), s)
            if not scores:
                je_ende.append(("unsicher", 0.0))
                continue
            rang = sorted(scores.items(), key=lambda kv: -kv[1])
            bester, s = rang[0]
            if len(rang) > 1 and s - rang[1][1] < MIN_ABSTAND:
                bester = "unsicher"
            je_ende.append((bester, max(0.0, s)))
        alle.append(je_ende)
    return alle


def main():
    from kamera import Kamera

    slots = ausschnitte.lade_slots()
    refs = lade_referenzen(slots)
    print(__doc__)
    with Kamera() as kam:
        while True:
            bild = kam.bild()
            if any(any(r.values()) for r in refs):
                ende = klassifiziere(bild, slots, refs)
                erg = [ausschnitte.slot_ergebnis(s, e) for s, e in zip(slots, ende)]
                anzeige = ausschnitte.zeichne(bild, slots, ende, erg)
            else:
                anzeige = ausschnitte.zeichne(bild, slots)
                cv2.putText(anzeige, "Keine Referenz - alle Slots mit Pluspol belegen und p druecken",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow("Klassisch", anzeige)
            taste = cv2.waitKey(30 if kam.dateien is None else 0) & 0xFF
            if taste in (ord("q"), 27):
                break
            if taste in (ord("p"), ord("m"), ord("r"), ord("l")):
                referenz_aufnehmen(bild, slots, {"p": 0, "m": 1, "r": 1, "l": 2}[chr(taste)])
                refs = lade_referenzen(slots)
            if taste == ord("c"):
                for p in config.REFERENZ_ORDNER.glob("*.png"):
                    p.unlink()
                refs = lade_referenzen(slots)
                print("Referenzen gelöscht.")
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
