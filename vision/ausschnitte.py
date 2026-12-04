"""Gemeinsame Hilfsfunktionen: Slots laden, End-Ausschnitte bilden, Slot-Ergebnis, Anzeige.

End-Ausschnitte werden so gedreht/gespiegelt, dass das Terminal immer LINKS im Ausschnitt liegt
und der Batteriekörper nach rechts weggeht. So sehen alle Terminals für das Modell gleich aus.
Liegt ein Slot hochkant im Bild (höher als breit), gelten oben/unten statt links/rechts.
"""
import json

import cv2

import vision_config as config

# Ergebnis als Zahl, z. B. für PolyScope
CODES = {"leer": 0, "plus_links": 1, "plus_oben": 1, "plus_rechts": 2, "plus_unten": 2,
         "plus": 1, "minus": 2, "unsicher": -1}


def lade_slots():
    if not config.SLOTS_DATEI.exists():
        raise RuntimeError("Noch keine Slots festgelegt – erst slots_einrichten.py starten.")
    return [tuple(s) for s in json.loads(config.SLOTS_DATEI.read_text())]


def speichere_slots(slots):
    config.SLOTS_DATEI.write_text(json.dumps([list(map(int, s)) for s in slots]))


def hochkant(slot):
    return slot[3] > slot[2]


def enden(bild, slot):
    """Liste der End-Ausschnitte eines Slots (1 oder 2), normiert: Terminal links."""
    x, y, w, h = slot
    s = bild[y:y + h, x:x + w]
    if config.ENDEN_PRO_SLOT == 1:
        return [s]
    if hochkant(slot):
        n = max(1, int(h * config.ENDE_ANTEIL))
        oben = cv2.rotate(s[:n], cv2.ROTATE_90_COUNTERCLOCKWISE)   # oben -> links
        unten = cv2.rotate(s[h - n:], cv2.ROTATE_90_CLOCKWISE)     # unten -> links
        return [oben, unten]
    n = max(1, int(w * config.ENDE_ANTEIL))
    return [s[:, :n], cv2.flip(s[:, w - n:], 1)]                   # rechts gespiegelt


def end_rechtecke(slot):
    """Rechtecke der End-Ausschnitte im Bild (nur für die Anzeige)."""
    x, y, w, h = slot
    if config.ENDEN_PRO_SLOT == 1:
        return [slot]
    if hochkant(slot):
        n = int(h * config.ENDE_ANTEIL)
        return [(x, y, w, n), (x, y + h - n, w, n)]
    n = int(w * config.ENDE_ANTEIL)
    return [(x, y, n, h), (x + w - n, y, n, h)]


def belegungen(slot):
    """Mögliche Belegungen eines Slots und die Klasse jedes Endes dazu (fürs Aufnehmen)."""
    if config.ENDEN_PRO_SLOT == 1:
        return [("plus", ["plus"]), ("minus", ["minus"]), ("leer", ["leer"])]
    a, b = ("oben", "unten") if hochkant(slot) else ("links", "rechts")
    return [(f"plus_{a}", ["plus", "minus"]), (f"plus_{b}", ["minus", "plus"]), ("leer", ["leer", "leer"])]


def slot_ergebnis(slot, end_klassen):
    """end_klassen: [(klasse, sicherheit), ...] je Ende -> (ergebnis, sicherheit)."""
    klassen = [k if s >= config.MIN_SICHERHEIT else "unsicher" for k, s in end_klassen]
    sicherheit = min(s for _, s in end_klassen)
    if len(klassen) == 1:
        return klassen[0], sicherheit
    a, b = ("oben", "unten") if hochkant(slot) else ("links", "rechts")
    paar = tuple(klassen)
    if paar == ("plus", "minus"):
        return f"plus_{a}", sicherheit
    if paar == ("minus", "plus"):
        return f"plus_{b}", sicherheit
    if paar == ("leer", "leer"):
        return "leer", sicherheit
    return "unsicher", sicherheit


FARBEN = {"plus": (0, 0, 255), "minus": (255, 120, 0), "leer": (160, 160, 160), "unsicher": (0, 200, 255)}


def zeichne(bild, slots, end_klassen=None, ergebnisse=None, texte=None):
    """Slots (+ optional Klassen je Ende und Ergebnis je Slot) ins Bild zeichnen."""
    out = bild.copy()
    for i, slot in enumerate(slots):
        x, y, w, h = slot
        cv2.rectangle(out, (x, y), (x + w, y + h), (255, 255, 255), 2)
        for j, (ex, ey, ew, eh) in enumerate(end_rechtecke(slot)):
            farbe = (200, 200, 200)
            if end_klassen:
                k, s = end_klassen[i][j]
                farbe = FARBEN.get(k if s >= config.MIN_SICHERHEIT else "unsicher", farbe)
                cv2.putText(out, f"{k} {s:.2f}", (ex + 3, ey + eh - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, farbe, 2)
            cv2.rectangle(out, (ex, ey), (ex + ew, ey + eh), farbe, 1)
        titel = f"Slot {i + 1}"
        if ergebnisse:
            titel += f": {ergebnisse[i][0]}"
        if texte:
            titel += f"  {texte[i]}"
        (tw, th), _ = cv2.getTextSize(titel, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1)
        ty = max(th + 6, y - 6)
        cv2.rectangle(out, (x, ty - th - 5), (x + tw + 6, ty + 4), (0, 0, 0), -1)
        cv2.putText(out, titel, (x + 3, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return out
