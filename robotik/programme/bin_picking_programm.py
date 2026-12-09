"""Bin-Picking: Gummiteil aus der Kiste greifen und auf den Warenträger stülpen (Interpreter-Modus).

Vorbereitung (echter Roboter): Pendant-Programm mit „Gripper Activate“ + Script interpreter_mode() starten,
config.GREIFER_TCP eintragen, Posen ueber_kiste / ueber_traeger / traeger_griff mit einlernen.py anlegen.
Simulation: Python startet das Interpreter-Programm selbst.

Start mit ▶ oder:
    .\\.venv\\Scripts\\python robotik\\programme\\bin_picking_programm.py [sim|real|IP] [--labels] [--trocken] [--schritt]

  --labels   Teile aus den gelabelten Aufnahmen statt Kamera + Modell (Test ohne Modell/Kamera)
  --trocken  alles rechnen und anzeigen, nicht fahren
  --schritt  vor JEDER Fahrt bestätigen (erster Lauf am echten Roboter!)

Pro Zyklus: Fotopose -> Foto -> bester Plan -> Vorschau -> Enter = fahren, n = nächster Kandidat, q = Ende.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # robotik/
import numpy as np  # noqa: E402

import config  # noqa: E402
from bin_picking.geometrie import verschoben  # noqa: E402
from bin_picking.greifen import griffe_berechnen, teil_pruefen  # noqa: E402
from bin_picking.planung import bester_plan, traeger_teil  # noqa: E402
from bin_picking import vorschau  # noqa: E402
from ur import poses  # noqa: E402
from ur.robot import fmt  # noqa: E402

FENSTER = "Bin-Picking"


def posen_laden(kal, tcp, is_sim=True) -> dict:
    """Fotopose aus der Kalibrierung, Zwischenposen und Träger aus poses.json (Gelenke + eigene Kinematik)."""
    from einlernen import pose_matrix
    if kal.fotopose_grad is None:
        raise RuntimeError("Kalibrierung ohne Fotopose (manuell kalibriert) – neu kalibrieren mit Roboter.")
    fehlend = [n for n in ("ueber_kiste", "ueber_traeger", "traeger_griff") if n not in poses.load()]
    if fehlend:
        raise RuntimeError(f"Posen fehlen in poses.json: {', '.join(fehlend)} – mit einlernen.py anlegen.")
    aus_sim = [n for n in ("ueber_kiste", "ueber_traeger", "traeger_griff") if poses.get(n).get("sim")]
    if aus_sim and not is_sim:
        raise RuntimeError(f"Posen {', '.join(aus_sim)} stammen aus der Simulation – am echten Roboter mit "
                           "einlernen.py neu einlernen.")
    q_ueber_kiste = np.array(poses.joints_to_rad(poses.get("ueber_kiste")["joints"]))
    q_foto = np.radians(kal.fotopose_grad)
    q_foto = q_foto + np.round((q_ueber_kiste - q_foto) / (2 * np.pi)) * 2 * np.pi   # gleiche Umdrehung wie
    return {"q_foto": q_foto,                                                     # ueber_kiste, kein Rundum
            "q_ueber_kiste": q_ueber_kiste,
            "q_ueber_traeger": np.array(poses.joints_to_rad(poses.get("ueber_traeger")["joints"])),
            "T_traeger_teil": traeger_teil(pose_matrix("traeger_griff", tcp))}


def _fahrten(plan, posen):
    """Die Fahrten eines Zyklus: (Methode, Argument, Geschwindigkeit, Beschreibung)."""
    rueckzug = verschoben(plan.T_ablage, dz=config.RUECKZUG_MM)
    return [
        ("greifer_auf", None, None, "Greifer auf"),
        ("move_j_rad", posen["q_ueber_kiste"], None, "über die Kiste"),
        ("move_j_rad", plan.q_ueber_griff, None, "über den Griff"),
        ("move_l_matrix", plan.T_griff, 0.3, "runter zum Griff"),
        ("greifer_zu", None, None, "Greifer zu"),
        ("move_l_matrix", plan.T_ueber_griff, 0.3, "hoch"),
        ("move_j_rad", posen["q_ueber_kiste"], None, "über die Kiste"),
        ("move_j_rad", posen["q_ueber_traeger"], None, "über den Träger"),
        ("move_j_rad", plan.q_vor, None, "Teil gekippt über den Dorn"),
        ("move_l_matrix", plan.T_ablage, config.AUFSTECK_SPEED, "aufstecken"),
        ("greifer_auf", None, None, "Greifer auf"),
        ("move_l_matrix", rueckzug, 0.3, "Rückzug nach oben"),
        ("move_j_rad", posen["q_ueber_traeger"], None, "über den Träger"),
        ("aufraeumen", None, None, "Interpreter aufräumen"),
    ]


def _frage(bestaetigen, text, erlaubt=("", "n", "q")):
    """So lange fragen, bis eine erlaubte Antwort kommt (nur Enter = ja; 'j', Tippfehler usw. zählen nicht)."""
    while True:
        antwort = bestaetigen(text)
        if antwort in erlaubt:
            return antwort
        print(f"  Bitte nur {' / '.join(a or 'Enter' for a in erlaubt)}.")


def zyklus(robot, quelle, kal, tcp, posen, bestaetigen, trocken=False, schritt=False, zeigen=None) -> str:
    """Ein Durchlauf. Rückgabe: "abgelegt" | "geplant" (trocken) | "nichts" | "abgebrochen" | "ende"."""
    if schritt and _frage(bestaetigen, "Fahrt in die Fotopose?  (Enter = ja, n/q = Ende)") != "":
        return "abgebrochen"
    robot.move_j_rad(posen["q_foto"])
    try:
        kal.pruefe_fotopose(robot.joints())
    except RuntimeError as e:
        print(f"  {e}")
        return "abgebrochen"
    teile, aufnahme = quelle.finde_teile()
    if aufnahme is None:
        return "ende"

    kandidaten, alle_griffe, alle_plaene = [], [], []
    for t in teile:
        griffe = griffe_berechnen(t, kal, aufnahme)
        alle_griffe += griffe
        if not griffe:
            continue
        plan, plaene = bester_plan(griffe, posen["T_traeger_teil"], posen["q_ueber_kiste"],
                                   posen["q_ueber_traeger"], tcp)
        alle_plaene += plaene
        if plan is not None:
            kandidaten.append(plan)
    print(f"{len(teile)} Teile, {len(kandidaten)} mit gültigem Plan")
    if not kandidaten:
        for t in teile[:6]:
            gruende = teil_pruefen(t) or [g for gr in alle_griffe if gr.teil is t for g in gr.gruende] or \
                [g for p in alle_plaene if p.griff.teil is t for g in p.gruende]
            print(f"  {t.lage}: {', '.join(dict.fromkeys(gruende)) or '?'}")
        if zeigen:
            zeigen(vorschau.zeichnen(aufnahme, teile, alle_griffe, alle_plaene, None, kal,
                                     ["Kein Teil greifbar - Kiste schuetteln, Enter = neues Foto"]))
        return "nichts"

    for plan in kandidaten:
        if zeigen:
            zeigen(vorschau.zeichnen(aufnahme, teile, alle_griffe, alle_plaene, plan, kal,
                                     ["Enter = fahren, n = naechster Kandidat, q = Ende"]))
        print(f"Plan: Griff bei {fmt(plan.T_griff[:3, 3])} mm, Variante {plan.griff.variante}°, "
              f"Anfahrt Träger {plan.anfahrt_grad:.0f}°")
        antwort = _frage(bestaetigen, "Enter = fahren, n = nächster Kandidat, q = Ende")
        if antwort == "q":
            return "abgebrochen"
        if antwort == "n":
            continue
        for methode, arg, speed, text in _fahrten(plan, posen):
            if trocken:
                print(f"  (trocken) {text}")
                continue
            if schritt and methode not in ("aufraeumen",):
                if _frage(bestaetigen, f"Nächste Fahrt: {text}  (Enter = ja, n/q = Ende)") != "":
                    return "abgebrochen"
            if arg is None:
                getattr(robot, methode)()
            elif speed is None:
                getattr(robot, methode)(arg)
            else:
                getattr(robot, methode)(arg, speed=speed)
        return "geplant" if trocken else "abgelegt"
    return "nichts"


def main():
    import cv2
    from kalibrieren import Kalibrierung
    from bin_picking.quelle import LabelQuelle, LiveQuelle

    trocken, schritt = "--trocken" in sys.argv, "--schritt" in sys.argv
    from ur.interpreter import greifer_tcp
    from ur.robot import resolve_ip
    is_sim = resolve_ip() == config.IP_SIM
    tcp = greifer_tcp(is_sim)
    kal = Kalibrierung.laden()
    posen = posen_laden(kal, tcp, is_sim)
    quelle = LabelQuelle() if "--labels" in sys.argv else LiveQuelle()

    def zeigen(bild):
        vorschau_anzeigen(bild)

    def vorschau_anzeigen(bild):
        import kamera as km
        km.anzeigen(FENSTER, bild)
        cv2.waitKey(1)

    def bestaetigen(text):
        return input(f"  {text} > ").strip().lower()

    if trocken:
        from types import SimpleNamespace
        robot = SimpleNamespace(move_j_rad=lambda q, speed=None: None, joints=lambda: list(kal.fotopose_grad))
        print("TROCKENLAUF – der Roboter wird nicht bewegt.")
        ctx = None
    else:
        from ur import verbinden
        robot = verbinden()
        ctx = robot
        if _frage(bestaetigen, "Roboter fährt jetzt in die Fotopose. Arbeitsraum frei?  (Enter = ja, q = Ende)",
                  ("", "q")) == "q":
            robot.disconnect()
            return
    try:
        while True:
            ergebnis = zyklus(robot, quelle, kal, tcp, posen, bestaetigen, trocken, schritt, zeigen)
            print(f"=> {ergebnis}")
            if ergebnis == "ende":
                print("Keine weiteren Aufnahmen.")
                break
            if ergebnis == "abgebrochen" and input("  Ende? (Enter = ja, n = weiter) ").strip().lower() != "n":
                break
            if ergebnis == "nichts" and input("  Enter = neues Foto, q = Ende ").strip().lower() == "q":
                break
    finally:
        quelle.schliessen()
        if ctx is not None:
            ctx.disconnect()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
