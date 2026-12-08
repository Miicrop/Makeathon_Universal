import sys
from pathlib import Path

import numpy as np
import pytest

from fakes import FakeRobot
from kalibrieren import Kalibrierung
from bin_picking.geometrie import rahmen
from bin_picking.planung import traeger_teil
from bin_picking.quelle import LabelQuelle
from ur.kinematik import ik_naechste

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "programme"))
from bin_picking_programm import zyklus  # noqa: E402

UNTEN = np.diag([1.0, -1.0, -1.0])


def _unten(p):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = UNTEN, p
    return T


@pytest.fixture
def kal():
    return Kalibrierung.laden()


@pytest.fixture
def posen(kal):
    q_foto = np.radians(kal.fotopose_grad)
    richtung = np.array([0.11, -0.99, 0.0]) / np.linalg.norm([0.11, -0.99])
    T_tg = rahmen((0, 0, -1), np.cross(richtung, (0, 0, -1)), richtung, (70, -614, -60))
    return {"q_foto": q_foto,
            "q_ueber_kiste": ik_naechste(_unten((-183, -661, 100)), q_foto),
            "q_ueber_traeger": ik_naechste(_unten((70, -614, 150)), q_foto),
            "T_traeger_teil": traeger_teil(T_tg)}


class LeereQuelle:
    def finde_teile(self):
        from kamera import Aufnahme
        return [], Aufnahme(np.zeros((720, 1280, 3), np.uint8), None, None, "leer")


class SpionQuelle(LeereQuelle):
    aufrufe = 0

    def finde_teile(self):
        self.aufrufe += 1
        return super().finde_teile()


def _quelle():
    return LabelQuelle(muster="20261208_204448")


def test_zyklus_trocken_faehrt_nicht(kal, posen):
    r = FakeRobot(q=posen["q_foto"])
    ergebnis = zyklus(r, _quelle(), kal, np.eye(4), posen, bestaetigen=lambda _: "", trocken=True)
    assert ergebnis in ("geplant", "nichts")
    assert [f[0] for f in r.fahrten] == ["move_j_rad"]          # nur die Fotopose


def test_nicht_in_fotopose_keine_auswertung(kal, posen):     # Review Focus 3
    r = FakeRobot(q=posen["q_foto"], bleibt_bei=posen["q_foto"] + 0.05)
    quelle = SpionQuelle()
    assert zyklus(r, quelle, kal, np.eye(4), posen, bestaetigen=lambda _: "") == "abgebrochen"
    assert quelle.aufrufe == 0


def test_nichts_greifbar(kal, posen):                        # Review Focus 2
    r = FakeRobot(q=posen["q_foto"])
    assert zyklus(r, LeereQuelle(), kal, np.eye(4), posen, bestaetigen=lambda _: "") == "nichts"
    assert len(r.fahrten) == 1


def test_ablauf_reihenfolge(kal, posen):
    r = FakeRobot(q=posen["q_foto"])
    assert zyklus(r, _quelle(), kal, np.eye(4), posen, bestaetigen=lambda _: "") == "abgelegt"
    namen = [f[0] for f in r.fahrten]
    assert namen.index("greifer_zu") < len(namen) - 1 - namen[::-1].index("greifer_auf")
    assert namen.count("move_l_matrix") == 4      # runter zum Griff, hoch, aufstecken, Rückzug
    assert namen[-1] == "aufraeumen"


def test_q_beendet(kal, posen):
    r = FakeRobot(q=posen["q_foto"])
    assert zyklus(r, _quelle(), kal, np.eye(4), posen, bestaetigen=lambda _: "q") == "abgebrochen"
    assert [f[0] for f in r.fahrten] == ["move_j_rad"]


def test_schritt_fragt_vor_jeder_fahrt(kal, posen):
    fragen = []
    r = FakeRobot(q=posen["q_foto"])
    zyklus(r, _quelle(), kal, np.eye(4), posen, bestaetigen=lambda t: fragen.append(t) or "", schritt=True)
    fahrten_im_zyklus = [f for f in r.fahrten[1:] if f[0] != "aufraeumen"]     # ohne Fotopose/Aufräumen
    assert len([f for f in fragen if f.startswith("Nächste Fahrt")]) == len(fahrten_im_zyklus)



def test_greifer_wird_zuerst_geoeffnet(kal, posen):          # Review C1
    r = FakeRobot(q=posen["q_foto"])
    zyklus(r, _quelle(), kal, np.eye(4), posen, bestaetigen=lambda _: "")
    namen = [f[0] for f in r.fahrten]
    assert namen.index("greifer_auf") < namen.index("move_l_matrix")


def test_sim_posen_am_echten_verweigert(kal, tmp_path, monkeypatch):   # Review C2
    from ur import poses
    from bin_picking_programm import posen_laden
    monkeypatch.setattr(poses, "POSES_FILE", tmp_path / "p.json")
    q = [-296.0, -46.0, 90.0, -134.0, -90.0, -206.0]
    q_tg = [-278.3654, -8.3423, 86.5066, -258.1643, -75.2944, -270.0]      # Werkzeug waagerecht
    poses.save_all({"ueber_kiste": {"joints": q, "sim": True}, "ueber_traeger": {"joints": q, "sim": True},
                    "traeger_griff": {"joints": q_tg, "sim": True}})
    with pytest.raises(RuntimeError, match="Simulation"):
        posen_laden(kal, np.eye(4), is_sim=False)
    posen_laden(kal, np.eye(4), is_sim=True)


def test_schritt_fragt_vor_fotopose(kal, posen):            # Review I2
    fragen = []
    r = FakeRobot(q=posen["q_foto"])
    zyklus(r, LeereQuelle(), kal, np.eye(4), posen, bestaetigen=lambda t: fragen.append(t) or "", schritt=True)
    assert fragen and "Fotopose" in fragen[0]


def test_unklare_antwort_fragt_nochmal(kal, posen):
    antworten = iter(["j", "ja", ""] + [""] * 50)
    fragen = []
    r = FakeRobot(q=posen["q_foto"])
    zyklus(r, _quelle(), kal, np.eye(4), posen, bestaetigen=lambda t: fragen.append(t) or next(antworten))
    assert fragen[0] == fragen[1] == fragen[2]                 # dieselbe Frage dreimal


def test_schritt_n_faehrt_nicht(kal, posen):
    r = FakeRobot(q=posen["q_foto"])
    assert zyklus(r, _quelle(), kal, np.eye(4), posen, bestaetigen=lambda _: "n", schritt=True) == "abgebrochen"
    assert r.fahrten == []
