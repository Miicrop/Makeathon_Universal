import numpy as np
import pytest

import config
import szene
from bin_picking.geometrie import rahmen
from bin_picking.greifen import griffe_berechnen
from bin_picking.planung import bester_plan, plan_erstellen, traeger_teil
from ur.kinematik import fk, ik_naechste

HOME = np.radians([0, -90, 90, -90, -90, 0])
UNTEN = np.diag([1.0, -1.0, -1.0])      # Werkzeug-z nach unten


def _pose(R, p):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


@pytest.fixture
def welt():
    k = szene.kal(versatz=(-200, -640, 0))
    t = szene.teil(k, kopf=(-231, -640, 17), fuss=(-168, -640, 17))
    griff0, griff180 = griffe_berechnen(t, k, szene.aufnahme(k))
    q_ueber_kiste = ik_naechste(_pose(UNTEN, (-200, -640, 250)), HOME)
    q_ueber_traeger = ik_naechste(_pose(UNTEN, (300, -400, 300)), HOME)
    T_traeger_griff = rahmen((0, 0, -1), (0, 1, 0), (1, 0, 0), (300, -400, 150))
    return griff0, griff180, q_ueber_kiste, q_ueber_traeger, T_traeger_griff


def test_ablage_rundreise(welt):
    griff0, _, q_k, q_t, T_tg = welt
    T_tt = traeger_teil(T_tg)
    p = plan_erstellen(griff0, T_tt, q_k, q_t, np.eye(4))
    assert p.ok, p.gruende
    assert np.allclose(p.T_ablage @ griff0.T_tcp_teil, T_tt, atol=1e-6)
    assert np.allclose(p.T_vor[:3, 3] - p.T_ablage[:3, 3], [0, 0, config.DORN_HUB_MM])
    assert np.allclose(fk(p.q_ablage), p.T_ablage, atol=1e-6)
    assert np.allclose(fk(p.q_griff), griff0.T_base_tcp, atol=1e-6)
    assert np.allclose(p.T_ueber_griff[:3, 3] - p.T_griff[:3, 3], [0, 0, config.ANFAHRT_MM])


def test_traeger_fuss_zeigt_nach_unten(welt):
    T_tt = traeger_teil(welt[4])
    assert np.allclose(T_tt[:3, 0], [0, 0, -1], atol=1e-9)
    assert np.allclose(T_tt[:3, 1], [1, 0, 0], atol=1e-9)       # Nase = Werkzeug +z


def test_traeger_nase_parallel_zur_achse_fehler(welt):
    with pytest.raises(ValueError):
        traeger_teil(welt[4], nase_im_werkzeug="+x")


def test_sektor_sperrt(welt, monkeypatch):       # Review Focus 2
    griff0, griff180, q_k, q_t, T_tg = welt
    monkeypatch.setattr(config, "TRAEGER_ANFAHRT_SEKTOR", (170, 175))
    plan, alle = bester_plan([griff0, griff180], traeger_teil(T_tg), q_k, q_t, np.eye(4))
    assert plan is None and all("Sektor" in " ".join(p.gruende) for p in alle)


def test_sektor_ueber_180_grad(welt, monkeypatch):
    griff0, griff180, q_k, q_t, T_tg = welt
    monkeypatch.setattr(config, "TRAEGER_ANFAHRT_SEKTOR", (170, -170))   # 170° .. 190° gegen Uhrzeiger
    plan, _ = bester_plan([griff0, griff180], traeger_teil(T_tg), q_k, q_t, np.eye(4))
    assert plan is not None


def test_bester_plan_waehlt_eine_variante(welt):
    griff0, griff180, q_k, q_t, T_tg = welt
    plan, alle = bester_plan([griff0, griff180], traeger_teil(T_tg), q_k, q_t, np.eye(4))
    assert plan is not None and plan.ok and len(alle) == 2
    assert plan.kosten == min(p.kosten for p in alle if p.ok)


def test_unerreichbar(welt):
    griff0, _, q_k, q_t, _ = welt
    weit = rahmen((0, 0, -1), (0, 1, 0), (1, 0, 0), (1500, 0, 150))
    p = plan_erstellen(griff0, traeger_teil(weit), q_k, q_t, np.eye(4))
    assert not p.ok and any("keine IK" in g for g in p.gruende)


def test_blockierter_griff_wird_nicht_geplant(welt):
    griff0, griff180, q_k, q_t, T_tg = welt
    griff0.gruende.append("Backe links blockiert")
    plan, alle = bester_plan([griff0, griff180], traeger_teil(T_tg), q_k, q_t, np.eye(4))
    assert len(alle) == 1 and plan is not None and plan.griff is griff180



def test_kosten_mit_greifweg(welt):                        # Review C4
    griff0, _, q_k, q_t, T_tg = welt
    p = plan_erstellen(griff0, traeger_teil(T_tg), q_k, q_t, np.eye(4))
    erwartet = np.abs(p.q_vor - q_t).sum() + np.abs(p.q_ueber_griff - q_k).sum()
    assert np.isclose(p.kosten, erwartet)
