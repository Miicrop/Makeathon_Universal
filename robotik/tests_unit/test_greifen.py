import numpy as np
import pytest

import config
import szene
from bin_picking.greifen import griffe_berechnen, teil_pruefen


@pytest.fixture(autouse=True)
def ohne_korrektur(monkeypatch):
    monkeypatch.setattr(config, "GRIFF_KORREKTUR_MM", (0.0, 0.0))


@pytest.fixture
def k():
    return szene.kal()


def test_korrektur_verschiebt_griff(k, monkeypatch):
    g0 = griffe_berechnen(szene.teil(k), k, szene.aufnahme(k))[0].T_base_tcp[:3, 3]
    monkeypatch.setattr(config, "GRIFF_KORREKTUR_MM", (-4.0, 2.0))
    g1 = griffe_berechnen(szene.teil(k), k, szene.aufnahme(k))[0].T_base_tcp[:3, 3]
    assert np.allclose(g1 - g0, [-4, 2, 0], atol=1e-6)


def test_griff_variante_0(k):
    g0, g180 = griffe_berechnen(szene.teil(k), k, szene.aufnahme(k))
    z = config.BACKE_UNTERSEITE_UNTER_TCP_MM + config.GRIFF_BODENABSTAND_MM     # Boden der Szene bei z = 0
    assert np.allclose(g0.T_base_tcp[:3, 3], [32 - config.GRIFF_ABSTAND_FUSS_MM, 0, z], atol=1e-6)
    assert np.allclose(g0.T_base_tcp[:3, 2], [0, 0, -1])
    assert np.allclose(g0.T_base_tcp[:3, 0], [1, 0, 0])
    assert np.allclose(g0.T_tcp_teil[:3, 0], [1, 0, 0])    # Achse entlang Werkzeug-x
    assert np.allclose(g0.T_tcp_teil[:3, 1], [0, 0, -1])   # Nase oben = Werkzeug -z
    assert np.allclose(g0.T_tcp_teil[:3, 3], 0)
    assert np.allclose(g180.T_base_tcp[:3, 0], [-1, 0, 0])
    assert g0.variante == 0 and g180.variante == 180


def test_griff_schraeg_wird_waagerecht(k):     # leicht geneigtes Teil: Werkzeug bleibt senkrecht
    g0, _ = griffe_berechnen(szene.teil(k, kopf=(-31, 0, 25), fuss=(32, 0, 17)), k, szene.aufnahme(k))
    assert np.allclose(g0.T_base_tcp[:3, 2], [0, 0, -1])
    assert np.allclose(g0.T_tcp_teil[:3, 0], [1, 0, 0], atol=1e-9)


def test_achse_zu_tief_boden_aus_tiefenbild(k):    # Vision schätzt die Achse 10 mm zu tief
    g0, _ = griffe_berechnen(szene.teil(k, kopf=(-31, 0, 7), fuss=(32, 0, 7)), k, szene.aufnahme(k))
    assert abs(g0.boden_z - 0.0) < 1.0                       # Boden aus dem Tiefenbild
    assert np.isclose(g0.T_base_tcp[2, 3], 17.0, atol=1.0)    # mindestens Boden + Balgradius
    assert g0.ok


def test_freiraum_frei(k):
    assert all(g.ok for g in griffe_berechnen(szene.teil(k), k, szene.aufnahme(k)))


def test_freiraum_blockiert(k):                 # Klotz 50 mm hoch neben der Griffstelle (+y)
    a = szene.aufnahme(k)
    szene.klotz(k, a, 0, 14, 27, 40, 50)
    gr = griffe_berechnen(szene.teil(k), k, a)
    assert len(gr) == 2
    assert all(any("blockiert" in x for x in g.gruende) for g in gr)


def test_freiraum_klotz_weiter_weg_stoert_nicht(k):
    a = szene.aufnahme(k)
    szene.klotz(k, a, 0, 14, 80, 100, 50)
    assert all(g.ok for g in griffe_berechnen(szene.teil(k), k, a))


def test_nase_unsichtbar_wird_abgelehnt(k):     # Review Focus 5
    t = szene.teil(k)
    t.kp[2, 2] = 0.1
    assert griffe_berechnen(t, k, szene.aufnahme(k)) == []
    assert any("Nase" in x for x in teil_pruefen(t))


def test_stehend_wird_abgelehnt(k):
    t = szene.teil(k)
    t.lage = "stehend"
    assert griffe_berechnen(t, k, szene.aufnahme(k)) == []


def test_zu_steil_wird_abgelehnt(k):
    t = szene.teil(k)
    t.neigung = 30.0
    assert any("Neigung" in x for x in teil_pruefen(t))
