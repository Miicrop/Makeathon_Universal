import numpy as np

from bin_picking import zeigefoto
from bin_picking.geometrie import rahmen

INTR = {"fx": 900.0, "fy": 900.0, "ppx": 640.0, "ppy": 360.0}


def _kamera():
    """Kamera 400 mm über (0, 0, 0), Blick senkrecht nach unten."""
    return rahmen(np.array([1.0, 0, 0]), np.array([0, -1.0, 0]), np.array([0, 0, -1.0]), np.array([0, 0, 400.0]))


def _griff(g, x):
    x = np.asarray(x, float) / np.linalg.norm(x)
    z = np.array([0, 0, -1.0])
    return rahmen(x, np.cross(z, x), z, np.asarray(g, float))


def test_strahl_trifft_projizierten_punkt():
    T = _kamera()
    p = np.array([30.0, -20.0, 18.0])
    uv = zeigefoto.projizieren(T, INTR, p)
    assert np.allclose(zeigefoto.strahl_auf_ebene(T, INTR, uv, 18.0), p, atol=1e-6)


def test_versatz_quer_und_ab_fuss():
    # Teilachse entlang Base-x auf y = 7, Fuß bei x = 40, Kopf bei x = -40; Griff bei (10, 0)
    T_griff = _griff([10, 0, 18], [1, 0, 0])
    v = zeigefoto.versatz(T_griff, kopf=np.array([-40.0, 7, 18]), fuss=np.array([40.0, 7, 18]))
    assert np.isclose(v["ab_fuss_mm"], 30)
    assert np.isclose(abs(v["quer_mm"]), 7)
    assert np.isclose(v["quer_mm"], 7 * T_griff[1, 1])     # Vorzeichen = Richtung Werkzeug-Y
    assert np.isclose(v["winkel_grad"], 0, atol=1e-6)


def test_versatz_winkel():
    T_griff = _griff([0, 0, 18], [1, 0, 0])
    a = np.radians(10)
    v = zeigefoto.versatz(T_griff, kopf=-50 * np.array([np.cos(a), np.sin(a), 0]) + [0, 0, 18],
                          fuss=50 * np.array([np.cos(a), np.sin(a), 0]) + [0, 0, 18])
    assert np.isclose(v["winkel_grad"], 10)


def test_kamera_pose_in_fotopose_unveraendert():
    q = np.radians([-30, -70, 40, -60, -90, 2])
    T = _kamera()
    assert np.allclose(zeigefoto.kamera_pose(T, q, q), T)
