import numpy as np

from bin_picking.geometrie import pose_zu_matrix
from ur.kinematik import fk, ik, ik_naechste

HOME = np.radians([0, -90, 90, -90, -90, 0])


def test_fk_home_wie_ursim():          # Wert aus poses.json (URSim UR5e)
    T = fk(HOME)
    assert np.allclose(T[:3, 3], [-491.8, -133.3, 487.8], atol=0.5)


def test_ik_findet_zufallsgelenke():
    rng = np.random.default_rng(1)
    for _ in range(50):
        q = rng.uniform(-np.pi, np.pi, 6)
        loes = ik(fk(q))
        assert any(np.allclose(np.angle(np.exp(1j * (l - q))), 0, atol=1e-6) for l in loes)


def test_ik_mit_tcp():
    tcp = pose_zu_matrix([0, 0, 150, 0, 0, 0])
    q = np.radians([10, -80, 100, -110, -90, 30])
    assert np.allclose(fk(ik_naechste(fk(q, tcp), q, tcp), tcp), fk(q, tcp), atol=1e-6)


def test_ik_naechste_handgelenk_ueber_180():   # Review Focus 4
    q = np.radians([10, -80, 100, -110, -90, 270])
    l = ik_naechste(fk(q), q)
    assert abs(l[5] - q[5]) < 1e-6         # nicht -90° (eine volle Drehung daneben)


def test_ik_unerreichbar():
    assert ik_naechste(pose_zu_matrix([2000, 0, 0, 0, 0, 0]), HOME) is None
