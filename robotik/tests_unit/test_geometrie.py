import numpy as np

from bin_picking.geometrie import matrix_zu_pose, pose_zu_matrix, rahmen, urscript_gelenke, urscript_pose


def test_pose_rundreise():
    p = [100.0, -200.0, 300.0, 0.1, -2.0, 0.5]
    assert np.allclose(matrix_zu_pose(pose_zu_matrix(p)), p, atol=1e-9)


def test_pose_180_grad():
    T = pose_zu_matrix([0, 0, 0, np.pi, 0, 0])
    assert np.allclose(T[:3, :3], np.diag([1, -1, -1]), atol=1e-9)
    assert np.allclose(pose_zu_matrix(matrix_zu_pose(T)), T, atol=1e-9)


def test_urscript_pose_in_metern():
    T = pose_zu_matrix([100, -200, 300, 0, 0, 0])
    assert urscript_pose(T) == "p[0.100000, -0.200000, 0.300000, 0.000000, 0.000000, 0.000000]"


def test_urscript_gelenke():
    assert urscript_gelenke([0, -1.5, 0, 0, 0, 3.14159]) == \
        "[0.000000, -1.500000, 0.000000, 0.000000, 0.000000, 3.141590]"


def test_rahmen():
    T = rahmen([0, 1, 0], [-1, 0, 0], [0, 0, 1], [1, 2, 3])
    assert np.allclose(T[:3, 0], [0, 1, 0]) and np.allclose(T[:3, 3], [1, 2, 3])
