import numpy as np

from einlernen import pose_matrix, pose_speichern
from ur import poses
from ur.kinematik import fk


def test_pose_speichern_nutzt_fk(tmp_path, monkeypatch):
    monkeypatch.setattr(poses, "POSES_FILE", tmp_path / "p.json")
    q = np.radians([0, -90, 90, -90, -90, 0])
    e = pose_speichern("x", q, np.eye(4))
    assert np.allclose(e["joints"], [0, -90, 90, -90, -90, 0])
    assert np.allclose(e["tcp"][:3], [-491.8, -133.3, 487.8], atol=0.5)
    assert np.allclose(pose_matrix("x", np.eye(4)), fk(q), atol=1e-3)   # gespeichert mit 1 Nachkommastelle


def test_pose_matrix_unbekannt(tmp_path, monkeypatch):
    monkeypatch.setattr(poses, "POSES_FILE", tmp_path / "p.json")
    import pytest
    with pytest.raises(KeyError):
        pose_matrix("gibtsnicht", np.eye(4))
