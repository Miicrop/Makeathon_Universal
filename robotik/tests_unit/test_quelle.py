from bin_picking.quelle import LabelQuelle


def test_label_quelle_liefert_teile_mit_3d():
    q = LabelQuelle(muster="20261208_204448")
    teile, a = q.finde_teile()
    assert a is not None and len(teile) == 5          # 5 Zeilen in der Label-Datei
    assert any(t.pos_mm is not None for t in teile)
    assert teile == sorted(teile, key=lambda t: (not t.greifbar, -t.score))


def test_label_quelle_ende():
    q = LabelQuelle(muster="20261208_204448")
    q.finde_teile()
    assert q.finde_teile() == (None, None)
