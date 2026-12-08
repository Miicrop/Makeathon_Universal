import time

import numpy as np
import pytest

import config
from fakes import FakeInterpreter, FakeRR, FakeServer
from ur.interpreter import Interpreter, InterpreterFehler, InterpreterRobot

HOME_RAD = np.radians([0, -90, 90, -90, -90, 0])
ZIEL_RAD = np.radians([10, -80, 100, -110, -90, 30])


@pytest.fixture
def fake_server():
    s = FakeServer()
    yield s
    s.schliessen()


def test_senden_ack(fake_server):
    it = Interpreter("127.0.0.1", port=fake_server.port)
    assert it.senden('textmsg("x")').startswith("ack")


def test_senden_discard_wirft(fake_server):   # Review Focus 1
    fake_server.antwort = "discard: Compile error"
    with pytest.raises(InterpreterFehler):
        Interpreter("127.0.0.1", port=fake_server.port).senden("quatsch()")


def test_verbindung_weg_wirft(fake_server):
    it = Interpreter("127.0.0.1", port=fake_server.port)
    it.senden("sync()")
    fake_server.schliessen()
    time.sleep(0.05)
    with pytest.raises(InterpreterFehler):
        it.senden("sync()", timeout=1)


def _robot(**kw):
    rr = FakeRR(q=HOME_RAD)
    it = FakeInterpreter(rr, **kw)
    return InterpreterRobot(target="sim", interpreter=it, rr=rr), it, rr


def test_move_j_sendet_movej_und_wartet():
    r, it, rr = _robot()
    r.move_j_rad(ZIEL_RAD)
    movej = [z for z in it.gesendet if z.startswith("movej([")]
    assert movej and "a=" in movej[-1] and "v=" in movej[-1]
    assert np.allclose(rr.q, ZIEL_RAD)


def test_move_timeout_bricht_ab(monkeypatch):
    monkeypatch.setattr(config, "INTERPRETER_TIMEOUT_S", 0.1)
    rr = FakeRR(q=HOME_RAD)
    it = FakeInterpreter(rr)
    r = InterpreterRobot(target="sim", interpreter=it, rr=rr)
    it.bewegt_sich = False
    with pytest.raises(InterpreterFehler):
        r.move_j_rad(ZIEL_RAD)
    assert "abort" in it.gesendet


def test_nach_fehler_keine_befehle_mehr(monkeypatch):     # Review Focus 1
    monkeypatch.setattr(config, "INTERPRETER_TIMEOUT_S", 0.1)
    rr = FakeRR(q=HOME_RAD)
    it = FakeInterpreter(rr)
    r = InterpreterRobot(target="sim", interpreter=it, rr=rr)
    it.bewegt_sich = False
    with pytest.raises(InterpreterFehler):
        r.move_j_rad(ZIEL_RAD)
    with pytest.raises(InterpreterFehler):
        r.move_j_rad(HOME_RAD)


def test_tcp_wird_gesetzt():
    _, it, _ = _robot()
    assert any(z.startswith("set_tcp(p[") for z in it.gesendet)


def test_greifer_sendet_rq_befehle_am_echten(monkeypatch):
    monkeypatch.setattr(config, "GREIFER_TCP", [0, 0, 150, 0, 0, 0])
    rr = FakeRR(q=HOME_RAD)
    it = FakeInterpreter(rr)
    r = InterpreterRobot(target="192.168.0.100", interpreter=it, rr=rr)
    r.greifer_zu()
    r.greifer_auf()
    assert "rq_close_and_wait()" in it.gesendet and "rq_open_and_wait()" in it.gesendet


def test_joints_in_grad():
    r, _, _ = _robot()
    assert np.allclose(r.joints(), [0, -90, 90, -90, -90, 0])


def test_real_ohne_tcp_verweigert(monkeypatch):           # Review C3
    monkeypatch.setattr(config, "GREIFER_TCP", None)
    rr = FakeRR(q=HOME_RAD)
    with pytest.raises(InterpreterFehler, match="TCP"):
        InterpreterRobot(target="192.168.0.100", interpreter=FakeInterpreter(rr), rr=rr)


def test_sim_ohne_tcp_nimmt_flansch(monkeypatch):
    monkeypatch.setattr(config, "GREIFER_TCP", None)
    rr = FakeRR(q=HOME_RAD)
    r = InterpreterRobot(target="sim", interpreter=FakeInterpreter(rr), rr=rr)
    assert np.allclose(r.tcp, np.eye(4))


def test_schutzstopp_bricht_sofort_ab(monkeypatch):       # Review I4
    monkeypatch.setattr(config, "INTERPRETER_TIMEOUT_S", 30)
    r, it, rr = _robot()
    it.bewegt_sich = False
    rr.schutzstopp = True
    t0 = time.time()
    with pytest.raises(InterpreterFehler, match="Schutzstopp"):
        r.move_j_rad(ZIEL_RAD)
    assert time.time() - t0 < 2


def test_programm_pausiert_bricht_ab(monkeypatch):
    monkeypatch.setattr(config, "INTERPRETER_TIMEOUT_S", 30)
    r, it, rr = _robot()
    it.bewegt_sich = False
    rr.runtime_state = 4
    with pytest.raises(InterpreterFehler, match="Pendant"):
        r.move_j_rad(ZIEL_RAD)


def test_strg_c_beim_senden_schickt_abort():              # Review I3
    r, it, rr = _robot()
    it.unterbrechen_bei = "movej"
    with pytest.raises(KeyboardInterrupt):
        r.move_j_rad(ZIEL_RAD)
    assert it.gesendet[-1] == "abort"


def test_disconnect_waehrend_fahrt_schickt_abort():
    r, it, rr = _robot()
    r._unterwegs = True
    r.disconnect()
    assert "abort" in it.gesendet


def test_move_l_prueft_mit_controller_pose():              # Review I1
    from bin_picking.geometrie import pose_zu_matrix
    r, it, rr = _robot()
    T = pose_zu_matrix([-400, -200, 300, 3.1, 0.1, 0.0])
    r.move_l_matrix(T)                  # q bleibt im Fake stehen, die Controller-Pose stimmt
    assert np.allclose(r.T_tcp()[:3, 3], [-400, -200, 300])
