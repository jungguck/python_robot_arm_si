"""rebot_arm_server — 가짜 버스로 궤적·안전 규칙 확인."""
import math
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rebot_arm_server as rs  # noqa: E402
import fake_arms  # noqa: E402


def test_minjerk_endpoints_and_smooth():
    tr = rs.MinJerk([0.0, 1.0], [1.0, 1.0], 2.0, 10.0)
    q, dq = tr.sample(10.0)
    assert q == [0.0, 1.0] and dq == [0.0, 0.0]          # 출발 속도 0
    q, dq = tr.sample(11.0)
    assert q[0] == pytest.approx(0.5) and dq[0] == pytest.approx(1.875 / 2.0)   # 중간 = 최고 속도
    q, dq = tr.sample(12.5)
    assert q == [1.0, 1.0] and dq == [0.0, 0.0]          # 도착 후 정지
    assert tr.done(12.0) and not tr.done(11.9)


def test_move_time_respects_speed():
    assert rs.move_time([0.0] * 7, [0.0] * 7) == rs.MIN_MOVE_S
    t = rs.move_time([0.0] * 7, [2.0] + [0.0] * 6)
    assert 1.875 * 2.0 / t == pytest.approx(rs.MAX_SPEED_RAD_S)


def test_limits():
    q, cut = rs.clamp_to_limits([0.0, -0.5, 4.0, 0, 0, 0], rs.ARM_LIMITS)
    assert cut == [1, 2] and q[1] == 0.0 and q[2] == pytest.approx(3.14159)
    assert rs.out_of_limits([0, 0, 0, 0, 0, 3.12], rs.ARM_LIMITS, math.radians(10)) == []
    assert rs.out_of_limits([0, -0.5, 0, 0, 0, 0], rs.ARM_LIMITS, math.radians(10)) == [1]


@pytest.fixture
def arm(monkeypatch):
    monkeypatch.setattr(rs, "MIN_MOVE_S", 0.2)
    monkeypatch.setattr(rs, "KP_RAMP_S", 0.1)
    bus = fake_arms.FakeBus()
    a = rs.Arm(lambda: bus)
    a.connect()
    yield a, bus
    if a.connected():
        a.disconnect(fold=False)


def test_connect_holds_and_ramps(arm):
    a, bus = arm
    time.sleep(0.15)
    assert bus.enabled and bus.sent > 5
    assert bus.cmd == pytest.approx([0.0, 0.3, 0.5, 0.0, 0.0, 0.0, 0.0])   # 그 자리 유지
    st = a.status()
    assert st["connected"] and not st["busy"] and len(st["joints"]) == 7


def test_jog_rejects_while_busy_then_arrives(arm):
    a, bus = arm
    r = a.jog(0, 10)
    with pytest.raises(RuntimeError, match="움직이는 중"):
        a.jog(1, 5)
    time.sleep(r["time"] + 0.1)
    assert bus.cmd[0] == pytest.approx(math.radians(10))
    with pytest.raises(ValueError):
        a.jog(0, 45)


def test_pose_clamps_and_keeps_gripper(arm):
    a, bus = arm
    a.jog(6, 5)
    time.sleep(rs.MIN_MOVE_S + 0.1)
    g = bus.cmd[6]
    r = a.pose("home")
    assert r["goal"][:6] == pytest.approx(rs.HOME_POSE) and r["goal"][6] == pytest.approx(g)


def test_grip_needs_calibration(arm, monkeypatch):
    a, _ = arm
    monkeypatch.setattr(rs, "GRIP_OPEN_RAD", None)
    with pytest.raises(RuntimeError, match="그리퍼"):
        a.grip(True)


def test_tracking_error_switches_to_hold(arm):
    a, bus = arm
    a.jog(0, 20)
    bus.q[0] = math.radians(-40)          # 부딪혀서 반대로 밀림
    bus.enabled = False                   # 가짜 추종 멈춤
    time.sleep(0.1)
    assert not a.busy() and "추종 오차" in " ".join(a.log)


def test_refuses_out_of_limit_start():
    bus = fake_arms.FakeBus(start=[0.0, -0.6, 0.5, 0, 0, 0, 0])
    a = rs.Arm(lambda: bus)
    with pytest.raises(RuntimeError, match="영점"):
        a.connect()
    assert not a.connected() and not bus.enabled


def test_anchor_to_feedback_after_enable(monkeypatch):
    """켜기 전(mechPos)과 켠 뒤(피드백) 값이 다르면 피드백 기준으로 유지하고 알린다."""
    bus = fake_arms.FakeBus()
    bus.read_mech = lambda: ([0.0, 0.5, 0.5, 0, 0, 0, 0], True)
    a = rs.Arm(lambda: bus)
    a.connect()
    time.sleep(0.1)
    assert not a.anchoring and "위치 차이" in " ".join(a.log)
    assert bus.cmd[1] == pytest.approx(0.3, abs=0.01)
    a.disconnect(fold=False)


def test_anchor_timeout_disables(monkeypatch):
    monkeypatch.setattr(rs, "ANCHOR_TIMEOUT_S", 0.1)
    bus = fake_arms.FakeBus()
    bus.read = lambda request: ([float("nan")] * 7, False)
    a = rs.Arm(lambda: bus)
    a.connect()
    time.sleep(0.3)
    assert not a.connected() and not bus.enabled and "피드백 없음" in a.msg


def test_disconnect_folds_to_sleep(arm, monkeypatch):
    a, bus = arm
    a.disconnect()
    assert bus.cmd[:6] == pytest.approx(rs.SLEEP_POSE, abs=1e-6) and not bus.enabled
    assert not a.connected()


def test_gripper_jog_clamped_to_measured_range(arm):
    a, bus = arm
    r = a.grip(True)                        # 실측 열림(266°)까지
    time.sleep(r["time"] + 0.1)
    assert bus.cmd[6] == pytest.approx(rs.GRIP_OPEN_RAD)
    r = a.jog(6, 10)                        # 더 열기 → 열림 값에서 잘림
    assert r["goal"][6] == pytest.approx(rs.GRIP_OPEN_RAD) and 6 in r["cut"]


def test_joint_record_writes_csv(arm, tmp_path, monkeypatch):
    import csv
    import json
    a, bus = arm
    a.jrec.base_dir = str(tmp_path)
    with pytest.raises(ValueError):
        a.joint_record(True, hz=500)
    st = a.joint_record(True, hz=100, note="시험")
    assert st["on"] and st["hz"] == 100
    with pytest.raises(RuntimeError, match="이미"):
        a.joint_record(True)
    r = a.jog(0, 10)
    time.sleep(r["time"] + 0.2)
    st = a.joint_record(False)
    assert not st["on"] and st["rows"] > 50 and st["dropped"] == 0
    with open(st["path"], encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == st["rows"]
    assert set(["q1", "q7", "dq1", "tau1", "qcmd1", "dqcmd7", "taucmd6"]) <= set(rows[0])
    assert float(rows[-1]["qcmd1"]) == pytest.approx(math.radians(10), abs=1e-4)
    assert max(float(x["dq1"]) for x in rows) > 0.01                       # 움직이는 동안 속도
    info = json.load(open(st["path"].replace("joints.csv", "info.json"), encoding="utf-8"))
    assert info["hz"] == 100 and info["note"] == "시험"


def test_joint_record_needs_connection_and_stops_on_disconnect(arm, tmp_path):
    a, bus = arm
    a.jrec.base_dir = str(tmp_path)
    a.joint_record(True)
    time.sleep(0.1)                    # 제어 루프가 몇 줄 쓰게
    a.disconnect(fold=False)
    assert not a.jrec.on and a.jrec.rows > 0
    with pytest.raises(RuntimeError, match="연결"):
        a.joint_record(True)


def test_move_joints_checks_and_arrives(arm):
    a, bus = arm
    with pytest.raises(ValueError, match="6"):
        a.move_joints([0.0] * 5)
    with pytest.raises(ValueError, match="한계"):
        a.move_joints([0.0, -0.5, 0.5, 0.0, 0.0, 0.0])
    with pytest.raises(ValueError, match="나눠서"):
        a.move_joints([1.6, 0.3, 0.5, 0.0, 0.0, 0.0])
    g = bus.cmd[6]
    r = a.move_joints([0.2, 0.5, 0.7, 0.1, -0.1, 0.3], "보정 1")
    with pytest.raises(RuntimeError, match="움직이는 중"):
        a.move_joints([0.2, 0.5, 0.7, 0.1, -0.1, 0.3])
    time.sleep(r["time"] + 0.1)
    assert bus.cmd[:6] == pytest.approx([0.2, 0.5, 0.7, 0.1, -0.1, 0.3], abs=1e-6) and bus.cmd[6] == pytest.approx(g)


def test_grip_turn_offset():
    # 정상(0~271°)은 그대로, 켤 때 180° 넘게 열려 있어 -360° 밀린 값(-360~-89°)은 한 바퀴 더함
    assert rs.grip_turn_offset(0.0) == 0.0
    assert rs.grip_turn_offset(math.radians(266)) == 0.0
    assert rs.grip_turn_offset(math.radians(-20)) == 0.0
    for deg in (-94, -162, -363):
        assert abs(math.degrees(rs.grip_turn_offset(math.radians(deg))) - 360) < 1e-9
    assert rs.grip_turn_offset(float("nan")) == 0.0
