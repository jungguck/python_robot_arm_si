"""reBot 대체 드라이버 — 가짜 버스로 Trossen 호출 형태·안전 규칙 확인. (리눅스/WSL, pinocchio 필요)"""
import math
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import trossen_arm as ta  # noqa: E402  (대체 패키지)
from trossen_arm import _bus, _core  # noqa: E402
from trossen_arm._kin import Kin  # noqa: E402

HOME = [0.0, math.radians(45), math.radians(60), 0.0, 0.0, 0.0]


@pytest.fixture(scope="module")
def kin():
    return Kin()


@pytest.fixture
def drv(monkeypatch, kin):
    monkeypatch.setattr(_core, "KP_RAMP_S", 0.05)
    monkeypatch.setenv("REBOT_GRIP_OPEN_RAD", "1.0")
    monkeypatch.setenv("REBOT_GRIP_CLOSE_RAD", "0.0")
    bus = _bus.FakeBus(start=HOME + [0.0], lag=0.6)
    d = ta.TrossenArmDriver(make_bus=lambda: bus, kin=kin)
    d.configure(ta.Model.wxai_v0, ta.StandardEndEffector.wxai_v0_follower, "192.168.1.60", True)
    d.set_all_modes(ta.Mode.position)
    yield d, bus
    d.cleanup()


def test_shim_is_used():
    assert getattr(ta, "IS_REBOT_SHIM", False)
    assert ta.TrossenArmDriver is ta.RebotDriver


def test_kin_zero_pose_matches_trossen_convention(kin):
    p = kin.pose([0.0] * 6)
    assert p[:3] == pytest.approx([0.302, 0.0, 0.218], abs=2e-3)
    assert p[3:] == pytest.approx([0, 0, 0], abs=1e-6)       # 공구 x = base x (앞)


def test_ik_roundtrip(kin):
    for q in (HOME, [0.3, 0.9, 1.2, -0.4, 0.3, 0.5], [-0.5, 0.6, 1.4, 0.2, -0.3, -1.0]):
        pose = kin.pose(q)
        sol = kin.ik(pose, np.zeros(6) + 0.1)
        assert sol is not None
        assert kin.pose(sol) == pytest.approx(pose, abs=2e-3)


def test_ik_unreachable_returns_none(kin):
    assert kin.ik([2.0, 0, 0.3, 0, 0, 0], HOME) is None


def test_configure_holds_current_pose(drv):
    d, bus = drv
    assert d.get_arm_positions() == pytest.approx(HOME, abs=1e-6)
    time.sleep(0.1)
    assert bus.enabled and bus.cmd[:6] == pytest.approx(HOME, abs=1e-6)


def test_set_all_positions_blocking_reaches_goal(drv):
    d, bus = drv
    goal = list(HOME)
    goal[0] = 0.3
    t0 = time.monotonic()
    d.set_all_positions(goal + [0.02], 0.5, True)
    assert time.monotonic() - t0 >= 0.45
    time.sleep(0.05)
    assert d.get_arm_positions()[0] == pytest.approx(0.3, abs=2e-3)
    assert d.get_gripper_position() == pytest.approx(0.02, abs=1e-3)


def test_short_goal_time_is_stretched(drv):
    d, _ = drv
    goal = list(HOME)
    goal[0] = 1.5                      # 1.5 rad 를 0.1 초에 → 최고속도 1.5 rad/s 로 늘림
    d.set_arm_positions(goal, 0.1, False)
    assert d.arm_traj.T == pytest.approx(1.875 * 1.5 / 1.5, rel=1e-3)


def test_cartesian_joint_and_line(drv):
    d, _ = drv
    p = d.get_cartesian_positions()
    goal = list(p)
    goal[2] -= 0.05
    d.set_cartesian_positions(goal, ta.InterpolationSpace.cartesian, 0.6, True)
    time.sleep(0.05)
    assert d.get_cartesian_positions() == pytest.approx(goal, abs=3e-3)
    # 직선 경로: 중간 표본들의 x,y 가 시작과 같아야 함
    Q = d.arm_traj.Q
    xs = np.array([d._kin.pose(q)[:2] for q in Q])
    assert np.max(np.abs(xs - np.array(p[:2]))) < 2e-3
    goal[0] += 0.03
    d.set_cartesian_positions(goal, "joint", 0.5, True)       # auto_calib 은 문자열로 부른다
    time.sleep(0.05)
    assert d.get_cartesian_positions()[:3] == pytest.approx(goal[:3], abs=3e-3)


def test_stream_with_feedforward(drv):
    d, _ = drv
    q = list(HOME)
    for i in range(20):
        q[0] += 0.004
        d.set_arm_positions(q, 0.0, False, goal_feedforward_velocities=[0.8, 0, 0, 0, 0, 0],
                            goal_feedforward_accelerations=[0.0] * 6)
        time.sleep(0.005)
    assert isinstance(d.arm_traj, _core.Stream)
    with pytest.raises(RuntimeError, match="stream step"):
        d.set_arm_positions([q[0] + 0.5] + q[1:], 0.0, False)


def test_cartesian_stream(drv):
    d, _ = drv
    p = d.get_cartesian_positions()
    p[2] -= 0.002
    d.set_cartesian_positions(p, ta.InterpolationSpace.cartesian, 0.0, False,
                              goal_feedforward_velocities=[0, 0, -0.02, 0, 0, 0],
                              goal_feedforward_accelerations=[0] * 6)
    assert isinstance(d.arm_traj, _core.Stream)
    assert float(np.max(np.abs(d.arm_traj.dq))) > 0


def test_ik_failure_raises(drv):
    d, _ = drv
    with pytest.raises(RuntimeError, match="IK failed"):
        d.set_cartesian_positions([2.0, 0, 0.3, 0, 0, 0], ta.InterpolationSpace.joint, 1.0, True)


def test_external_efforts_and_wrench(drv):
    d, bus = drv
    bus.external = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.3]
    time.sleep(0.02)
    assert d.get_arm_external_efforts()[1] == pytest.approx(1.0)
    assert d.get_gripper_external_effort() == pytest.approx(0.3)
    w = d.get_cartesian_external_efforts()
    assert len(w) == 6 and np.linalg.norm(w[:3]) > 0


def test_motor_params_and_modes_are_harmless(drv):
    d, _ = drv
    params = list(getattr(ta.StandardMotorParameters, "wxai_v0_20250509"))
    d.set_all_modes(ta.Mode.idle)
    d.set_motor_parameters(params)
    d.set_all_modes(ta.Mode.position)
    assert len(d.get_motor_parameters()) == 7
    m = ta.MotorParameter()
    m.position.kp = 40.0                       # run.py 가 쓰는 형태
    ee = d.get_end_effector()
    ee.t_flange_tool = [0.1825, 0, 0, 0, 0, 0]
    d.set_end_effector(ee)
    assert d.get_arm_positions() == pytest.approx(HOME, abs=1e-3)


def test_velocity_zero_holds_nonzero_rejected(drv):
    d, _ = drv
    d.set_all_velocities([0.0] * 7, 0.0, False)
    with pytest.raises(RuntimeError):
        d.set_all_velocities([0.1] + [0.0] * 6, 0.0, False)


def test_tracking_error_faults_and_clear(drv):
    d, bus = drv
    goal = list(HOME)
    goal[0] = 0.4
    d.set_arm_positions(goal, 1.0, False)
    bus.enabled = False                         # 가짜 팔이 안 따라옴
    bus.q[0] = -0.6
    time.sleep(0.05)
    with pytest.raises(RuntimeError, match="tracking"):
        d.get_arm_positions()
    bus.enabled = True
    d.configure(ta.Model.wxai_v0, None, "x", True)   # clear_error=True → 그 자리 유지로 재개
    assert d.get_arm_positions()[0] == pytest.approx(-0.6, abs=0.05)


def test_feedback_loss_message_is_trossen_like(drv):
    d, bus = drv
    bus.feedback = False
    time.sleep(_core.FEEDBACK_STALE_S + 0.1)
    with pytest.raises(RuntimeError, match="feedback loss"):
        d.get_all_positions()


def test_refuses_out_of_limit_start(kin):
    bus = _bus.FakeBus(start=[0.0, -0.6, 0.5, 0, 0, 0, 0])
    d = ta.TrossenArmDriver(make_bus=lambda: bus, kin=kin)
    with pytest.raises(RuntimeError, match="URDF limits"):
        d.configure(ta.Model.wxai_v0, None, "x", False)
    assert not bus.enabled


def test_no_feedback_after_enable(kin, monkeypatch):
    monkeypatch.setattr(_core, "ANCHOR_TIMEOUT_S", 0.1)
    bus = _bus.FakeBus(start=HOME + [0.0])
    bus.feedback = False
    d = ta.TrossenArmDriver(make_bus=lambda: bus, kin=kin)
    with pytest.raises(RuntimeError, match="feedback loss"):
        d.configure(ta.Model.wxai_v0, None, "x", False)
    assert not bus.enabled and not d.get_is_configured()


def test_gripper_uncalibrated(kin, monkeypatch):
    monkeypatch.setenv("REBOT_GRIP_OPEN_RAD", "none")
    monkeypatch.setenv("REBOT_GRIP_CLOSE_RAD", "none")
    bus = _bus.FakeBus(start=HOME + [0.0])
    d = ta.TrossenArmDriver(make_bus=lambda: bus, kin=kin)
    d.configure(ta.Model.wxai_v0, None, "x", False)
    try:
        d.set_all_positions(HOME + [0.04], 0.2, True)          # 그리퍼 값은 건너뛰고 팔만
        with pytest.raises(RuntimeError, match="그리퍼 보정"):
            d.set_gripper_position(0.02, 0.5, True)
        assert d.get_gripper_position() == 0.0
    finally:
        d.cleanup()


def test_gripper_default_calibration(kin, monkeypatch):
    for k in ("REBOT_GRIP_OPEN_RAD", "REBOT_GRIP_CLOSE_RAD", "REBOT_GRIP_MAX_M"):
        monkeypatch.delenv(k, raising=False)
    d = ta.TrossenArmDriver(make_bus=lambda: _bus.FakeBus(start=HOME + [0.0]), kin=kin)
    assert d._grip_to_rad(0.040) == pytest.approx(4.7293)
    assert d._grip_to_rad(0.020) == pytest.approx(4.7293 / 2)
    assert d._grip_to_rad(-0.002) == 0.0                     # 닫힘 아래는 0 으로 자름


def test_grip_turn_offset():
    import math
    from trossen_arm import _bus
    assert _bus.grip_turn_offset(0.0) == 0.0 and _bus.grip_turn_offset(math.radians(266)) == 0.0
    assert abs(_bus.grip_turn_offset(math.radians(-94)) - 2 * math.pi) < 1e-12
    assert abs(_bus.grip_turn_offset(math.radians(-363)) - 2 * math.pi) < 1e-12
