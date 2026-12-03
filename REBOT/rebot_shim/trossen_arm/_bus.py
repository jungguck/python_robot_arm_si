"""CAN 버스: 실제(공식 reBotArm_control_py RebotArm + motorbridge) / 가짜(시뮬레이션).

read()     → (위치 7, 속도 7, 토크 7, 다 받았는지)  — 토크를 켠 뒤 MIT 응답 프레임에서
read_mech()→ (위치 7, 다 받았는지)                  — 토크 켜기 전, 파라미터 0x7019(mechPos)
"""
from __future__ import annotations

import math
import os
import sys

DEFAULT_REPO = os.path.expanduser(os.environ.get("REBOT_REPO", "~/rebot_ws/reBotArm_control_py"))
N = 7
NAN = float("nan")
CAN_LOCK = "/tmp/rebot_can0.lock"   # can0 단독 사용 (wxai_record/rebot_arm_server 와 같은 잠금)
# 그리퍼 모터(J7)는 0°(닫힘)~271°(열림)로 반 바퀴를 넘게 돈다. 모터는 켤 때 위치를 ±180° 안으로 잡아서,
# 그리퍼가 180° 넘게 열린 채 전원이 들어오면 모든 값이 -360° 밀린다 (2026-11-18: 닫힘이 -363°, 열림 266°가 -94°).
# 두 경우의 값 범위가 겹치지 않으므로(정상 0~271°, 밀림 -360~-89°) -45° 아래면 한 바퀴 더해 쓴다.
GRIP_WRAP_BELOW_RAD = math.radians(-45.0)


def grip_turn_offset(raw: float) -> float:
    """켤 때 읽은 그리퍼 원시값 → 더할 값 (0 또는 2π)."""
    return 2 * math.pi if raw == raw and raw < GRIP_WRAP_BELOW_RAD else 0.0


class RebotBus:
    def __init__(self, repo: str = DEFAULT_REPO, hw_yaml: str = "rebotarm_rs.yaml"):
        if repo not in sys.path:
            sys.path.insert(0, repo)
        from reBotArm_control_py.actuator import RebotArm  # noqa: E402
        self.r = RebotArm(hw_yaml)
        self.kp = self.kd = None
        self.g_off = 0.0            # 그리퍼 한 바퀴 보정 (read_mech 에서 정함)
        self._lock = None

    def connect(self) -> None:
        import fcntl
        self._lock = open(CAN_LOCK, "w")
        try:
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self._lock.close()
            self._lock = None
            raise RuntimeError("rebot: 다른 프로그램(녹화 화면 팔 서버 등)이 can0 을 쓰는 중 — 먼저 끄세요")
        self.r.connect()
        a, g = self.r.arm, self.r.gripper
        self.kp = [float(v) for v in a._mit_kp] + [float(v) for v in g._mit_kp]
        self.kd = [float(v) for v in a._mit_kd] + [float(v) for v in g._mit_kd]

    def read_mech(self) -> tuple:
        q, ok = [], True
        for jc in self.r._all_joints:
            try:
                q.append(float(self.r._motor_map[jc.name].robstride_get_param_f32(0x7019, 300)))
            except Exception:
                q.append(NAN)
                ok = False
        if len(q) > 6:
            self.g_off = grip_turn_offset(q[6])
            q[6] += self.g_off
        return q, ok

    def read(self) -> tuple:
        for c in self.r._ctrl_map.values():
            try:
                c.poll_feedback_once()
            except Exception:
                pass
        q, dq, tau, ok = [], [], [], True
        for jc in self.r._all_joints:
            st = self.r._motor_map[jc.name].get_state()
            if st is None:
                ok = False
                q.append(NAN), dq.append(NAN), tau.append(NAN)
            else:
                q.append(float(st.pos)), dq.append(float(st.vel)), tau.append(float(st.torq))
        if len(q) > 6:
            q[6] += self.g_off
        return q, dq, tau, ok

    def enable(self) -> None:
        self.r.arm.mode_mit()
        self.r.gripper.mode_mit()
        self.r.enable_all()

    def send(self, q, dq, kp, kd, tau) -> None:
        self.r.arm.send_mit(q[:6], dq[:6], kp[:6], kd[:6], tau[:6])
        self.r.gripper.send_mit([v - self.g_off for v in q[6:]], dq[6:], kp[6:], kd[6:], tau[6:])

    def disable(self) -> None:
        self.r.disable_all()

    def close(self) -> None:
        try:
            self.r.disconnect()
        finally:
            if self._lock is not None:
                self._lock.close()
                self._lock = None


class FakeBus:
    """가짜 팔: 명령 위치를 1차 지연으로 따라감 (테스트·화면 확인용, REBOT_FAKE=1)."""

    def __init__(self, start=None, lag: float = 0.5):
        self.q = list(start or [0.0, 0.6, 0.9, 0.0, 0.0, 0.0, 0.0])
        self.dq = [0.0] * N
        self.cmd = list(self.q)
        self.enabled = False
        self.lag = lag
        self.kp = [50.0, 150.0, 150.0, 50.0, 50.0, 50.0, 50.0]
        self.kd = [3.0, 10.0, 10.0, 5.0, 4.0, 4.0, 4.0]
        self.sent = 0
        self.external = [0.0] * N        # 테스트: 외력 토크 흉내
        self.feedback = True
        self.tau_is_external = True      # 가짜 토크 = 외력만 (중력 빼지 않음)

    def connect(self) -> None:
        pass

    def read_mech(self) -> tuple:
        return list(self.q), True

    def read(self) -> tuple:
        if not self.feedback:
            return [NAN] * N, [NAN] * N, [NAN] * N, False
        if self.enabled:
            new = [a + (b - a) * self.lag for a, b in zip(self.q, self.cmd)]
            self.dq = [(b - a) * 200.0 for a, b in zip(self.q, new)]
            self.q = new
        return list(self.q), list(self.dq), list(self.external), True

    def enable(self) -> None:
        self.enabled = True

    def send(self, q, dq, kp, kd, tau) -> None:
        if all(math.isfinite(v) for v in q):
            self.cmd = list(q)
        self.sent += 1

    def disable(self) -> None:
        self.enabled = False

    def close(self) -> None:
        pass
