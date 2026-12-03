"""테스트 전용 가짜 팔 (2026-11-30 팔 서버 코드에서 옮김 — 실행 옵션 --mock 은 없앰).

- FakeTA  : trossen_arm 모듈 흉내 → robot/arm_server.py 의 Arm(FakeTA) 로 실제 팔 없이 서버 동작 확인
- FakeBus : reBot CAN 버스 흉내 → robot/rebot_arm_server.py 시험
"""
from __future__ import annotations

import time

from arm_server import GRIP_MAX_M
from rebot_arm_server import CTRL_HZ


class FakeTA:
    """trossen_arm 모듈 흉내 (필요한 것만)."""

    class Mode:
        position = "position"
        idle = "idle"

    class Model:
        wxai_v0 = "wxai_v0"

    class InterpolationSpace:
        joint = "joint"
        cartesian = "cartesian"

    class StandardEndEffector:
        wxai_v0_follower = "follower"

    class _Lim:
        def __init__(self, lo=0.0, hi=0.0):
            self.position_min, self.position_max = lo, hi

    JointLimit = _Lim

    class TrossenArmDriver:
        STOP_M = 0.0         # 가짜: 손가락(또는 잡은 물건)에 막혀 더 안 닫히는 위치
        SAG_Z_M = 0.0        # 가짜: 직선 이동마다 명령보다 이만큼 처짐 (쌓이는지 시험)
        UNREACH_X_M = None   # 가짜: 손끝 x 가 이보다 크면 직선 이동 거절 (못 가는 자리 시험)

        def __init__(self):
            self.q = [0.0] * 7
            self._from, self._to, self._t0, self._dur = list(self.q), list(self.q), 0.0, 0.0
            self._limits = [FakeTA._Lim(-3.0, 3.0), FakeTA._Lim(0.0, 3.1), FakeTA._Lim(0.0, 2.3),
                            FakeTA._Lim(-1.5, 1.5), FakeTA._Lim(-1.5, 1.5), FakeTA._Lim(-3.1, 3.1),
                            FakeTA._Lim(0.0, GRIP_MAX_M)]

        def set_joint_limits(self, limits):
            self._limits = list(limits)

        # 가짜 손끝 위치: 관절 1·2 로 높이를 흉내 (직선 이동 시험용, 실제 기구학 아님)
        def get_cartesian_positions(self):
            q = self.get_all_positions()
            return [0.3 + 0.1 * q[3], 0.1 * q[0], 0.25 + 0.1 * (q[1] - q[2]), 0.0, 1.5708, 0.0]

        def set_cartesian_positions(self, goal, space, goal_time=2.0, blocking=True, num_trajectory_check_samples=0):
            if space != FakeTA.InterpolationSpace.cartesian:
                raise RuntimeError("가짜: 직선 보간만")
            if self.UNREACH_X_M is not None and goal[0] > self.UNREACH_X_M:
                raise RuntimeError("가짜: 못 가는 자리")      # 실제 드라이버도 출발 전 경로 확인에서 거절
            cur = self.get_cartesian_positions()
            q = self.get_all_positions()
            goal = list(goal)
            goal[2] -= self.SAG_Z_M                      # 가짜 처짐: 명령보다 조금 낮게 감
            if self.FLOOR_Z_M is not None:
                goal[2] = max(goal[2], self.FLOOR_Z_M)   # 가짜 바닥: 실제 손끝은 바닥 아래로 못 감
            q[3] += (goal[0] - cur[0]) / 0.1
            q[0] += (goal[1] - cur[1]) / 0.1
            q[1] += (goal[2] - cur[2]) / 0.1
            self.set_all_positions(q, goal_time, blocking)

        def configure(self, model, ee, ip, clear_error):
            if ip.endswith(".0"):
                raise RuntimeError("가짜: 연결 실패 %s" % ip)

        def set_all_modes(self, mode):
            pass

        def get_joint_limits(self):
            return list(self._limits)

        def get_all_positions(self):
            k = 1.0 if self._dur <= 0 else min(1.0, (time.monotonic() - self._t0) / self._dur)
            return [a + (b - a) * k for a, b in zip(self._from, self._to)]

        def set_all_positions(self, goal, goal_time, blocking):
            self._from = self.get_all_positions()
            goal = list(goal)
            goal[6] = max(goal[6], self.STOP_M)     # 손가락은 맞닿으면 더 안 닫힘
            self._to, self._t0, self._dur = goal, time.monotonic(), float(goal_time)
            if blocking:
                time.sleep(goal_time)

        FLOOR_Z_M = None     # 가짜: 손끝이 이 높이 아래로 가면 외력 토크가 생김 (접촉 찾기 시험)

        def get_all_external_efforts(self):
            z = self.get_cartesian_positions()[2]
            e = [0.01 * ((k * 7 + int(time.monotonic() * 1000)) % 5 - 2) for k in range(7)]
            if self.FLOOR_Z_M is not None and z < self.FLOOR_Z_M:
                e[1] += 30.0 * (self.FLOOR_Z_M - z) / 0.001 * 0.1    # 1mm 누르면 3Nm
            return e

        def cleanup(self):
            pass


class FakeBus:
    """가짜 팔: 명령 위치를 1차 지연으로 따라감."""

    def __init__(self, start=None):
        self.q = list(start or [0.0, 0.3, 0.5, 0.0, 0.0, 0.0, 0.0])
        self.cmd = list(self.q)
        self.enabled = False
        self.kp, self.kd = [50, 150, 150, 50, 50, 50, 50], [3, 10, 10, 5, 4, 4, 4]
        self.sent = 0
        self.vel, self.torq = [0.0] * len(self.q), [0.0] * len(self.q)

    def connect(self) -> None:
        pass

    def read_mech(self) -> tuple:
        return list(self.q), True

    def read(self, request: bool) -> tuple:
        if self.enabled:
            new = [a + (b - a) * 0.3 for a, b in zip(self.q, self.cmd)]
            self.vel = [(b - a) * CTRL_HZ for a, b in zip(self.q, new)]
            self.q = new
        return list(self.q), True

    def gravity(self, q6: list) -> list:
        return [0.0] * 6

    def enable(self) -> None:
        self.enabled = True

    def send(self, q, dq, kp, kd, tau) -> None:
        self.cmd, self.sent = list(q), self.sent + 1

    def disable(self) -> None:
        self.enabled = False

    def close(self) -> None:
        pass
