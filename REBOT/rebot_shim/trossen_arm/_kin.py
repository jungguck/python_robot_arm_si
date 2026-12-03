"""reBot B601-RS 기구학 (Pinocchio + 공식 URDF).

공구 좌표계(TCP) = URDF `gripper_end` + x 축으로 tcp_offset_m.
`gripper_end` 는 원점 자세에서 base 와 같은 방향(x 앞, z 위)이고 J6 이 그 x 축으로 돈다 → Trossen 의
"공구 x = 접근 방향" 규약과 같아서 빈피킹의 자세 표현([x, y, z, rotvec])을 그대로 쓴다.
"""
from __future__ import annotations

import os

import numpy as np
import pinocchio as pin

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_URDF = os.path.join(os.path.dirname(HERE), "urdf", "ReBot_Arm_RS.urdf")
N_ARM = 6


def pose_to_se3(pose) -> pin.SE3:
    p = np.asarray(pose, dtype=float).reshape(-1)
    return pin.SE3(pin.exp3(p[3:6]), p[:3].copy())


def se3_to_pose(M: pin.SE3) -> list:
    return [float(v) for v in M.translation] + [float(v) for v in pin.log3(M.rotation)]


class Kin:
    def __init__(self, urdf: str | None = None, tcp_offset_m: float = 0.0):
        self.model = pin.buildModelFromUrdf(urdf or DEFAULT_URDF)
        ee = self.model.getFrameId("gripper_end")
        f = self.model.frames[ee]
        tool = pin.SE3(np.eye(3), np.array([float(tcp_offset_m), 0.0, 0.0]))
        self.tcp = self.model.addFrame(pin.Frame("tcp", f.parentJoint, ee, f.placement * tool, pin.FrameType.OP_FRAME))
        self.data = self.model.createData()
        self.lo = np.array(self.model.lowerPositionLimit[:N_ARM], dtype=float)
        self.hi = np.array(self.model.upperPositionLimit[:N_ARM], dtype=float)
        self.vmax = np.array(self.model.velocityLimit[:N_ARM], dtype=float)
        self.emax = np.array(self.model.effortLimit[:N_ARM], dtype=float)

    def _q(self, q6) -> np.ndarray:
        q = np.zeros(self.model.nq)
        q[:N_ARM] = np.asarray(q6, dtype=float).reshape(-1)[:N_ARM]
        return q

    def fk(self, q6) -> pin.SE3:
        pin.framesForwardKinematics(self.model, self.data, self._q(q6))
        return self.data.oMf[self.tcp].copy()

    def pose(self, q6) -> list:
        return se3_to_pose(self.fk(q6))

    def jacobian(self, q6) -> np.ndarray:
        """TCP 점, base 방향 기준 6x6 (선속도 3 + 각속도 3)."""
        q = self._q(q6)
        J = pin.computeFrameJacobian(self.model, self.data, q, self.tcp, pin.LOCAL_WORLD_ALIGNED)
        return J[:, :N_ARM]

    def gravity(self, q6) -> np.ndarray:
        return pin.computeGeneralizedGravity(self.model, self.data, self._q(q6))[:N_ARM].copy()

    def ik(self, pose, seed, tol_p: float = 1e-4, tol_r: float = 1e-3, iters: int = 300,
           damping: float = 1e-3) -> np.ndarray | None:
        """감쇠 최소자승 IK. seed 근처 해, 관절 한계 안. 못 풀면 None."""
        target = pose_to_se3(pose)
        q6 = np.clip(np.asarray(seed, dtype=float).reshape(-1)[:N_ARM], self.lo, self.hi)
        for _ in range(iters):
            M = self.fk(q6)
            err = pin.log6(M.actInv(target)).vector          # 공구 좌표계 오차
            if np.linalg.norm(err[:3]) < tol_p and np.linalg.norm(err[3:]) < tol_r:
                return q6
            J = pin.computeFrameJacobian(self.model, self.data, self._q(q6), self.tcp, pin.LOCAL)[:, :N_ARM]
            dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), err)
            step = np.max(np.abs(dq))
            if step > 0.2:
                dq *= 0.2 / step
            q6 = np.clip(q6 + dq, self.lo, self.hi)
        return None

    def interp_pose(self, p0, p1, s: float) -> list:
        """직선 위치 + 회전 slerp (s 0..1)."""
        A, B = pose_to_se3(p0), pose_to_se3(p1)
        R = A.rotation @ pin.exp3(s * pin.log3(A.rotation.T @ B.rotation))
        t = A.translation + s * (B.translation - A.translation)
        return se3_to_pose(pin.SE3(R, t))
