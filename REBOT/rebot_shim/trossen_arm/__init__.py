"""`trossen_arm` 대체 패키지 — reBot B601-RS (Robstride, CAN) 용.

빈피킹 코드는 `import trossen_arm as ta` 를 그대로 쓴다. 이 폴더(rebot_shim)를 PYTHONPATH 맨 앞에 두면
진짜 trossen_arm 대신 이 패키지가 불린다:

    PYTHONPATH=/path/to/rebot_shim python run.py ...

자세한 동작·환경변수: _core.py 머리말.
"""
from __future__ import annotations

import enum

from ._core import EndEffector, JointLimit, MotorParameter, RebotDriver

__version__ = "rebot-shim-0.1"
IS_REBOT_SHIM = True


class Mode(enum.Enum):
    idle = 0
    position = 1
    velocity = 2
    external_effort = 3
    effort = 4


class Model(enum.Enum):
    wxai_v0 = 0
    vxai_v0_right = 1
    vxai_v0_left = 2
    rebot_b601_rs = 100


class InterpolationSpace(enum.Enum):
    joint = 0
    cartesian = 1


class StandardEndEffector:
    wxai_v0_base = EndEffector()
    wxai_v0_leader = EndEffector()
    wxai_v0_follower = EndEffector()
    no_gripper = EndEffector()


class _StandardMotorParameters:
    """Trossen 프로필 이름을 물으면 빈 파라미터 7개 (reBot 은 적용 안 함)."""

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        return [{Mode.position: MotorParameter(), Mode.velocity: MotorParameter()} for _ in range(7)]


StandardMotorParameters = _StandardMotorParameters()
TrossenArmDriver = RebotDriver

__all__ = ["Mode", "Model", "InterpolationSpace", "StandardEndEffector", "StandardMotorParameters",
           "MotorParameter", "JointLimit", "EndEffector", "TrossenArmDriver", "RebotDriver", "IS_REBOT_SHIM"]
