"""
lift_env_cfg.py - 큐브 들기 환경 설정

Isaac Lab 기본 예제(Isaac-Lift-Cube-Franka-v0)를 물려받아
큐브와 마찰만 이 프로젝트(sim/world.py)에 맞춘다. 보상은 기본 예제 그대로 쓴다.
"""

from isaaclab.utils import configclass
from isaaclab_tasks.manager_based.manipulation.lift.config.franka.joint_pos_env_cfg import FrankaCubeLiftEnvCfg


@configclass
class MyLiftEnvCfg(FrankaCubeLiftEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        # TODO: 큐브 크기/무게/마찰, 손가락 마찰, 시작 높이
