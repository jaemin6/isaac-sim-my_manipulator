"""
lift_env_cfg.py - 큐브 들기 환경 설정

Isaac Lab 기본 예제(Isaac-Lift-Cube-Franka-v0)를 물려받아
큐브와 마찰만 이 프로젝트(sim/world.py)에 맞춘다. 보상은 기본 예제 그대로 쓴다.
"""

import math

import isaaclab.sim as sim_utils
import torch
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.managers import EventTermCfg, ObservationTermCfg, SceneEntityCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import euler_xyz_from_quat
from isaaclab_tasks.manager_based.manipulation.lift import mdp
from isaaclab_tasks.manager_based.manipulation.lift.config.franka.joint_pos_env_cfg import FrankaCubeLiftEnvCfg

# sim/world.py와 같은 값
CUBE_SIZE           = 0.05
CUBE_MASS           = 0.1
CUBE_FRICTION       = (0.6, 0.5)   # 정지, 운동
FINGER_PAD_FRICTION = (1.0, 0.9)
# main.py의 Franka는 두 손가락이 모터 하나(7.2N)로 맞물려 있어 손가락당 3.6N으로 쥔다 (접촉력 측정값).
# 여기 로봇은 손가락마다 모터가 따로 있으므로 손가락당 힘을 맞춘다.
FINGER_FORCE        = 3.6
TABLE_SIZE          = (0.6, 0.8, 0.5)
TABLE_XY            = (0.5, 0.0)

# 목표 높이 (로봇 바닥 기준, m). 테이블 위 10~30cm.
# 예제의 범위를 그대로 0.5m 올리면(0.75~1.0) 대부분 팔이 닿지 않는다. 0.85까지는 손을 60도 안쪽으로 기울이면 닿는다.
GOAL_Z              = (0.60, 0.80)
# 손끝이 (0.40, 0, 0.70)에서 수직 아래를 보는 자세 (FrankaIK로 계산).
# 예제의 시작 자세는 손끝 높이가 0.39라서 테이블 속에 들어간다.
READY_ARM           = (0.0, -0.235, 0.0, -1.336, 0.0, 1.102, 0.785)
HOLD_DIST           = 0.03   # 큐브가 손끝 중심에서 이 안에 있으면 쥔 것으로 본다 (제대로 쥐면 약 0.006)


def cube_yaw(env):
    """큐브의 회전각. 정사각형은 90도마다 같은 모양이므로 같은 값이 나오게 4배각으로 나타낸다."""
    yaw = euler_xyz_from_quat(env.scene["object"].data.root_quat_w)[2]
    return torch.stack([torch.cos(4 * yaw), torch.sin(4 * yaw)], dim=1)


def is_held(env):
    """큐브가 손가락 사이에 있으면 1, 아니면 0"""
    hand = env.scene["ee_frame"].data.target_pos_w[:, 0]
    return ((env.scene["object"].data.root_pos_w - hand).norm(dim=1) < HOLD_DIST).float()


def held_and_lifted(env, minimal_height):
    return is_held(env) * mdp.object_is_lifted(env, minimal_height)


def held_goal_distance(env, std, minimal_height, command_name):
    return is_held(env) * mdp.object_goal_distance(env, std, minimal_height, command_name)


@configclass
class MyLiftEnvCfg(FrankaCubeLiftEnvCfg):
    def __post_init__(self):
        super().__post_init__()

        # 기본 예제는 큐브가 공중에서 떨어지며 시작해 들기 보상을 공짜로 받는다.
        # 상판(z=0)에 놓인 높이에서 시작한다.
        example = self.scene.object
        self.scene.object = RigidObjectCfg(
            prim_path=example.prim_path,
            init_state=RigidObjectCfg.InitialStateCfg(pos=(0.5, 0.0, CUBE_SIZE / 2)),
            spawn=sim_utils.CuboidCfg(
                size=(CUBE_SIZE,) * 3,
                rigid_props=example.spawn.rigid_props,
                mass_props=sim_utils.MassPropertiesCfg(mass=CUBE_MASS),
                collision_props=sim_utils.CollisionPropertiesCfg(),
                physics_material=sim_utils.RigidBodyMaterialCfg(
                    static_friction=CUBE_FRICTION[0], dynamic_friction=CUBE_FRICTION[1]),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 0.0, 0.0)),
            ),
        )
        # 기본 예제는 이름이 "Object"인 하위 바디를 찾는데 루트 바디를 그대로 쓰면 된다
        self.events.reset_object_position.params["asset_cfg"] = SceneEntityCfg("object")

        self.events.finger_friction = EventTermCfg(
            func=mdp.randomize_rigid_body_material,
            mode="startup",
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names="panda_.*finger"),
                "static_friction_range": (FINGER_PAD_FRICTION[0],) * 2,
                "dynamic_friction_range": (FINGER_PAD_FRICTION[1],) * 2,
                "restitution_range": (0.0, 0.0),
                "num_buckets": 1,
            },
        )


@configclass
class MainLiftEnvCfg(MyLiftEnvCfg):
    """main.py 4번에 연결하기 위해 로봇과 배치까지 sim/world.py에 맞추는 환경"""

    def __post_init__(self):
        super().__post_init__()
        self.scene.robot.actuators["panda_hand"].effort_limit_sim = FINGER_FORCE

        # 로봇은 바닥에, 큐브는 0.5m 테이블 위에 있다.
        # 보상과 종료 조건이 상판을 z=0으로 보고 있으므로 상판은 그대로 두고 로봇과 바닥을 내린다.
        height = TABLE_SIZE[2]
        self.scene.robot.init_state.pos = (0.0, 0.0, -height)
        self.scene.robot.init_state.joint_pos = {
            **{f"panda_joint{i + 1}": q for i, q in enumerate(READY_ARM)}, "panda_finger_joint.*": 0.04}
        self.scene.plane.init_state.pos = (0.0, 0.0, -height)
        self.scene.table = AssetBaseCfg(
            prim_path="{ENV_REGEX_NS}/Table",
            init_state=AssetBaseCfg.InitialStateCfg(pos=(*TABLE_XY, -height / 2)),
            spawn=sim_utils.CuboidCfg(
                size=TABLE_SIZE,
                collision_props=sim_utils.CollisionPropertiesCfg(),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.6, 0.4, 0.2)),
            ),
        )
        self.commands.object_pose.ranges.pos_z = GOAL_Z

        # 예제의 팔은 자기 무게로 19cm 처져 테이블에 닿는다. 실제 Franka처럼 중력을 보상한다.
        self.scene.robot.spawn.rigid_props.disable_gravity = True

        # 큐브를 돌려 놓고, 돌아간 각도를 모델에 알려 준다 (관측 36개 → 38개)
        self.events.reset_object_position.params["pose_range"]["yaw"] = (-math.pi, math.pi)
        self.observations.policy.cube_yaw = ObservationTermCfg(func=cube_yaw)

        # 예제의 보상은 큐브 높이만 봐서 던졌다 받기를 배웠다. 쥐고 있을 때만 점수를 준다.
        self.rewards.lifting_object.func = held_and_lifted
        self.rewards.object_goal_tracking.func = held_goal_distance
        self.rewards.object_goal_tracking_fine_grained.func = held_goal_distance
