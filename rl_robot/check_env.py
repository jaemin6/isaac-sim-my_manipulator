"""
check_env.py - 학습 환경이 의도대로 설정됐는지 확인

팔을 가만히 둔 채 한 에피소드를 돌려 큐브의 실제 물성과 공짜 보상 여부를 출력한다.

실행 (rl_robot 폴더에서):
  ~/IsaacLab/isaaclab.sh -p check_env.py --headless --task MyManipulator-Lift-v0
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--task", default="MyManipulator-Lift-v0")
parser.add_argument("--num_envs", type=int, default=16)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
simulation_app = AppLauncher(args).app

import gymnasium as gym
import torch

import franka_lift  # noqa: F401
import isaaclab_tasks  # noqa: F401
from isaaclab.utils.math import euler_xyz_from_quat
from isaaclab_tasks.utils import parse_env_cfg


def main():
    cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs)
    env = gym.make(args.task, cfg=cfg).unwrapped
    env.reset()
    cube, robot = env.scene["object"], env.scene["robot"]

    print(f"[Check] task={args.task}")
    print(f"[Check] 큐브 무게 {cube.root_physx_view.get_masses()[0].tolist()} kg")
    print(f"[Check] 큐브 마찰(정지, 운동, 반발) {cube.root_physx_view.get_material_properties()[0, 0].tolist()}")
    shapes = [robot._physics_sim_view.create_rigid_body_view(p).max_shapes
              for p in robot.root_physx_view.link_paths[0]]
    materials = robot.root_physx_view.get_material_properties()[0]
    for i, name in enumerate(robot.body_names):
        if "finger" in name:
            start = sum(shapes[:i])
            print(f"[Check] {name} 마찰 {materials[start:start + shapes[i]].unique(dim=0).tolist()}")

    fingers = [i for i, name in enumerate(robot.joint_names) if "finger" in name]
    print(f"[Check] 손가락 힘 한계 {robot.root_physx_view.get_dof_max_forces()[0, fingers].tolist()} N")

    hand = env.scene["ee_frame"].data.target_pos_w[:, 0] - robot.data.root_pos_w
    print(f"[Check] 로봇 바닥 기준: 손끝 {[round(v, 3) for v in hand[0].tolist()]}, "
          f"큐브 높이 {(cube.data.root_pos_w - robot.data.root_pos_w)[:, 2].mean():.3f} m")

    yaw = torch.rad2deg(euler_xyz_from_quat(cube.data.root_quat_w)[2])
    print(f"[Check] 큐브 시작 각도(도) {((yaw + 180) % 360 - 180).round().int().tolist()}")
    print(f"[Check] 관측 {env.observation_manager.active_terms['policy']} 합계 {env.observation_space['policy'].shape[-1]}개")
    if "cube_yaw" in env.observation_manager.active_terms["policy"]:
        obs = env.observation_manager.compute()["policy"][:, -2:]
        rad = torch.deg2rad(yaw)
        print(f"[Check] 각도 관측 오차 {(obs - torch.stack([torch.cos(4 * rad), torch.sin(4 * rad)], 1)).abs().max():.1e}")

    lift = env.reward_manager.active_terms.index("lifting_object")
    action = torch.zeros(env.action_space.shape, device=env.device)
    free, z = 0.0, [cube.data.root_pos_w[:, 2].clone()]
    for _ in range(env.max_episode_length - 1):
        env.step(action)
        free += (env.reward_manager._step_reward[:, lift] > 0).float()
        z.append(cube.data.root_pos_w[:, 2].clone())
    z = torch.stack(z)
    print(f"[Check] 큐브 중심 높이: 시작 {z[0].mean():.4f} → 끝 {z[-1].mean():.4f} m (최고 {z.max():.4f})")
    print(f"[Check] 팔이 가만히 있는데 들기 보상을 받은 스텝: 평균 {free.mean():.1f}회", flush=True)
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
