"""
play.py - 저장한 모델로 로봇을 움직여 성공률을 재고 영상을 남긴다

한 에피소드(5초)를 돌려, 끝났을 때 큐브가 목표 5cm 안에 있으면 성공으로 센다.
영상에는 첫 번째 로봇이 가운데에 나온다. --wide를 주면 로봇을 5대씩 줄지어 모두 찍는다.

실행 (rl_robot 폴더에서):
  ~/IsaacLab/isaaclab.sh -p play.py --headless --model models/initial.pt --video /tmp/initial.mp4
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--task", default="MyManipulator-Lift-v0")
parser.add_argument("--model", default="models/initial.pt")
parser.add_argument("--num_envs", type=int, default=64)
parser.add_argument("--seed", type=int, default=0)
parser.add_argument("--video", default=None, help="저장할 mp4 경로")
parser.add_argument("--wide", action="store_true", help="여러 대를 한 화면에 찍는다 (10대 기준)")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = args.video is not None
simulation_app = AppLauncher(args).app

import functools
import importlib.metadata

import cv2
import gymnasium as gym
import torch
from rsl_rl.runners import OnPolicyRunner

import franka_lift  # noqa: F401
import isaaclab.scene.interactive_scene as interactive_scene
from isaaclab.utils.math import combine_frame_transforms
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg
from isaaclab_tasks.utils import load_cfg_from_registry, parse_env_cfg

TASK         = args.task
SUCCESS_DIST = 0.05
LIFT_HEIGHT  = 0.04    # 보상 함수의 "들었다" 기준과 같음
HOLD_DIST    = 0.03    # 큐브가 손끝 중심에서 이 안에 있으면 쥔 것으로 센다
SIZE         = (1280, 640) if args.wide else (960, 640)
WIDE_PER_ROW = 5
WIDE_SPACING = 1.6     # 로봇 사이 간격 (m)


def main():
    env_cfg = parse_env_cfg(TASK, device=args.device, num_envs=args.num_envs)
    env_cfg.seed = args.seed
    env_cfg.viewer.origin_type = "env"
    env_cfg.viewer.eye, env_cfg.viewer.lookat = (1.35, 1.0, 0.75), (0.35, 0.0, 0.25)
    if args.wide:
        env_cfg.scene.env_spacing = WIDE_SPACING
        env_cfg.viewer.origin_type = "world"
        env_cfg.viewer.eye, env_cfg.viewer.lookat = (7.3, 0.0, 4.8), (0.5, 0.0, 0.1)
        # 그대로 두면 10대가 3-3-3-1로 놓인다. 한 줄에 놓을 수를 정하는 설정이 없어 여기서 바꾼다
        interactive_scene.GridCloner = functools.partial(
            interactive_scene.GridCloner, num_per_row=WIDE_PER_ROW)
    env_cfg.viewer.resolution = SIZE
    # 큐브를 가리지 않게 목표 표시는 작게, 손 위치 표시는 보이지 않게 한다
    env_cfg.commands.object_pose.goal_pose_visualizer_cfg.markers["frame"].scale = (0.05,) * 3
    env_cfg.commands.object_pose.current_pose_visualizer_cfg.markers["frame"].scale = (1e-4,) * 3
    agent_cfg = load_cfg_from_registry(TASK, "rsl_rl_cfg_entry_point")
    agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, importlib.metadata.version("rsl-rl-lib"))

    raw = gym.make(TASK, cfg=env_cfg, render_mode="rgb_array" if args.video else None)
    env = RslRlVecEnvWrapper(raw, clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    runner.load(args.model)
    policy = runner.get_inference_policy(device=env.unwrapped.device)

    scene = env.unwrapped.scene
    cube, robot, hand = scene["object"], scene["robot"], scene["ee_frame"]
    writer = None
    if args.video:
        fps = round(1 / env.unwrapped.step_dt)
        writer = cv2.VideoWriter(args.video, cv2.VideoWriter_fourcc(*"mp4v"), fps, SIZE)
        for _ in range(20):      # 렌더러가 준비되기 전에는 검은 화면이 나온다
            raw.render()

    obs = env.get_observations()
    reach = torch.full((args.num_envs,), torch.inf, device=env.unwrapped.device)
    lifted = torch.zeros_like(reach, dtype=torch.bool)
    held = torch.zeros_like(reach)        # 처음 든 뒤로 큐브를 쥐고 있던 스텝 수
    since = torch.zeros_like(reach)       # 처음 든 뒤로 지난 스텝 수
    arrive = torch.zeros_like(reach)      # 마지막으로 목표 5cm 밖에 있던 시각 = 도착해서 머물기 시작한 시각

    def goal_distance():
        goal_b = env.unwrapped.command_manager.get_command("object_pose")[:, :3]
        goal, _ = combine_frame_transforms(robot.data.root_pos_w, robot.data.root_quat_w, goal_b)
        return (goal - cube.data.root_pos_w).norm(dim=1)

    # 마지막 스텝에서 환경이 초기화되므로 그 직전까지만 돌린다
    with torch.inference_mode():
        for step in range(1, env.max_episode_length):
            obs, _, _, _ = env.step(policy(obs))
            pos = cube.data.root_pos_w
            gap = (pos - hand.data.target_pos_w[:, 0]).norm(dim=1)
            reach = torch.minimum(reach, gap)
            lifted |= pos[:, 2] > LIFT_HEIGHT
            since += lifted
            held += lifted & (gap < HOLD_DIST)
            dist = goal_distance()
            arrive[dist >= SUCCESS_DIST] = step * env.unwrapped.step_dt
            if writer:
                writer.write(raw.render()[:, :, ::-1].copy())

    success = dist < SUCCESS_DIST
    print(f"[Play] {TASK} | {args.model} | 로봇 {args.num_envs}대, 1 에피소드")
    print(f"[Play] 손이 큐브에 가장 가까웠던 거리: 평균 {reach.mean() * 100:.1f} cm")
    print(f"[Play] 큐브를 한 번이라도 든 로봇: {int(lifted.sum())}/{args.num_envs}")
    if lifted.any():
        print(f"[Play] 처음 든 뒤로 큐브를 쥐고 있던 시간: 평균 {(held / since)[lifted].mean() * 100:.0f}%")
    print(f"[Play] 끝났을 때 목표까지 거리: 평균 {dist.mean() * 100:.1f} cm")
    if success.any():
        t = arrive[success]
        print(f"[Play] 성공한 로봇이 목표에 도착한 시간: 평균 {t.mean():.2f} / 최대 {t.max():.2f}초")
    print(f"[Play] 성공: {int(success.sum())}/{args.num_envs}", flush=True)
    if writer:
        writer.release()
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
