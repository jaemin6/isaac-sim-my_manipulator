"""
train.py - 큐브 들기 PPO 학습

학습 전 모델을 models/initial.pt에 저장한다. 학습도 이 모델에서 출발해야
"학습 전 / 학습 후" 비교가 같은 모델의 비교가 된다.

실행 (rl_robot 폴더에서):
  ~/IsaacLab/isaaclab.sh -p train.py --headless
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=1024)
parser.add_argument("--seed", type=int, default=42)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
simulation_app = AppLauncher(args).app

import importlib.metadata
import os

import gymnasium as gym
from rsl_rl.runners import OnPolicyRunner

import franka_lift  # noqa: F401
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg
from isaaclab_tasks.utils import load_cfg_from_registry, parse_env_cfg

TASK          = "MyManipulator-Lift-v0"
INITIAL_MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", "initial.pt")


def main():
    env_cfg = parse_env_cfg(TASK, device=args.device, num_envs=args.num_envs)
    env_cfg.seed = args.seed
    agent_cfg = load_cfg_from_registry(TASK, "rsl_rl_cfg_entry_point")
    agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, importlib.metadata.version("rsl-rl-lib"))
    agent_cfg.seed = args.seed

    env = RslRlVecEnvWrapper(gym.make(TASK, cfg=env_cfg), clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)

    if os.path.exists(INITIAL_MODEL):
        runner.load(INITIAL_MODEL)
        print(f"[Train] 학습 전 모델 불러옴: {INITIAL_MODEL}", flush=True)
    else:
        os.makedirs(os.path.dirname(INITIAL_MODEL), exist_ok=True)
        runner.logger.init_logging_writer()   # learn() 전에 저장하려면 먼저 준비해야 한다
        runner.save(INITIAL_MODEL)
        print(f"[Train] 학습 전 모델 저장: {INITIAL_MODEL}", flush=True)

    # TODO: 학습
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
