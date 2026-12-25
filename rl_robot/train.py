"""
train.py - 큐브 들기 PPO 학습

학습 전 모델을 models/initial.pt에 저장한다 (다른 환경은 --initial_model로 따로 지정). 학습도 이 모델에서 출발해야
"학습 전 / 학습 후" 비교가 같은 모델의 비교가 된다.

실행 (rl_robot 폴더에서):
  ~/IsaacLab/isaaclab.sh -p train.py --headless
  tensorboard --logdir logs/rsl_rl/franka_lift     # 학습 곡선 보기
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--task", default="MyManipulator-Lift-v0")
parser.add_argument("--initial_model", default="models/initial.pt")
parser.add_argument("--num_envs", type=int, default=4096)
parser.add_argument("--max_iterations", type=int, default=1500)
parser.add_argument("--run_name", default="lift")
parser.add_argument("--seed", type=int, default=42)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
simulation_app = AppLauncher(args).app

import importlib.metadata
import os
import time

import gymnasium as gym
from rsl_rl.runners import OnPolicyRunner

import franka_lift  # noqa: F401
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg
from isaaclab_tasks.utils import load_cfg_from_registry, parse_env_cfg

TASK          = args.task
HERE          = os.path.dirname(os.path.abspath(__file__))
INITIAL_MODEL = os.path.join(HERE, args.initial_model)


def main():
    env_cfg = parse_env_cfg(TASK, device=args.device, num_envs=args.num_envs)
    env_cfg.seed = args.seed
    agent_cfg = load_cfg_from_registry(TASK, "rsl_rl_cfg_entry_point")
    agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, importlib.metadata.version("rsl-rl-lib"))
    agent_cfg.seed = args.seed

    env = RslRlVecEnvWrapper(gym.make(TASK, cfg=env_cfg), clip_actions=agent_cfg.clip_actions)
    log_dir = os.path.join(HERE, "logs", "rsl_rl", agent_cfg.experiment_name,
                           time.strftime("%Y-%m-%d_%H-%M-%S_") + args.run_name)
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)

    if os.path.exists(INITIAL_MODEL):
        runner.load(INITIAL_MODEL)
        print(f"[Train] 학습 전 모델 불러옴: {INITIAL_MODEL}", flush=True)
    else:
        os.makedirs(os.path.dirname(INITIAL_MODEL), exist_ok=True)
        runner.logger.init_logging_writer()   # learn() 전에 저장하려면 먼저 준비해야 한다
        runner.save(INITIAL_MODEL)
        print(f"[Train] 학습 전 모델 저장: {INITIAL_MODEL}", flush=True)

    start = time.time()
    runner.learn(num_learning_iterations=args.max_iterations, init_at_random_ep_len=True)
    print(f"[Train] {args.max_iterations}회 학습 완료, {(time.time() - start) / 60:.1f}분")
    print(f"[Train] 결과: {log_dir}", flush=True)
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
