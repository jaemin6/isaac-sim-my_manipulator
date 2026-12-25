"""
eval_vision_grasp.py - Phase 3 비전 파지 평가

큐브를 무작위 위치/각도로 놓고 스태킹을 반복해 성공률을 잰다.
정답 좌표는 채점에만 사용한다.

실행:
  cd ~/isaac-sim
  ./python.sh standalone_examples/my_manipulator/eval_vision_grasp.py --trials 3 --seed 0
  ... --noise off normal strong   # 카메라 노이즈 단계별 비교 (같은 배치 사용)
"""

import argparse
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--trials", type=int, default=3)
parser.add_argument("--seed", type=int, default=0)
parser.add_argument("--detect-only", action="store_true", help="감지 정확도만 측정")
parser.add_argument("--noise", nargs="+", default=["off"], choices=["off", "normal", "strong"])
args = parser.parse_args()

# depth 표준편차(1m 기준, 거리 제곱에 비례), depth 누락 비율, RGB 표준편차(0~255)
# normal은 보급형 depth 카메라 수준을 가정한 값이며 실측값은 아니다
NOISE = {"off": (0.0, 0.0, 0.0), "normal": (0.002, 0.01, 5.0), "strong": (0.005, 0.05, 15.0)}

from isaacsim.simulation_app import SimulationApp
simulation_app = SimulationApp({"headless": True})

from omni.isaac.core.utils.extensions import enable_extension
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import numpy as np
import omni.timeline
from sim.world import setup_world
from controllers.unified_controller import UnifiedController, STACK_TARGET_XY
from controllers.vision_control import COLOR_ORDER, TABLE_TOP_Z, CUBE_SCALE, square_yaw
from cube_utils import get_cube_pose, shuffle_cubes, _get_rigid_world_pose, HAND_PATH


def add_camera_noise(vision, noise, rng):
    """촬영 결과에 noise['level'] 단계의 노이즈를 더한다."""
    get_frames = vision._get_frames

    def noisy():
        rgb, depth = get_frames()
        sigma, holes, rgb_sigma = NOISE[noise['level']]
        if rgb is None or sigma == 0.0:
            return rgb, depth
        depth = depth + rng.normal(size=depth.shape) * sigma * depth ** 2
        depth = np.where(rng.random(depth.shape) < holes, 0.0, depth).astype(np.float32)
        rgb = np.clip(rgb + rng.normal(size=rgb.shape) * rgb_sigma, 0, 255).astype(np.uint8)
        return rgb, depth
    vision._get_frames = noisy


def track_slip(vision, slips):
    """[채점용] 들어올린 순간부터 내려놓기까지 큐브가 손 안에서 밀린 거리(m)를 기록"""
    update, start = vision.update, {}

    def in_hand(i):
        hand_pos, hand_rot = _get_rigid_world_pose(HAND_PATH)
        return hand_rot.T @ (get_cube_pose(i)[0] - hand_pos)

    def tracked():
        before = vision.state
        update()
        if vision.state != before and vision.current_cube_index is not None:
            i = vision.current_cube_index
            if vision.state == "lift":
                start[i] = in_hand(i)
            elif vision.state == "place_settle":
                slips.append(np.linalg.norm(in_hand(i) - start[i]))
    vision.update = tracked


def count_stacked():
    """스택 위치에 아래층부터 빈 층 없이 반듯하게 놓인 큐브 수"""
    poses = [get_cube_pose(i) for i in range(len(COLOR_ORDER))]
    for layer in range(len(COLOR_ORDER)):
        goal = np.array([*STACK_TARGET_XY, TABLE_TOP_Z + CUBE_SCALE * (layer + 0.5)])
        if not any(np.linalg.norm(p - goal) < 0.01 and abs(square_yaw(y)) < np.radians(5)
                   for p, y in poses):
            return layer
    return len(COLOR_ORDER)


class _NoRenderApp:
    def update(self):
        pass


def render_only_for_camera(world, ctrl):
    """이동 중에는 물리만 계산하고, 카메라 촬영 때만 렌더링해 평가를 빠르게 한다."""
    vision = ctrl.phase3
    step, get_frames = world.step, vision._get_frames
    state = {'render': False}

    def fast_step(render=True):
        step(render=state['render'])

    def rendered_frames():
        state['render'] = True
        try:
            return get_frames()
        finally:
            state['render'] = False

    world.step, vision._get_frames, ctrl.app = fast_step, rendered_frames, _NoRenderApp()


def main():
    world, franka, _ = setup_world()
    omni.timeline.get_timeline_interface().play()
    world.reset()
    for _ in range(30):
        world.step(render=True)
    ctrl   = UnifiedController(franka, world)   # ROS2 없이 평가
    vision = ctrl.phase3
    ctrl.current_phase = 3
    ctrl.phase3_calibrated = True
    render_only_for_camera(world, ctrl)
    clock = {'t': 0.0}      # 시뮬레이션 시간 (컴퓨터 속도와 무관)
    world.add_physics_callback("eval_clock", lambda dt: clock.update(t=clock['t'] + dt))
    slips, noise = [], {'level': "off"}
    track_slip(vision, slips)
    add_camera_noise(vision, noise, np.random.default_rng(args.seed + 1000))
    for noise['level'] in args.noise:
        print(f"[Eval] === noise={noise['level']} ===", flush=True)
        evaluate(world, ctrl, slips, clock)


def evaluate(world, ctrl, slips, clock):
    vision = ctrl.phase3
    offsets = []
    rng = np.random.default_rng(args.seed)
    vision.performance['drops'] = 0
    slips.clear()

    total = len(COLOR_ORDER)
    found, pos_err, yaw_err, stacked, times = 0, [], [], [], []
    for t in range(args.trials):
        vision._move_home()
        shuffle_cubes(rng, STACK_TARGET_XY)
        for _ in range(30):
            world.step(render=True)
        cubes = vision.detect_cubes_from_camera()
        found   += len(cubes)
        pos_err += [c['detection_error'] for c in cubes]
        yaw_err += [c['yaw_error'] for c in cubes]
        if not args.detect_only:
            start = clock['t']
            ctrl.execute_multi_cube()
            elapsed = clock['t'] - start
            for _ in range(60):
                world.step(render=True)
            stacked.append(count_stacked())
            if stacked[-1] == total:
                times.append(elapsed)
                offsets += [np.linalg.norm(get_cube_pose(i)[0][:2] - STACK_TARGET_XY)
                            for i in range(total)]
            if stacked[-1] < total:
                for i, color in enumerate(COLOR_ORDER):
                    p, y = get_cube_pose(i)
                    print(f"[Eval]   {color}: {p.round(4)} yaw={np.degrees(square_yaw(y)):.1f}°")
            print(f"[Eval] trial {t}: {stacked[-1]}/{total} 스택", flush=True)

    print(f"[Eval] seed={args.seed} 감지 {found}/{args.trials * total}")
    if pos_err:
        print(f"[Eval] 위치 오차 평균 {np.mean(pos_err)*1000:.1f} / 최대 {np.max(pos_err)*1000:.1f} mm, "
              f"각도 오차 평균 {np.degrees(np.mean(yaw_err)):.1f} / 최대 {np.degrees(np.max(yaw_err)):.1f}°")
    if slips:
        print(f"[Eval] 손 안에서 미끄러짐 평균 {np.mean(slips)*1000:.1f} / 최대 {np.max(slips)*1000:.1f} mm, "
              f"놓침 {vision.performance['drops']}회")
    if offsets:
        print(f"[Eval] 쌓인 위치 오차 평균 {np.mean(offsets)*1000:.1f} / 최대 {np.max(offsets)*1000:.1f} mm (기준 10mm)")
    if times:
        print(f"[Eval] {total}개를 모두 쌓는 데 걸린 시간 평균 {np.mean(times):.1f} / 최대 {np.max(times):.1f}초 "
              f"(큐브 1개당 평균 {np.mean(times) / total:.1f}초)")
    if stacked:
        print(f"[Eval] 스택 성공 {sum(stacked)}/{args.trials * total}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()
    finally:
        # close()가 프로세스를 바로 끝내므로 남은 출력을 먼저 내보낸다
        sys.stdout.flush()
        sys.stderr.flush()
        simulation_app.close()
