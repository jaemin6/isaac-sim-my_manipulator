"""
eval_vision_grasp.py - Phase 3 비전 파지 평가

큐브를 무작위 위치/각도로 놓고 스태킹을 반복해 성공률을 잰다.
정답 좌표는 채점에만 사용한다.

실행:
  cd ~/isaac-sim
  ./python.sh standalone_examples/my_manipulator/eval_vision_grasp.py --trials 3 --seed 0
"""

import argparse
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--trials", type=int, default=3)
parser.add_argument("--seed", type=int, default=0)
parser.add_argument("--detect-only", action="store_true", help="감지 정확도만 측정")
args = parser.parse_args()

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
    slips, offsets = [], []
    track_slip(vision, slips)
    rng = np.random.default_rng(args.seed)

    total = len(COLOR_ORDER)
    found, pos_err, yaw_err, stacked = 0, [], [], []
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
            ctrl.execute_multi_cube()
            for _ in range(60):
                world.step(render=True)
            stacked.append(count_stacked())
            if stacked[-1] == total:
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
