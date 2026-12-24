"""
record_demo.py - README용 데모 영상 녹화

무작위로 놓인 큐브를 Phase 3으로 쌓는 과정을 비스듬한 시점에서 녹화한다.
왼쪽 아래에는 탑다운 카메라의 최근 YOLO 감지 결과를 겹쳐 보여준다.

실행:
  cd ~/isaac-sim
  ./python.sh standalone_examples/my_manipulator/record_demo.py --seed 2 --out /tmp/demo.mp4
"""

import argparse
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--seed", type=int, default=2)
parser.add_argument("--out", default="/tmp/demo.mp4")
parser.add_argument("--every", type=int, default=6, help="물리 스텝 몇 번마다 한 장 찍을지")
args = parser.parse_args()

from isaacsim.simulation_app import SimulationApp
simulation_app = SimulationApp({"headless": True})

from omni.isaac.core.utils.extensions import enable_extension
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import cv2
import numpy as np
import omni.replicator.core as rep
import omni.timeline
from sim.world import setup_world
from controllers.unified_controller import UnifiedController, STACK_TARGET_XY
from cube_utils import shuffle_cubes

SIZE    = (960, 640)
INSET_W = 270
TABLE   = (slice(195, 575), slice(275, 750))   # 탑다운 이미지에서 테이블 부분 (v, u)
FPS     = 30


class Recorder:
    def __init__(self, world, vision):
        cam = rep.create.camera(position=(1.75, 1.05, 1.35), look_at=(0.3, 0.0, 0.6),
                                focal_length=26.0)
        self.annot = rep.AnnotatorRegistry.get_annotator("rgb")
        self.annot.attach([rep.create.render_product(cam, SIZE)])
        self.writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, SIZE)
        self.inset, self.steps, self.frames = None, 0, 0
        self.capturing = False      # 비전 촬영 중에는 매 스텝 렌더링해야 한다

        self._step, get_frames, model = world.step, vision._get_frames, vision.yolo_model

        def rendered_frames():
            self.capturing = True
            try:
                return get_frames()
            finally:
                self.capturing = False

        def model_with_inset(img, **kw):
            results = model(img, **kw)
            view = results[0].plot(img=img.copy(), line_width=2, conf=False)[TABLE]
            h = INSET_W * view.shape[0] // view.shape[1]
            self.inset = cv2.resize(view, (INSET_W, h), interpolation=cv2.INTER_AREA)
            return results

        world.step, vision._get_frames, vision.yolo_model = self.step, rendered_frames, model_with_inset

    def step(self, render=True):
        self.steps += 1
        shoot = self.steps % args.every == 0
        self._step(render=self.capturing or shoot)
        if shoot:
            self.write()

    def write(self):
        rgb = np.asarray(self.annot.get_data())
        if rgb.ndim != 3:
            return
        frame = rgb[:, :, 2::-1].copy()
        if self.inset is not None:
            h, w = self.inset.shape[:2]
            y = SIZE[1] - h - 12
            frame[y:y + h, 12:12 + w] = self.inset
            cv2.rectangle(frame, (11, y - 1), (12 + w, y + h), (255, 255, 255), 2)
        self.writer.write(frame)
        self.frames += 1


class _NoRenderApp:
    def update(self):
        pass


def main():
    world, franka, _ = setup_world()
    omni.timeline.get_timeline_interface().play()
    world.reset()
    ctrl = UnifiedController(franka, world)
    ctrl.current_phase, ctrl.phase3_calibrated, ctrl.app = 3, True, _NoRenderApp()
    ctrl.phase3._move_home()
    shuffle_cubes(np.random.default_rng(args.seed), STACK_TARGET_XY)
    ctrl.phase3._ensure_camera_ready()
    for _ in range(30):
        world.step(render=True)

    recorder = Recorder(world, ctrl.phase3)
    ctrl.execute_multi_cube()
    for _ in range(FPS * args.every):       # 완성된 모습 1초
        world.step(render=True)
    recorder.writer.release()
    print(f"[Demo] {recorder.frames}프레임 → {args.out}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
        simulation_app.close()
