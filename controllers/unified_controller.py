# controllers/unified_controller.py
"""
- 모든 Phase (1~4) 통합 관리
- 키보드로 모드 전환
- 각 Phase별 성능 비교
- [v12] ROS2 Bridge 통합

[수정사항]
- camera → ros2_bridge 인자 변경
- VisionController에 ros2_bridge 전달
- 종료 시 ROS2 노드 정리 (shutdown)
"""

import sys
import os
import numpy as np
import carb.input
from omni.isaac.core.objects import VisualSphere
from pxr import UsdPhysics
from omni.isaac.core.utils.stage import get_current_stage

current_dir = os.path.dirname(os.path.abspath(__file__))
parent_dir  = os.path.dirname(current_dir)
utils_dir   = os.path.join(parent_dir, 'utils')

sys.path.insert(0, parent_dir)
sys.path.insert(0, utils_dir)

from controllers.joint_control import JointController
from controllers.ik_control import IKController
from controllers.vision_control import VisionController, COLOR_ORDER
from cube_utils import get_all_cubes, shuffle_cubes


STACK_TARGET_XY = (0.40, 0.00)  # 0.50에서는 4층 위로 팔이 닿지 않는다
STACK_BASE_Z    = 0.525   # 테이블 위 큐브 중심 높이
CUBE_HEIGHT     = 0.05


class UnifiedController:
    """모든 Phase를 통합한 컨트롤러"""

    def __init__(self, franka, world, ros2_bridge=None):
        self.franka      = franka
        self.world       = world
        self.ros2_bridge = ros2_bridge or {'enabled': False}

        import omni.kit.app
        self.app = omni.kit.app.get_app()

        self.phase1 = JointController(franka, world)
        self.phase2 = IKController(franka, world)

        self.phase3 = VisionController(franka, world, self.ros2_bridge)

        self.phase3_calibrated = False
        self.current_phase     = 1
        self.target_position   = np.array([0.3, 0.3, 0.55])
        self.pending_action    = None

        ros2_str = "✅ 활성화" if self.ros2_bridge.get('enabled') else "⚠️  비활성화"
        print(f"[UnifiedController] ROS2 Bridge: {ros2_str}")

        self.create_target_marker()
        self.setup_keyboard()
        self.print_controls()

    def print_controls(self):
        print("\n" + "="*60)
        print("통합 로봇 학습 시스템")
        print("="*60)
        print("MODE SELECTION:")
        print("  1         : Phase 1 - Joint Control")
        print("  2         : Phase 2 - IK Control")
        print("  3         : Phase 3 - Vision")
        print("  4         : Phase 4 - RL [준비중]")
        print("")
        print("ACTIONS:")
        print("  SPACE     : Auto-Grasp")
        print("  P         : Place")
        print("  M         : Multi-Cube Stacking Mode")
        print("  N         : 큐브 무작위 재배치 (위치 + 회전)")
        print("  L         : Show Performance")
        print("  C         : Compare All Phases")
        print("")
        print("MANUAL CONTROL (Phase 1 only):")
        print("  W/S/A/D/Q/E/R/F/G")
        print("")
        print("TARGET POSITION:")
        print("  Arrow Keys: Move target (X/Y)")
        print("  [ / ]     : Adjust height (Z)")
        print("")
        print("ROS2 (별도 터미널):")
        print("  ros2 topic list")
        print("  ros2 topic pub /stack_command std_msgs/String \"data: 'start'\" --once")
        print("="*60)
        print(f"Current Phase: {self.current_phase}")
        print("="*60 + "\n")

    def create_target_marker(self):
        self.target_marker = VisualSphere(
            prim_path="/World/TargetMarker",
            name="target_marker",
            position=self.target_position,
            radius=0.01,
            color=np.array([1.0, 0.5, 0.0])
        )
        self.world.scene.add(self.target_marker)

        stage       = get_current_stage()
        marker_prim = stage.GetPrimAtPath("/World/TargetMarker")
        if marker_prim.HasAPI(UsdPhysics.RigidBodyAPI):
            marker_prim.RemoveAPI(UsdPhysics.RigidBodyAPI)
        if marker_prim.HasAPI(UsdPhysics.CollisionAPI):
            marker_prim.RemoveAPI(UsdPhysics.CollisionAPI)

    def setup_keyboard(self):
        import omni.appwindow
        appwindow   = omni.appwindow.get_default_app_window()
        input_iface = carb.input.acquire_input_interface()
        self.keyboard    = appwindow.get_keyboard()
        self.sub_keyboard = input_iface.subscribe_to_keyboard_events(
            self.keyboard, self._on_keyboard_event
        )

    def _on_keyboard_event(self, event, *args, **kwargs):
        if event.type == carb.input.KeyboardEventType.KEY_PRESS:

            if event.input == carb.input.KeyboardInput.KEY_1:
                self.current_phase = 1
                print(f"\n[Mode] Phase 1: Joint Control")
                self.print_phase_info()
            elif event.input == carb.input.KeyboardInput.KEY_2:
                self.current_phase = 2
                print(f"\n[Mode] Phase 2: IK Control")
                self.print_phase_info()
            elif event.input == carb.input.KeyboardInput.KEY_3:
                self.current_phase = 3
                print(f"\n[Mode] Phase 3: Vision-based")
                self.print_phase_info()
            elif event.input == carb.input.KeyboardInput.KEY_4:
                self.current_phase = 4
                print(f"\n[Mode] Phase 4: RL [준비중]")

            elif event.input == carb.input.KeyboardInput.SPACE:
                if self.pending_action is None:
                    print("[Input] SPACE → grasp 예약됨")
                    self.pending_action = 'grasp'
                else:
                    print(f"[Input] 이미 '{self.pending_action}' 실행 중, 무시됨")

            elif event.input == carb.input.KeyboardInput.P:
                if self.pending_action is None:
                    print("[Input] P → place 예약됨")
                    self.pending_action = 'place'
                else:
                    print(f"[Input] 이미 '{self.pending_action}' 실행 중, 무시됨")

            elif event.input == carb.input.KeyboardInput.M:
                if self.pending_action is None:
                    print("[Input] M → multi-cube 스태킹 예약됨")
                    self.pending_action = 'multi'
                else:
                    print(f"[Input] 이미 '{self.pending_action}' 실행 중, 무시됨")

            elif event.input == carb.input.KeyboardInput.N:
                if self.pending_action is None:
                    print("[Input] N → 큐브 무작위 재배치 예약됨")
                    self.pending_action = 'shuffle'

            elif event.input == carb.input.KeyboardInput.L:
                self.show_performance()
            elif event.input == carb.input.KeyboardInput.C:
                self.compare_phases()

            elif self.current_phase == 1:
                if event.input == carb.input.KeyboardInput.W:
                    self.phase1.manual_control('w')
                elif event.input == carb.input.KeyboardInput.S:
                    self.phase1.manual_control('s')
                elif event.input == carb.input.KeyboardInput.A:
                    self.phase1.manual_control('a')
                elif event.input == carb.input.KeyboardInput.D:
                    self.phase1.manual_control('d')
                elif event.input == carb.input.KeyboardInput.Q:
                    self.phase1.manual_control('q')
                elif event.input == carb.input.KeyboardInput.E:
                    self.phase1.manual_control('e')
                elif event.input == carb.input.KeyboardInput.R:
                    self.phase1.manual_control('r')
                elif event.input == carb.input.KeyboardInput.F:
                    self.phase1.manual_control('f')
                elif event.input == carb.input.KeyboardInput.G:
                    self.phase1.manual_control('g')

            if event.input == carb.input.KeyboardInput.UP:
                self.target_position[0] += 0.05
                self.update_target_marker()
            elif event.input == carb.input.KeyboardInput.DOWN:
                self.target_position[0] -= 0.05
                self.update_target_marker()
            elif event.input == carb.input.KeyboardInput.LEFT:
                self.target_position[1] += 0.05
                self.update_target_marker()
            elif event.input == carb.input.KeyboardInput.RIGHT:
                self.target_position[1] -= 0.05
                self.update_target_marker()
            elif event.input == carb.input.KeyboardInput.LEFT_BRACKET:
                self.target_position[2] -= 0.05
                self.update_target_marker()
            elif event.input == carb.input.KeyboardInput.RIGHT_BRACKET:
                self.target_position[2] += 0.05
                self.update_target_marker()

    def update_target_marker(self):
        self.target_marker.set_world_pose(position=self.target_position)
        print(f"[Target] ({self.target_position[0]:.2f}, "
              f"{self.target_position[1]:.2f}, "
              f"{self.target_position[2]:.2f})")

    def print_phase_info(self):
        if self.current_phase == 1:
            print("  - Joint angle 기반 제어")
        elif self.current_phase == 2:
            print("  - Inverse Kinematics 기반")
        elif self.current_phase == 3:
            print("  - 카메라 비전 기반 인식")
            print("  - RGB 색상으로 큐브 감지")
            ros2_str = "활성화" if self.ros2_bridge.get('enabled') else "비활성화"
            print(f"  - ROS2 Bridge: {ros2_str}")

    # ================================================================
    #  공통 인터페이스
    # ================================================================

    def execute_grasp(self):
        if self.current_phase == 1:
            self.phase1.auto_grasp()
        elif self.current_phase == 2:
            self.phase2.auto_grasp()
        elif self.current_phase == 3:
            if not self.phase3_calibrated:
                print("[Setup] Running camera calibration...")
                if self.phase3.calibrate_homography():
                    self.phase3_calibrated = True
                    print("[Setup] ✓ Calibration complete!")
                else:
                    print("[Warning] Calibration failed. Trying anyway...")
            self.phase3.auto_grasp()
        elif self.current_phase == 4:
            print("[Phase 4] RL - 준비중")

    def execute_place(self):
        if self.current_phase == 1:
            self.phase1.place(self.target_position)
        elif self.current_phase == 2:
            self.phase2.place(self.target_position)
        elif self.current_phase == 3:
            self.phase3.place(self.target_position)
        elif self.current_phase == 4:
            print("[Phase 4] RL - 준비중")

    def execute_multi_cube(self):
        # Phase 3은 색 목록만 알고 시작하며, 위치는 매번 카메라로 찾는다
        if self.current_phase == 3:
            num_cubes = len(COLOR_ORDER)
        else:
            cubes     = get_all_cubes()
            num_cubes = len(cubes)
            if not cubes:
                print("[Error] No cubes found!")
                return
        print(f"\n{'='*60}")
        print(f"STACKING MODE (Phase {self.current_phase})")
        print(f"Stacking {num_cubes} cubes at XY={STACK_TARGET_XY}")
        print(f"{'='*60}\n")

        # Phase 3 캘리브레이션
        if self.current_phase == 3 and not self.phase3_calibrated:
            print("[Setup] Running camera calibration...")
            if self.phase3.calibrate_homography():
                self.phase3_calibrated = True
                print("[Setup] ✓ Calibration complete!")
            else:
                print("[Warning] Calibration failed. Trying anyway...")

        placed_cubes = set()
        failed_cubes = set()
        layer        = 0
        self.phase3.abort_requested = False

        # Phase 3은 놓친 큐브를 다시 집을 수 있도록 시도 횟수에 여유를 둔다
        attempts = num_cubes * 2 if self.current_phase == 3 else num_cubes
        for stack_i in range(attempts):
            if len(placed_cubes) == num_cubes:
                break
            if self.phase3.abort_requested:
                print("[Stack] 중단 요청 → 종료")
                break
            print(f"\n--- 시도 {stack_i + 1} ({len(placed_cubes)}/{num_cubes} 완료) ---")

            target_z             = STACK_BASE_Z + layer * CUBE_HEIGHT
            self.target_position = np.array([
                STACK_TARGET_XY[0], STACK_TARGET_XY[1], target_z])
            print(f"[Target] Stack layer {layer + 1}: "
                  f"XY=({STACK_TARGET_XY[0]:.2f}, {STACK_TARGET_XY[1]:.2f}), "
                  f"Z={target_z:.3f}m")
            self.update_target_marker()

            # ── GRASP ─────────────────────────────────────────────
            if self.current_phase == 1:
                success = self.phase1.auto_grasp(cube_index=cubes[stack_i]['index'])
            elif self.current_phase == 2:
                success = self.phase2.auto_grasp(cube_index=cubes[stack_i]['index'])
            elif self.current_phase == 3:
                success = self.phase3.auto_grasp(
                    exclude_cubes=placed_cubes | failed_cubes,
                    keep_out=STACK_TARGET_XY if layer > 0 else None)
            else:
                print(f"[Phase {self.current_phase}] 준비중")
                break

            if not success and self.current_phase == 3:
                print("[Stack] 집을 수 있는 큐브가 더 없음 → 종료")
                break
            if not success:
                print(f"[Warning] Grasp 시작 실패, 건너뜀")
                continue

            # ── GRASP 완료 대기 ────────────────────────────────────
            if self.current_phase == 3:
                grabbed_index = self.phase3.current_cube_index
                while self.phase3.is_busy():
                    self.phase3.update()
                    self.world.step(render=True)
                    self.app.update()

                if not self.phase3.cube_attached:
                    print(f"[Warning] Grasp 실패 (cube not attached)")
                    failed_cubes.add(grabbed_index)
                    continue

                print(f"[Stack] Cube_{grabbed_index} 집음")
            else:
                grabbed_index = cubes[stack_i]['index']
                for _ in range(20):
                    self.world.step(render=True)

            # ── PLACE ─────────────────────────────────────────────
            if self.current_phase == 1:
                placed = self.phase1.place(self.target_position)
            elif self.current_phase == 2:
                placed = self.phase2.place(self.target_position)
            else:
                placed = self.phase3.place(self.target_position, stack_index=layer)
            if not placed and self.current_phase == 3 and self.phase3.dropped:
                continue
            if not placed:
                print("[Warning] Place 실패 → 스태킹 중단")
                break

            # ── PLACE 완료 대기 ────────────────────────────────────
            if self.current_phase == 3:
                while self.phase3.is_busy():
                    self.phase3.update()
                    self.world.step(render=True)
                    self.app.update()
            else:
                for _ in range(30):
                    self.world.step(render=True)

            if self.current_phase == 3 and self.phase3.abort_requested:
                continue
            if self.current_phase == 3 and self.phase3.dropped:
                if layer > 0 and not self.phase3.stack_intact(STACK_TARGET_XY, layer):
                    print("[Stack] ❌ 떨어진 큐브에 스택이 무너짐 → 종료")
                    break
                print("[Stack] 떨어뜨린 큐브를 다시 찾아 시도")
                continue
            if self.current_phase == 3 and not self.phase3.last_place_ok:
                print("[Stack] ❌ 큐브가 제자리에 없음 (스택이 무너졌거나 떨어뜨림) → 종료")
                break
            placed_cubes.add(grabbed_index)
            layer += 1
            print(f"[Stack] ✓ Cube_{grabbed_index} placed at "
                  f"layer {layer} (Z={target_z:.3f}m)")

        print(f"\n{'='*60}")
        print(f"STACKING 종료 - "
              f"{len(placed_cubes)}/{num_cubes} cubes stacked!")
        print(f"{'='*60}\n")

        if self.current_phase == 2:
            self.phase2.print_performance()
        elif self.current_phase == 3:
            self.phase3.print_performance()

    def show_performance(self):
        if self.current_phase == 2:
            self.phase2.print_performance()
        elif self.current_phase == 3:
            self.phase3.print_performance()
        else:
            print(f"[Phase {self.current_phase}] "
                  f"Performance tracking not available")

    def compare_phases(self):
        print(f"\n{'='*60}")
        print("PHASE COMPARISON")
        print(f"{'='*60}\n")

        if self.phase2.performance['grasp_times']:
            summary2 = self.phase2.get_performance_summary()
            print("Phase 2: IK Control")
            print(f"  Grasps: {summary2['total_grasps']}")
            if 'avg_grasp_time' in summary2:
                print(f"  Avg Grasp Time: {summary2['avg_grasp_time']:.2f}s")
            if 'avg_position_error' in summary2:
                print(f"  Avg Error: "
                      f"{summary2['avg_position_error']*1000:.2f} mm")
            print()
        else:
            print("Phase 2: No data yet\n")

        if self.phase3.performance['grasp_times']:
            summary3 = self.phase3.get_performance_summary()
            print("Phase 3: Vision Control")
            print(f"  Grasps: {summary3['total_grasps']}")
            if 'avg_grasp_time' in summary3:
                print(f"  Avg Grasp Time: "
                      f"{summary3['avg_grasp_time']:.2f}s")
            if 'avg_detection_error' in summary3:
                print(f"  Avg Detection Error: "
                      f"{summary3['avg_detection_error']*1000:.2f} mm")
            print()
        else:
            print("Phase 3: No data yet\n")

        print("Phase 1: Joint Control - Manual tracking needed")
        print("Phase 4: RL - Not implemented")
        print(f"\n{'='*60}\n")

    def update(self):
        """매 프레임 업데이트"""
        if self.pending_action is not None:
            action              = self.pending_action
            self.pending_action = None

            if action == 'grasp':
                self.execute_grasp()
            elif action == 'place':
                self.execute_place()
            elif action == 'multi':
                self.execute_multi_cube()
            elif action == 'shuffle':
                if self.phase3.is_busy() or any(
                        p.cube_attached for p in (self.phase1, self.phase2, self.phase3)):
                    print("[Warning] 동작 중이거나 큐브를 들고 있어 재배치할 수 없음")
                else:
                    shuffle_cubes(keep_out_xy=STACK_TARGET_XY)

        if self.current_phase == 1:
            self.phase1.update()
        elif self.current_phase == 2:
            self.phase2.update()
        # ROS2 명령(start/stop/target_pose)은 어떤 모드에서든 받아야 하므로 항상 호출
        self.phase3.update()
        self._handle_ros2_requests()

    def _handle_ros2_requests(self):
        if self.pending_action is not None or self.phase3.is_busy():
            return
        if self.phase3.take_start_command():
            print("[ROS2] start → Phase 3 스태킹 시작")
            self.current_phase  = 3
            self.pending_action = 'multi'
            return
        target = self.phase3.take_external_target()
        if target is None:
            return
        self.target_position = target
        self.update_target_marker()
        if self.phase3.cube_attached:
            self.current_phase  = 3
            self.pending_action = 'place'

    def shutdown(self):
        """종료 시 ROS2 노드 정리"""
        if hasattr(self.phase3, 'shutdown'):
            self.phase3.shutdown()
        print("[UnifiedController] Shutdown complete")
        