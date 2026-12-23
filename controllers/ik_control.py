# controllers/ik_control.py
"""
Phase 2: IK Control
- Inverse Kinematics 기반 정밀 제어
- 목표 3D 위치로 직접 이동
- mm 단위 정밀도
"""

import sys
import os

# 경로 추가
current_dir = os.path.dirname(os.path.abspath(__file__))
parent_dir = os.path.dirname(current_dir)
utils_dir = os.path.join(parent_dir, 'utils')

sys.path.insert(0, parent_dir)
sys.path.insert(0, utils_dir)

import numpy as np
import time
from omni.isaac.core.utils.types import ArticulationAction

# 프로젝트 루트를 Python 경로에 추가
project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if project_root not in sys.path:
    sys.path.insert(0, project_root)

from cube_utils import (
    get_cube_position,
    find_nearest_cube,
    attach_cube_to_ee,
    detach_cube,
    get_grasp_center
)
from franka_ik import FrankaIK, with_fingers, FINGER_OPEN, FINGER_CLOSED


class IKController:
    """Phase 2: IK Control"""
    
    def __init__(self, franka, world):
        self.franka = franka
        self.world = world
        self.ik = None
        
        # 상태
        self.gripper_closed = False
        self.cube_attached = False
        self.current_cube_index = None
        
        # 성능 측정
        self.performance = {
            'grasp_times': [],
            'place_times': [],
            'position_errors': []
        }
        
        print("[Phase 2] IK Control initialized")
    
    def _run(self, traj, target_position):
        """관절 궤적을 실행하고 그리퍼 중심의 최종 위치 오차(m)를 반환"""
        finger = FINGER_CLOSED if self.gripper_closed else FINGER_OPEN
        controller = self.franka.get_articulation_controller()
        for q in traj:
            controller.apply_action(
                ArticulationAction(joint_positions=with_fingers(q, finger)))
            self.world.step(render=True)
        for _ in range(30):
            self.world.step(render=True)
        error = np.linalg.norm(get_grasp_center() - target_position)
        print(f"[IK] Position error: {error*1000:.2f} mm")
        return error
    
    def _plan(self, target_position):
        """목표까지의 (이동, 수직 하강) 관절 궤적. 도달 불가면 None."""
        if self.ik is None:
            self.ik = FrankaIK(self.franka)
        plan = self.ik.plan_reach(self.franka.get_joint_positions()[:7], target_position)
        if plan is None:
            print(f"[IK] ❌ 도달 불가: {np.round(target_position, 3)}")
        return plan
    
    def auto_grasp(self, cube_index=None):
        """
        IK 기반 자동 grasp
        
        Args:
            cube_index (int): 큐브 인덱스. None이면 가장 가까운 큐브
        
        Returns:
            bool: 성공 여부
        """
        start_time = time.time()
        
        print("\n[Phase 2: IK] Auto-Grasp starting...")
        
        # 1. 큐브 선택
        if cube_index is None:
            ee_pos, _ = self.franka.end_effector.get_world_pose()
            nearest = find_nearest_cube(ee_pos)
            
            if nearest is None:
                print("[Error] No cube detected!")
                return False
            
            cube_index = nearest['index']
            cube_pos = nearest['position']
            print(f"  Selected: Cube_{cube_index}")
        else:
            cube_pos = get_cube_position(cube_index)
            if cube_pos is None:
                print(f"[Error] Cube_{cube_index} not found!")
                return False
        
        self.current_cube_index = cube_index
        print(f"  Position: ({cube_pos[0]:.3f}, {cube_pos[1]:.3f}, {cube_pos[2]:.3f})")
        
        # 2. 그리퍼 열기
        print("[IK] Step 1/4: Opening gripper...")
        for _ in range(30):
            self.franka.gripper.open()
            self.world.step(render=True)
        self.gripper_closed = False
        
        # 3. IK 경로 계산 후 큐브 위로 이동
        plan = self._plan(cube_pos)
        if plan is None:
            self.current_cube_index = None
            return False
        transit, down, _ = plan
        controller = self.franka.get_articulation_controller()
        
        print("[IK] Step 2/4: Moving above cube...")
        for q in transit:
            controller.apply_action(
                ArticulationAction(joint_positions=with_fingers(q, FINGER_OPEN)))
            self.world.step(render=True)
        
        # 4. Approach: 손가락 사이 중심을 큐브 중심에 맞춘다
        print("[IK] Step 3/4: Approaching cube...")
        error = self._run(down, cube_pos)
        
        # 5. 그리퍼 닫기
        print("[IK] Step 4/4: Closing gripper...")
        for _ in range(60):
            self.franka.gripper.close()
            self.world.step(render=True)
        self.gripper_closed = True
        
        # 안정화
        for _ in range(20):
            self.world.step(render=True)
        
        # 6. Attach cube
        if not attach_cube_to_ee(cube_index):
            print("[Phase 2] ❌ Grasp 실패")
            self.current_cube_index = None
            return False
        self.cube_attached = True
        
        # 7. Lift: 내려온 경로를 그대로 되돌아 올라간다
        print("[IK] Lifting cube...")
        for q in down[::-1]:
            controller.apply_action(
                ArticulationAction(joint_positions=with_fingers(q, FINGER_CLOSED)))
            self.world.step(render=True)
        
        # 성능 기록
        elapsed = time.time() - start_time
        
        self.performance['grasp_times'].append(elapsed)
        self.performance['position_errors'].append(error)
        
        print(f"\n[Phase 2] ✓ Grasp Complete!")
        print(f"  Time: {elapsed:.2f}s")
        print(f"  Position Error: {error*1000:.2f} mm\n")
        
        return True
    
    def place(self, target_position):
        """
        IK 기반 큐브 놓기
        
        Args:
            target_position (np.array): 목표 위치 [x, y, z]
        
        Returns:
            bool: 성공 여부
        """
        start_time = time.time()
        
        if not self.cube_attached or self.current_cube_index is None:
            print("[Error] No cube attached!")
            return False
        
        print("\n[Phase 2: IK] Place starting...")
        print(f"  Target: ({target_position[0]:.3f}, {target_position[1]:.3f}, {target_position[2]:.3f})")
        
        # 1~2. 목표 위로 이동 후 바로 위 5mm까지 수직 하강
        place_pos = np.asarray(target_position, dtype=float) + np.array([0.0, 0.0, 0.005])
        plan = self._plan(place_pos)
        if plan is None:
            return False
        transit, down, _ = plan
        controller = self.franka.get_articulation_controller()
        
        print("[IK] Step 1/4: Moving to hover...")
        for q in transit:
            controller.apply_action(
                ArticulationAction(joint_positions=with_fingers(q, FINGER_CLOSED)))
            self.world.step(render=True)
        
        print("[IK] Step 2/4: Lowering to place height...")
        self._run(down, place_pos)
        
        # 3. Detach cube
        print("[IK] Step 3/4: Releasing cube...")
        detach_cube(self.current_cube_index)
        self.cube_attached = False
        self.current_cube_index = None
        
        for _ in range(20):
            self.world.step(render=True)
        
        # 4. Open gripper
        for _ in range(40):
            self.franka.gripper.open()
            self.world.step(render=True)
        self.gripper_closed = False
        
        # 5. Retreat: 수직으로 빠져 스택과의 충돌을 막는다
        print("[IK] Step 4/4: Retreating...")
        for q in down[::-1]:
            controller.apply_action(
                ArticulationAction(joint_positions=with_fingers(q, FINGER_OPEN)))
            self.world.step(render=True)
        
        elapsed = time.time() - start_time
        self.performance['place_times'].append(elapsed)
        
        print(f"\n[Phase 2] ✓ Place Complete!")
        print(f"  Time: {elapsed:.2f}s\n")
        
        return True
    
    def get_performance_summary(self):
        """성능 요약 반환"""
        perf = self.performance
        
        summary = {
            'total_grasps': len(perf['grasp_times']),
            'total_places': len(perf['place_times'])
        }
        
        if perf['grasp_times']:
            summary['avg_grasp_time'] = np.mean(perf['grasp_times'])
            summary['std_grasp_time'] = np.std(perf['grasp_times'])
        
        if perf['place_times']:
            summary['avg_place_time'] = np.mean(perf['place_times'])
            summary['std_place_time'] = np.std(perf['place_times'])
        
        if perf['position_errors']:
            summary['avg_position_error'] = np.mean(perf['position_errors'])
            summary['std_position_error'] = np.std(perf['position_errors'])
        
        return summary
    
    def print_performance(self):
        """성능 출력"""
        summary = self.get_performance_summary()
        
        print(f"\n{'='*60}")
        print("PHASE 2: IK CONTROL - PERFORMANCE")
        print(f"{'='*60}")
        print(f"Total Grasps:      {summary.get('total_grasps', 0)}")
        print(f"Total Places:      {summary.get('total_places', 0)}")
        
        if 'avg_grasp_time' in summary:
            print(f"\nGrasp Time:        {summary['avg_grasp_time']:.2f}s ± {summary['std_grasp_time']:.2f}s")
        
        if 'avg_place_time' in summary:
            print(f"Place Time:        {summary['avg_place_time']:.2f}s ± {summary['std_place_time']:.2f}s")
        
        if 'avg_position_error' in summary:
            print(f"\nPosition Error:    {summary['avg_position_error']*1000:.2f} mm ± {summary['std_position_error']*1000:.2f} mm")
        
        print(f"{'='*60}\n")
    
    def reset_performance(self):
        """성능 데이터 초기화"""
        self.performance = {
            'grasp_times': [],
            'place_times': [],
            'position_errors': []
        }
        print("[Phase 2] Performance data reset!")
    
    def update(self):
        """매 프레임 업데이트 (IK는 특별한 업데이트 없음)"""
        pass