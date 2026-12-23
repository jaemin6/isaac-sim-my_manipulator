# controllers/joint_control.py
"""
Phase 1: Joint Control
- 기존 방식의 Joint angle 기반 제어
- 키보드로 수동 제어 가능
- Auto-grasp/place 지원
"""

import sys
import os
import numpy as np
from omni.isaac.core.utils.types import ArticulationAction

# 절대 경로로 utils 추가
current_dir = os.path.dirname(os.path.abspath(__file__))
parent_dir = os.path.dirname(current_dir)
utils_dir = os.path.join(parent_dir, 'utils')

sys.path.insert(0, parent_dir)
sys.path.insert(0, utils_dir)

# utils. 접두사 없이 직접 import
from cube_utils import (
    get_cube_position,
    find_nearest_cube,
    attach_cube_to_ee,
    detach_cube
)
from franka_ik import FrankaIK, with_fingers, FINGER_OPEN, FINGER_CLOSED


class JointController:
    """Phase 1: Joint Control"""
    
    def __init__(self, franka, world):
        self.franka = franka
        self.world = world
        self.controller = franka.get_articulation_controller()
        
        # Joint 상태
        self.target_joints = franka.get_joint_positions()
        
        # 상태
        self.ik = None
        self.gripper_closed = False
        self.cube_attached = False
        self.current_cube_index = None
        
        print("[Phase 1] Joint Control initialized")
    
    def manual_control(self, key):
        """
        수동 Joint 제어
        
        Args:
            key (str): 'w', 's', 'a', 'd', 'q', 'e', 'r', 'f', 'g'
        """
        step = 0.1
        
        if key == 'w':
            self.target_joints[1] -= step
            print(f"[Joint] Shoulder Up: {self.target_joints[1]:.2f}")
        elif key == 's':
            self.target_joints[1] += step
            print(f"[Joint] Shoulder Down: {self.target_joints[1]:.2f}")
        elif key == 'a':
            self.target_joints[0] -= step
            print(f"[Joint] Base Left: {self.target_joints[0]:.2f}")
        elif key == 'd':
            self.target_joints[0] += step
            print(f"[Joint] Base Right: {self.target_joints[0]:.2f}")
        elif key == 'q':
            self.target_joints[3] -= step
            print(f"[Joint] Elbow: {self.target_joints[3]:.2f}")
        elif key == 'e':
            self.target_joints[3] += step
            print(f"[Joint] Elbow: {self.target_joints[3]:.2f}")
        elif key == 'r':
            self.target_joints[5] -= step
            print(f"[Joint] Wrist: {self.target_joints[5]:.2f}")
        elif key == 'f':
            self.target_joints[5] += step
            print(f"[Joint] Wrist: {self.target_joints[5]:.2f}")
        elif key == 'g':
            self.toggle_gripper()

        from omni.isaac.core.utils.types import ArticulationAction
        try:
            self.controller.apply_action(
                ArticulationAction(joint_positions=self.target_joints)
            )
        except:
            pass

        for _ in range(5):
            self.world.step(render=True)
    
    def toggle_gripper(self):
        """그리퍼 열고 닫기"""
        if self.gripper_closed:
            self.franka.gripper.open()
            self.gripper_closed = False
            print("[Gripper] OPEN")
        else:
            self.franka.gripper.close()
            self.gripper_closed = True
            print("[Gripper] CLOSED")
    
    def _run(self, traj, finger):
        """관절 궤적을 따라간 뒤 안정화. update()가 마지막 자세를 유지한다."""
        for q in traj:
            self.controller.apply_action(
                ArticulationAction(joint_positions=with_fingers(q, finger)))
            self.world.step(render=True)
        for _ in range(30):
            self.world.step(render=True)
        self.target_joints = with_fingers(traj[-1], finger)
    
    def auto_grasp(self, cube_index=None):
        """
        자동 grasp (Joint angle 기반)
        
        Args:
            cube_index (int): 큐브 인덱스. None이면 가장 가까운 큐브
        
        Returns:
            bool: 성공 여부
        """
        print("\n[Phase 1] Auto-Grasp starting...")
        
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
        print(f"  Position: ({cube_pos[0]:.2f}, {cube_pos[1]:.2f}, {cube_pos[2]:.2f})")
        
        # 2. 그리퍼 열기
        print("[Phase 1] Opening gripper...")
        for _ in range(30):
            self.franka.gripper.open()
            self.world.step(render=True)
        self.gripper_closed = False
        
        # 3. 목표 관절각 계산 (IK)
        if self.ik is None:
            self.ik = FrankaIK(self.franka)
        plan = self.ik.plan_reach(self.franka.get_joint_positions()[:7], cube_pos)
        if plan is None:
            print("[Phase 1] ❌ 도달할 수 없는 위치")
            self.current_cube_index = None
            return False
        
        print("[Phase 1] Moving to pre-grasp...")
        transit, down, _ = plan
        self._run(transit, FINGER_OPEN)
        
        print("[Phase 1] Approaching...")
        self._run(down, FINGER_OPEN)
        
        # 6. Close gripper
        print("[Phase 1] Closing gripper...")
        for _ in range(60):
            self.franka.gripper.close()
            self.world.step(render=True)
        self.gripper_closed = True
        
        for _ in range(20):
            self.world.step(render=True)
        
        # 7. Attach
        if not attach_cube_to_ee(cube_index):
            print("[Phase 1] ❌ Grasp 실패")
            self.current_cube_index = None
            return False
        self.cube_attached = True
        
        # 8. Lift
        print("[Phase 1] Lifting...")
        self._run(down[::-1], FINGER_CLOSED)
        
        print("[Phase 1] ✓ Grasp complete!\n")
        return True
    
    def place(self, target_position):
        """
        큐브 놓기
        
        Args:
            target_position (np.array): 목표 위치 [x, y, z]
        
        Returns:
            bool: 성공 여부
        """
        if not self.cube_attached or self.current_cube_index is None:
            print("[Error] No cube attached!")
            return False
        
        print("\n[Phase 1] Place starting...")
        print(f"  Target: ({target_position[0]:.2f}, {target_position[1]:.2f}, {target_position[2]:.2f})")
        
        # 1. 목표 관절각 계산 (IK)
        goal    = np.asarray(target_position, dtype=float) + np.array([0.0, 0.0, 0.005])
        plan = self.ik.plan_reach(self.franka.get_joint_positions()[:7], goal)
        if plan is None:
            print("[Phase 1] ❌ 도달할 수 없는 위치")
            return False
        
        print("[Phase 1] Moving to hover...")
        transit, down, _ = plan
        self._run(transit, FINGER_CLOSED)
        
        print("[Phase 1] Lowering...")
        self._run(down, FINGER_CLOSED)
        
        # 4. Detach
        print("[Phase 1] Releasing cube...")
        detach_cube(self.current_cube_index)
        self.cube_attached = False
        self.current_cube_index = None
        
        # 5. Open gripper
        for _ in range(40):
            self.franka.gripper.open()
            self.world.step(render=True)
        self.gripper_closed = False
        
        # 6. Retreat (수직으로 빠진다)
        print("[Phase 1] Retreating...")
        self._run(down[::-1], FINGER_OPEN)
        
        print("[Phase 1] ✓ Place complete!\n")
        return True
    
    def update(self):
        """매 프레임 업데이트"""
        try:
            self.controller.apply_action(
                ArticulationAction(joint_positions=self.target_joints)
            )
        except:
            pass