"""
utils/franka_ik.py

Lula IK로 "그리퍼 중심(손가락 사이)"의 월드 목표 위치를 관절각으로 변환한다.
그리퍼는 항상 수직 아래를 향하고, 손가락은 월드 Y축 방향으로 여닫힌다.
"""

import numpy as np
from omni.isaac.franka import KinematicsSolver

# URDF의 손가락 사이 중심 프레임 (panda_hand에서 +0.10m, cube_utils.HAND_TO_GRASP_Z와 동일)
GRASP_FRAME    = "right_gripper"
DOWN_QUAT_WXYZ = np.array([0.0, 0.0, 1.0, 0.0])

FINGER_OPEN   = 0.04
FINGER_CLOSED = 0.02   # 큐브 반폭(0.025)보다 약간 작게 → 가볍게 쥔다

# 카메라 시야(테이블)를 가리지 않는 대기 자세
HOME_ARM = np.array([0.0, -1.5, 0.0, -2.5, 0.0, 1.5, 0.785])

# 이동 시 거치는 안전 경유점: 스택(최대 4층, 0.70m)보다 높고 팔이 닿는 높이.
# 베이스가 바닥에 있어 수직 자세로는 반경이 커질수록 닿는 높이가 급격히 낮아진다.
VIA_RADIUS = 0.30
SAFE_Z     = 0.74


class FrankaIK:
    def __init__(self, franka):
        self._lula = KinematicsSolver(
            franka, end_effector_frame_name=GRASP_FRAME).get_kinematics_solver()
        self._lula.set_robot_base_pose(*franka.get_world_pose())

    def solve(self, position, warm_start=None):
        """그리퍼 중심이 position에 오는 7축 관절각. 해가 없으면 None."""
        position = np.asarray(position, dtype=float)
        if warm_start is None:
            warm_start = HOME_ARM.copy()
            warm_start[0] = np.arctan2(position[1], position[0])
        q, ok = self._lula.compute_inverse_kinematics(
            GRASP_FRAME, position, DOWN_QUAT_WXYZ,
            warm_start=np.asarray(warm_start, dtype=float)[:7],
            position_tolerance=0.001, orientation_tolerance=0.01)
        return np.asarray(q, dtype=float) if ok else None

    def _via(self, azimuth, warm_start=None):
        return self.solve([VIA_RADIUS * np.cos(azimuth),
                           VIA_RADIUS * np.sin(azimuth), SAFE_Z], warm_start)

    def _above(self, goal):
        """goal 바로 위에서 닿을 수 있는 가장 높은 점. (위치, 관절각) 또는 None."""
        for z in np.arange(SAFE_Z, goal[2] + 0.02, -0.01):
            p = np.array([goal[0], goal[1], z])
            q = self.solve(p)
            if q is not None:
                return p, q
        return None

    def plan_reach(self, q_now, goal, down_steps=120):
        """
        현재 자세 → 안전 경유점 → goal 위 → goal 수직 하강.
        반환: (이동 궤적, 하강 궤적), 도달 불가면 None.
        """
        goal  = np.asarray(goal, dtype=float)
        above = self._above(goal)
        via_a = self._via(q_now[0])
        via_b = self._via(np.arctan2(goal[1], goal[0]))
        if above is None or via_a is None or via_b is None:
            return None
        down = self.line(above[1], above[0], goal, down_steps)
        if down is None:
            return None
        transit = np.concatenate([
            joint_path(q_now, via_a, 60),
            joint_path(via_a, via_b, 60),
            joint_path(via_b, down[0], 60)])
        return transit, down

    def plan_home(self, q_now):
        """안전 경유점을 거쳐 대기 자세로 복귀하는 궤적."""
        via = self._via(q_now[0])
        if via is None:
            return joint_path(q_now, HOME_ARM, 120)
        return np.concatenate([joint_path(q_now, via, 60),
                               joint_path(via, HOME_ARM, 60)])

    def line(self, q_start, p_start, p_end, steps):
        """p_start → p_end 직선 경로의 관절 궤적 (steps, 7). 해가 없으면 None."""
        p_start, p_end = np.asarray(p_start, float), np.asarray(p_end, float)
        traj, q = [], np.asarray(q_start, dtype=float)[:7]
        for a in smoothstep(steps):
            q = self.solve(p_start + a * (p_end - p_start), warm_start=q)
            if q is None:
                return None
            traj.append(q)
        return np.array(traj)


def smoothstep(steps):
    t = np.linspace(0.0, 1.0, steps)
    return 3 * t**2 - 2 * t**3


def joint_path(q_start, q_end, steps):
    q_start, q_end = np.asarray(q_start, float)[:7], np.asarray(q_end, float)[:7]
    return np.array([q_start + a * (q_end - q_start) for a in smoothstep(steps)])


def with_fingers(q_arm, finger):
    return np.concatenate([np.asarray(q_arm)[:7], [finger, finger]])
