"""
utils/franka_ik.py

Lula IK로 "그리퍼 중심(손가락 사이)"의 월드 목표 위치를 관절각으로 변환한다.
그리퍼는 항상 수직 아래를 향한다. yaw=0이면 손가락이 월드 Y축 방향으로 여닫히고,
yaw만큼 월드 Z축 기준으로 손목을 돌린다.
"""

import numpy as np
from omni.isaac.franka import KinematicsSolver

# URDF의 손가락 사이 중심 프레임 (panda_hand에서 +0.10m, cube_utils.HAND_TO_GRASP_Z와 동일)
GRASP_FRAME    = "right_gripper"

FINGER_OPEN   = 0.04
FINGER_CLOSED = 0.02   # 큐브 반폭(0.025)보다 약간 작게 → 가볍게 쥔다

# 카메라 시야(테이블)를 가리지 않는 대기 자세
HOME_ARM = np.array([0.0, -1.5, 0.0, -2.5, 0.0, 1.5, 0.785])

# 이동 시 거치는 안전 경유점: 스택(최대 4층, 0.70m)보다 높고 팔이 닿는 높이.
# 베이스가 바닥에 있어 수직 자세로는 반경이 커질수록 닿는 높이가 급격히 낮아진다.
VIA_RADIUS = 0.30
SAFE_Z     = 0.74

CLIMB_STEP      = 0.005  # 수직 경로를 만드는 간격 (m)
MAX_IK_JUMP     = 0.15   # 한 간격에서 이보다 크게 변하면 다른 자세로 튄 것 (rad)
REACH_MARGIN    = 0.02   # 팔이 다 펴지는 특이점에서 이만큼 아래까지만 사용 (m)
MIN_CLIMB       = 0.05   # 목표 위로 최소한 확보할 높이 (m)

MAX_JOINT_SPEED = 0.02   # 이동 구간의 평균 관절 속도 상한 (rad/스텝)
CARRY_SPEED     = 0.01   # 큐브를 들고 있을 때의 상한


def down_quat(yaw):
    """수직 아래를 보며 yaw만큼 돌아간 그리퍼 자세 (w, x, y, z)"""
    return np.array([0.0, -np.sin(yaw / 2), np.cos(yaw / 2), 0.0])


class FrankaIK:
    def __init__(self, franka):
        self._lula = KinematicsSolver(
            franka, end_effector_frame_name=GRASP_FRAME).get_kinematics_solver()
        self._lula.set_robot_base_pose(*franka.get_world_pose())

    def solve(self, position, yaw=0.0, warm_start=None):
        """그리퍼 중심이 position에 오는 7축 관절각. 해가 없으면 None."""
        position = np.asarray(position, dtype=float)
        if warm_start is None:
            warm_start = HOME_ARM.copy()
            warm_start[0] = np.arctan2(position[1], position[0])
        q, ok = self._lula.compute_inverse_kinematics(
            GRASP_FRAME, position, down_quat(yaw),
            warm_start=np.asarray(warm_start, dtype=float)[:7],
            position_tolerance=0.001, orientation_tolerance=0.01)
        return np.asarray(q, dtype=float) if ok else None

    def tool_yaw(self, q_arm):
        """관절각에서 현재 그리퍼 yaw를 구한다."""
        _, rot = self._lula.compute_forward_kinematics(
            GRASP_FRAME, np.asarray(q_arm, dtype=float)[:7])
        return float(np.arctan2(-rot[0, 1], rot[1, 1]))

    def _via(self, azimuth, yaw, warm_start=None):
        return self.solve([VIA_RADIUS * np.cos(azimuth),
                           VIA_RADIUS * np.sin(azimuth), SAFE_Z], yaw, warm_start)

    def _climb(self, goal, yaw):
        """
        goal에서 시작해 수직으로 올라가는 연속 관절 경로.
        위에서 내려오며 풀면 특이점 근처에서 IK가 다른 팔 자세로 튈 수 있어
        아래에서 위로, 직전 해를 이어받으며 푼다. 충분히 못 올라가면 None.
        """
        q = self.solve(goal, yaw)
        if q is None:
            return None
        path = [q]
        for z in np.arange(goal[2] + CLIMB_STEP, SAFE_Z, CLIMB_STEP):
            q = self.solve([goal[0], goal[1], z], yaw, warm_start=path[-1])
            if q is None or np.max(np.abs(q - path[-1])) > MAX_IK_JUMP:
                path = path[:-int(REACH_MARGIN / CLIMB_STEP)]
                break
            path.append(q)
        return path if (len(path) - 1) * CLIMB_STEP >= MIN_CLIMB else None

    def plan_reach(self, q_now, goal, yaws=(0.0,), down_steps=120,
                   max_speed=MAX_JOINT_SPEED):
        """
        현재 자세 → 안전 경유점 → goal 위 → goal 수직 하강.
        yaws는 선호 순서대로 시도한다.
        반환: (이동 궤적, 하강 궤적, 사용한 yaw), 도달 불가면 None.
        """
        goal  = np.asarray(goal, dtype=float)
        via_a = self._via(q_now[0], self.tool_yaw(q_now), warm_start=q_now)
        if via_a is None:
            return None
        for yaw in yaws:
            climb = self._climb(goal, yaw)
            if climb is None:
                continue
            via_b = self._via(np.arctan2(goal[1], goal[0]), yaw)
            if via_b is None:
                continue
            down = resample(climb[::-1], down_steps)
            transit = np.concatenate([
                joint_path(q_now, via_a, 60, max_speed),
                joint_path(via_a, via_b, 60, max_speed),
                joint_path(via_b, down[0], 60, max_speed)])
            return transit, down, yaw
        return None

    def rank_square_yaws(self, goal, yaw):
        """
        정사각 물체는 90도마다 같은 모양이므로 yaw + k*90도가 모두 후보다.
        손목(7축)이 가운데에 가까운 순서로 정렬해 반환한다.
        """
        ranked = []
        for k in range(4):
            y = wrap_pi(yaw + k * np.pi / 2)
            q = self.solve(goal, y)
            if q is not None:
                ranked.append((abs(q[6] - HOME_ARM[6]), y))
        return [y for _, y in sorted(ranked)]

    def plan_home(self, q_now):
        """안전 경유점을 거쳐 대기 자세로 복귀하는 궤적."""
        via = self._via(q_now[0], self.tool_yaw(q_now), warm_start=q_now)
        if via is None:
            return joint_path(q_now, HOME_ARM, 120)
        return np.concatenate([joint_path(q_now, via, 60),
                               joint_path(via, HOME_ARM, 60)])


def resample(path, steps):
    """등간격 관절 경로를 부드러운 가감속의 steps개 점으로 다시 나눈다."""
    path = np.asarray(path)
    at   = smoothstep(steps) * (len(path) - 1)
    return np.stack([np.interp(at, np.arange(len(path)), path[:, k])
                     for k in range(path.shape[1])], axis=1)


def wrap_pi(a):
    return float((a + np.pi) % (2 * np.pi) - np.pi)


def smoothstep(steps):
    t = np.linspace(0.0, 1.0, steps)
    return 3 * t**2 - 2 * t**3


def joint_path(q_start, q_end, min_steps, max_speed=MAX_JOINT_SPEED):
    """관절 보간. 많이 움직일수록 스텝을 늘려 속도를 제한한다."""
    q_start, q_end = np.asarray(q_start, float)[:7], np.asarray(q_end, float)[:7]
    steps = max(min_steps, int(np.ceil(np.max(np.abs(q_end - q_start)) / max_speed)))
    return np.array([q_start + a * (q_end - q_start) for a in smoothstep(steps)])


def with_fingers(q_arm, finger):
    return np.concatenate([np.asarray(q_arm)[:7], [finger, finger]])
