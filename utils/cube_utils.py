"""
utils/cube_utils.py

[v5 핵심 개선]
get_cube_position():
  - 기존: UsdGeom.Xformable.ComputeLocalToWorldTransform(0)
    → 시뮬 시작 시점 고정값 → 큐브가 밀려나도 감지 못함
  - v5: RigidPrim.get_world_pose() 우선 (PhysX 실시간)
    → 큐브가 어디로 이동했든 실제 위치 반환
    → fallback: USD current_time → timecode=0

attach_cube_to_ee():
  - RigidPrim API로 큐브/panda_hand 실시간 transform 읽기
  - 그리퍼 중심이 큐브에서 멀면 attach 거부
  - velocity 리셋으로 snap 방지
"""

import numpy as np
from pxr import UsdGeom, UsdPhysics, Gf
from omni.isaac.core.utils.stage import get_current_stage

HAND_PATH           = "/World/Franka/panda_hand"
HAND_TO_GRASP_Z     = 0.10    # panda_hand 원점 → 손가락 사이 중심
MAX_ATTACH_DISTANCE = 0.02    # 이보다 멀면 "집지 못한 것"으로 판정


# ------------------------------------------------------------------ #
#  보조: transform 변환
# ------------------------------------------------------------------ #

def _gf_matrix_to_np(gf_mat):
    return np.array([[gf_mat[r][c] for c in range(4)] for r in range(4)])


def _np_to_gf_vec3f(v):
    return Gf.Vec3f(float(v[0]), float(v[1]), float(v[2]))


def _rotation_matrix_to_quat(R):
    """3x3 rotation matrix → Gf.Quatf (w, x, y, z), Shepperd method"""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return Gf.Quatf(float(w), float(x), float(y), float(z))


def _quat_wxyz_to_rotation_matrix(quat_wxyz):
    """Isaac Sim 쿼터니언 (w,x,y,z) → 3x3 rotation matrix"""
    w, x, y, z = (float(quat_wxyz[0]), float(quat_wxyz[1]),
                  float(quat_wxyz[2]), float(quat_wxyz[3]))

    # 검증: norm이 1에 가까워야 함
    norm = np.sqrt(w*w + x*x + y*y + z*z)
    if abs(norm - 1.0) > 0.01:
        w, x, y, z = w/norm, x/norm, y/norm, z/norm

    return np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - w*z),     2*(x*z + w*y)],
        [    2*(x*y + w*z), 1 - 2*(x*x + z*z),     2*(y*z - w*x)],
        [    2*(x*z - w*y),     2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])


# ------------------------------------------------------------------ #
#  [v5] RigidPrim으로 실시간 world pose 읽기
# ------------------------------------------------------------------ #

def _get_rigid_world_pos(prim_path):
    """
    RigidPrim.get_world_pose()로 PhysX 실시간 위치 반환.
    반환: pos [3] 또는 실패 시 None
    """
    try:
        from omni.isaac.core.prims import RigidPrim
        rigid = RigidPrim(prim_path=prim_path)
        pos, _ = rigid.get_world_pose()
        return np.array(pos, dtype=float)
    except Exception:
        return None


def _get_rigid_world_pose(prim_path):
    """
    RigidPrim.get_world_pose()로 PhysX 실시간 위치+회전 반환.
    반환: (pos [3], rot_mat [3x3]) 또는 실패 시 (None, None)
    """
    try:
        from omni.isaac.core.prims import RigidPrim
        rigid = RigidPrim(prim_path=prim_path)
        pos, quat = rigid.get_world_pose()
        pos  = np.array(pos,  dtype=float)
        quat = np.array(quat, dtype=float)
        rot  = _quat_wxyz_to_rotation_matrix(quat)
        det  = np.linalg.det(rot)
        if abs(det - 1.0) > 0.1:
            return None, None
        return pos, rot
    except Exception as e:
        print(f"[Cube] RigidPrim failed ({prim_path}): {e}")
        return None, None


def _get_usd_world_pose(prim, label=""):
    """USD Xformable fallback: current_time → timecode=0"""
    try:
        import omni.timeline
        current_time = omni.timeline.get_timeline_interface().get_current_time()
    except Exception:
        current_time = 0.0

    xform = UsdGeom.Xformable(prim)
    for tc in [current_time, 0.0]:
        try:
            mat = _gf_matrix_to_np(xform.ComputeLocalToWorldTransform(tc))
            # USD(Gf) 행렬은 row-vector 규약: 이동은 마지막 행, 회전은 전치
            pos = mat[3, :3]
            rot = mat[:3, :3].T
            if abs(np.linalg.det(rot) - 1.0) < 0.1:
                return pos, rot
        except Exception:
            continue
    return None, None


# ------------------------------------------------------------------ #
#  [v5] get_cube_position: RigidPrim 실시간 위치 우선
# ------------------------------------------------------------------ #

def get_cube_position(cube_index=0):
    """
    큐브 실시간 위치 반환.
    [v5] RigidPrim(PhysX) 우선 → USD fallback
    → 큐브가 밀려나거나 이동해도 실제 위치 반환
    """
    cube_path = f"/World/Cube_{cube_index}"

    # 1순위: RigidPrim (PhysX 실시간)
    pos = _get_rigid_world_pos(cube_path)
    if pos is not None:
        return pos

    # 2순위: USD fallback
    stage = get_current_stage()
    cube = stage.GetPrimAtPath(cube_path)
    if not cube or not cube.IsValid():
        return None
    try:
        import omni.timeline
        current_time = omni.timeline.get_timeline_interface().get_current_time()
    except Exception:
        current_time = 0.0

    xform = UsdGeom.Xformable(cube)
    for tc in [current_time, 0.0]:
        try:
            mat_gf = xform.ComputeLocalToWorldTransform(tc)
            pos_gf = mat_gf.ExtractTranslation()
            return np.array([pos_gf[0], pos_gf[1], pos_gf[2]])
        except Exception:
            continue
    return None


def get_cube_pose(cube_index):
    """(위치, yaw) 정답값. 비전 오차 평가용."""
    pos, rot = _get_rigid_world_pose(f"/World/Cube_{cube_index}")
    if pos is None:
        return None
    return pos, float(np.arctan2(rot[1, 0], rot[0, 0]))


def get_all_cubes():
    """모든 큐브 실시간 위치 반환"""
    cubes_info = []
    i = 0
    while True:
        cube_path = f"/World/Cube_{i}"
        stage = get_current_stage()
        cube = stage.GetPrimAtPath(cube_path)
        if not cube or not cube.IsValid():
            break
        pos = get_cube_position(i)
        if pos is not None:
            cubes_info.append({
                'index': i,
                'path': cube_path,
                'position': pos
            })
        i += 1
    return cubes_info


def find_nearest_cube(reference_position):
    cubes = get_all_cubes()
    if not cubes:
        return None
    nearest, min_distance = None, float('inf')
    for cube_info in cubes:
        pos = cube_info['position']
        distance = np.sqrt(
            (pos[0] - reference_position[0])**2 +
            (pos[1] - reference_position[1])**2
        )
        if distance < min_distance:
            min_distance = distance
            nearest = cube_info
    return nearest


# ------------------------------------------------------------------ #
#  velocity 리셋
# ------------------------------------------------------------------ #

def _reset_rigid_body_velocity(cube_prim):
    """선속도/각속도 강제 0 리셋. attach/detach 직전 호출."""
    try:
        vel_attr = cube_prim.GetAttribute("physics:velocity")
        ang_attr = cube_prim.GetAttribute("physics:angularVelocity")
        if vel_attr and vel_attr.IsValid():
            vel_attr.Set(Gf.Vec3f(0.0, 0.0, 0.0))
        if ang_attr and ang_attr.IsValid():
            ang_attr.Set(Gf.Vec3f(0.0, 0.0, 0.0))
        print(f"[Cube] ✅ Velocity reset to zero")
    except Exception as e:
        print(f"[Cube] ⚠️  Velocity reset failed: {e}")


# ------------------------------------------------------------------ #
#  attach_cube_to_ee
# ------------------------------------------------------------------ #

def get_grasp_center():
    """손가락 사이 중심의 월드 위치. (panda_hand 원점이 아님)"""
    hand_pos, hand_rot = _get_rigid_world_pose(HAND_PATH)
    if hand_pos is None:
        return None
    return hand_pos + hand_rot @ np.array([0.0, 0.0, HAND_TO_GRASP_Z])


def attach_cube_to_ee(cube_index):
    """
    큐브를 panda_hand에 FixedJoint로 고정한다.
    그리퍼가 실제로 큐브 위치에 있을 때만 성공하며, 아니면 False.
    """
    stage     = get_current_stage()
    cube_path = f"/World/Cube_{cube_index}"
    cube_prim = stage.GetPrimAtPath(cube_path)
    if not cube_prim or not cube_prim.IsValid():
        print(f"[Error] Cube_{cube_index} not found")
        return False

    # franka.end_effector는 panda_rightfinger이므로, joint를 거는 panda_hand를 직접 읽는다.
    cube_pos, cube_rot = _get_rigid_world_pose(cube_path)
    hand_pos, hand_rot = _get_rigid_world_pose(HAND_PATH)
    if cube_pos is None or hand_pos is None:
        print("[Error] pose 읽기 실패")
        return False

    grasp_center = hand_pos + hand_rot @ np.array([0.0, 0.0, HAND_TO_GRASP_Z])
    distance = np.linalg.norm(cube_pos - grasp_center)
    if distance > MAX_ATTACH_DISTANCE:
        print(f"[Cube] ❌ 그리퍼 중심-큐브 거리 {distance*1000:.0f}mm "
              f"> {MAX_ATTACH_DISTANCE*1000:.0f}mm → attach 취소")
        return False

    rel_pos = hand_rot.T @ (cube_pos - hand_pos)
    rel_rot = hand_rot.T @ cube_rot

    _reset_rigid_body_velocity(cube_prim)

    joint_path = f"/World/GraspJoint_{cube_index}"
    existing = stage.GetPrimAtPath(joint_path)
    if existing and existing.IsValid():
        stage.RemovePrim(existing.GetPath())

    joint = UsdPhysics.FixedJoint.Define(stage, joint_path)
    joint.CreateBody0Rel().SetTargets([cube_path])
    joint.CreateBody1Rel().SetTargets([HAND_PATH])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    joint.CreateLocalPos1Attr().Set(_np_to_gf_vec3f(rel_pos))
    joint.CreateLocalRot1Attr().Set(_rotation_matrix_to_quat(rel_rot))

    print(f"[Cube] ✅ Attached Cube_{cube_index} (중심 오차 {distance*1000:.1f}mm)")
    return True


# ------------------------------------------------------------------ #
#  detach_cube
# ------------------------------------------------------------------ #

def detach_cube(cube_index):
    """joint 제거. detach 직전 velocity 리셋 → 튕김 방지."""
    stage = get_current_stage()
    joint_path = f"/World/GraspJoint_{cube_index}"
    joint_prim = stage.GetPrimAtPath(joint_path)

    if joint_prim and joint_prim.IsValid():
        cube_path = f"/World/Cube_{cube_index}"
        cube_prim = stage.GetPrimAtPath(cube_path)
        if cube_prim and cube_prim.IsValid():
            _reset_rigid_body_velocity(cube_prim)
        stage.RemovePrim(joint_prim.GetPath())
        print(f"[Cube] Detached Cube_{cube_index}")
        return True

    print(f"[Cube] ⚠️  Joint not found for Cube_{cube_index}")
    return False


# ------------------------------------------------------------------ #
#  기타 유틸
# ------------------------------------------------------------------ #

def get_cube_color(cube_index):
    color_map = {0: 'red', 1: 'green', 2: 'blue', 3: 'yellow'}
    return color_map.get(cube_index, 'unknown')


def print_cubes_status():
    cubes = get_all_cubes()
    print(f"\n{'='*60}")
    print(f"CUBES STATUS: {len(cubes)} cubes detected")
    print(f"{'='*60}")
    for cube in cubes:
        pos   = cube['position']
        color = get_cube_color(cube['index'])
        print(f"  Cube_{cube['index']} ({color:6s}): "
              f"({pos[0]:5.3f}, {pos[1]:6.3f}, {pos[2]:5.3f})")
    print(f"{'='*60}\n")


def shuffle_cubes(rng=None, keep_out_xy=(0.40, 0.00), max_tries=2000):
    """
    큐브를 테이블 위 무작위 위치/각도로 다시 놓는다 (데모·평가용).
    팔이 닿는 범위 안에서, 스택 위치와 서로 간의 간격을 확보한다.
    """
    from omni.isaac.core.prims import RigidPrim
    rng = rng or np.random.default_rng()
    placed = []
    for i in range(len(get_all_cubes())):
        for _ in range(max_tries):
            xy = np.array([rng.uniform(0.30, 0.60), rng.uniform(-0.30, 0.30)])
            if np.linalg.norm(xy) > 0.60 or np.linalg.norm(xy - keep_out_xy) < 0.14:
                continue
            if all(np.linalg.norm(xy - p) > 0.10 for p in placed):
                break
        else:
            print("[Cube] 빈 자리를 찾지 못해 셔플을 중단")
            return False
        placed.append(xy)
        detach_joint = get_current_stage().GetPrimAtPath(f"/World/GraspJoint_{i}")
        if detach_joint and detach_joint.IsValid():
            get_current_stage().RemovePrim(detach_joint.GetPath())
        yaw   = rng.uniform(-np.pi, np.pi)
        rigid = RigidPrim(prim_path=f"/World/Cube_{i}")
        rigid.set_world_pose(
            position=np.array([xy[0], xy[1], 0.527]),
            orientation=np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]))
        rigid.set_linear_velocity(np.zeros(3))
        rigid.set_angular_velocity(np.zeros(3))
    print(f"[Cube] {len(placed)}개 큐브를 무작위로 재배치")
    return True
