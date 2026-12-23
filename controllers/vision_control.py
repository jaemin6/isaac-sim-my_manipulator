# controllers/vision_control.py
"""
Phase 3: Vision-based Control v17

파이프라인:
  /World/TopCamera (RGB + Depth)
    → YOLO bbox
    → bbox 안의 depth를 월드 좌표로 변환, 큐브 윗면의 중심과 회전각 계산
    → 손가락이 들어갈 자리가 빈 방향으로 손목을 돌려 수직 하강 → 파지
    → 손가락 벌어진 폭으로 파지 성공 판정

시뮬레이터 정답 좌표는 오차 로그(_log_errors)에만 쓰고 제어에는 쓰지 않는다.

[v17]
  - 가상 관절(FixedJoint) 없이 손가락 힘과 마찰만으로 든다
  - 드는 중 손가락 폭으로 놓쳤는지 감시하고, 놓치면 다시 찾아 집는다

[v16]
  - 정답 좌표 대체(gt_fallback) 제거: 못 찾으면 재촬영, 그래도 없으면 실패
  - 회전된 큐브 파지, 놓을 때는 월드 축에 맞춰 반듯하게 정렬
[v15]
  - 카메라 내/외부 파라미터를 USD 카메라 프림에서 직접 읽는다 (축 부호 하드코딩 제거)
  - 경험식 관절각 대신 IK 사용
"""

import cv2
import numpy as np
import time
from ultralytics import YOLO
from pxr import Usd, UsdGeom
import omni.kit.app
import omni.timeline
import omni.replicator.core as rep
from omni.isaac.core.utils.types import ArticulationAction
from omni.isaac.core.utils.stage import get_current_stage

from cube_utils import (
    get_cube_pose,
    get_grasp_center,
)
from franka_ik import (
    FrankaIK, with_fingers, HOME_ARM, FINGER_OPEN, CARRY_SPEED,
)

# ── 상태 ──────────────────────────────────────────────────────────────
STATE_IDLE           = "idle"
STATE_OPEN_GRIPPER   = "open_gripper"
STATE_TRANSIT        = "transit"
STATE_APPROACH       = "approach"
STATE_CLOSE_GRIPPER  = "close_gripper"
STATE_GRASP_FAILED   = "grasp_failed"
STATE_LIFT           = "lift"
STATE_DROPPED        = "dropped"
STATE_PLACE_HOVER    = "place_hover"
STATE_PLACE_DOWN     = "place_down"
STATE_PLACE_SETTLE   = "place_settle"
STATE_OPEN_AFTER     = "open_after"
STATE_RETREAT        = "retreat"
STATE_GO_HOME        = "go_home"

# ── 환경 수치 ─────────────────────────────────────────────────────────
TABLE_TOP_Z    = 0.50
CUBE_SCALE     = 0.05
CUBE_HALF      = 0.025
CUBE_REST_Z    = TABLE_TOP_Z + CUBE_HALF   # 0.525m

# ── 카메라 ────────────────────────────────────────────────────────────
CAM_PRIM_PATH = "/World/TopCamera"   # sim/world.py에서 생성, ROS2와 공용
TARGET_MARKER_PATH = "/World/TargetMarker"
CAM_RES_W     = 1024
CAM_RES_H     = 768

# ── YOLO ──────────────────────────────────────────────────────────────
YOLO_MODEL_PATH = "/home/jemini/isaac-sim/standalone_examples/my_manipulator/yolo/runs/cubes_v1/weights/best.pt"
COLOR_ORDER     = ['red', 'green', 'blue', 'yellow']

# ── 감지 검증 ─────────────────────────────────────────────────────────
TOP_FACE_BAND  = 0.008           # 최고점에서 이 두께 안의 픽셀을 윗면으로 본다
FACE_SIZE      = (0.040, 0.060)  # 윗면으로 인정할 변 길이 (실제 0.05m)
SAME_CUBE_DIST = 0.03            # 이보다 가까운 두 감지는 같은 큐브로 본다
DETECT_SHOTS   = 3               # 못 찾았을 때 최대 촬영 횟수
TOP_Z_TOL      = 0.012
CHECK_RADIUS   = 0.015           # 놓은 뒤 확인할 점의 거리 → 약 10mm 넘게 밀리면 실패

# ── 동작 ──────────────────────────────────────────────────────────────
FINGER_SQUEEZE       = 0.0             # 끝까지 닫으라고 명령 → 큐브에 막혀 쥐는 힘이 된다
GRASP_WIDTH          = (0.040, 0.060)  # 큐브를 쥐었을 때 두 손가락 사이 폭
# 큐브 옆에서 손가락이 차지하는 영역 (그리퍼 중심 기준, 여닫는 축 / 직교 축)
FINGER_ZONE_ALONG    = (0.035, 0.070)
FINGER_ZONE_ACROSS   = 0.015
PLACE_CLEARANCE      = 0.002
MAX_RETRY            = 3
GRIPPER_FRAMES       = 40
PLACE_SETTLE_FRAMES  = 30
SETTLE_TOL_RAD       = 0.005
SETTLE_MAX_FRAMES    = 90
POINTCLOUD_EVERY     = 30


def square_yaw(a):
    """정사각형은 90도마다 같으므로 [-45, 45)도로 접는다."""
    return float((a + np.pi / 4) % (np.pi / 2) - np.pi / 4)


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def top_pixel_size(depth, fx):
    """해당 거리에서 픽셀 하나의 실제 크기 (m)"""
    return depth / fx


# ====================================================================== #
#  VisionController
# ====================================================================== #

class VisionController:
    def __init__(self, franka, world, ros2_bridge=None):
        self.franka      = franka
        self.world       = world
        self.ros2_bridge = ros2_bridge or {'enabled': False}
        self.controller  = franka.get_articulation_controller()
        self.app         = omni.kit.app.get_app()
        self.timeline    = omni.timeline.get_timeline_interface()
        self.ik          = FrankaIK(franka)

        self.state              = STATE_IDLE
        self.step_count         = 0
        self.start_time         = None
        self.current_cube_index = None
        self.cube_attached      = False   # 큐브를 쥐고 있는 중
        self.dropped            = False   # 직전 place에서 놓쳤는지
        self.abort_requested    = False
        self._retry_count       = 0
        self._traj              = None
        self._cube_offset       = np.zeros(3)   # 그리퍼 좌표계에서 본 큐브 위치
        self._grasp_target      = None
        self._grasp_yaw         = 0.0
        self._keep_out          = None
        self._place_goal        = None
        self.last_place_ok      = False
        self._external_command  = None
        self._external_target   = None

        self.performance = {
            'grasp_times':      [],
            'place_times':      [],
            'detection_errors': [],
            'yaw_errors':       [],
            'missed_shots':     0,
            'drops':            0,
        }

        self.yolo_model  = YOLO(YOLO_MODEL_PATH)
        self.rgb_annot   = None
        self.depth_annot = None
        self._load_camera_params()

        self._ros2_pub       = {}
        self._ros2_sub       = {}
        self._ros2_node      = None
        self._pc_frame_count = 0
        self._init_ros2_comms()

        print("[VisionController v17]")
        print(f"  Camera: fx={self.fx:.1f}, fy={self.fy:.1f}, pos={self._cam_pos.round(3)}")
        print(f"  ROS2 = {'✅' if self.ros2_bridge.get('enabled') else '⚠️'}")

    # ------------------------------------------------------------------ #
    #  ROS2 초기화
    # ------------------------------------------------------------------ #

    def _init_ros2_comms(self):
        if not self.ros2_bridge.get('enabled'):
            print("[ROS2] Bridge 비활성화 → ROS2 통신 스킵")
            return
        try:
            import rclpy
            from geometry_msgs.msg import PoseArray, Pose, PoseStamped
            from std_msgs.msg import String
            from sensor_msgs.msg import PointCloud2

            self._ros2_node = rclpy.create_node('isaac_vision_controller')
            self._ros2_pub['cube_detections'] = self._ros2_node.create_publisher(
                PoseArray, '/isaac/cube_detections', 10)
            self._ros2_pub['stack_status'] = self._ros2_node.create_publisher(
                String, '/isaac/stack_status', 10)
            self._ros2_pub['ee_pose'] = self._ros2_node.create_publisher(
                PoseStamped, '/isaac/ee_pose', 10)
            self._ros2_pub['pointcloud'] = self._ros2_node.create_publisher(
                PointCloud2, '/isaac/pointcloud', 1)
            self._ros2_sub['stack_command'] = self._ros2_node.create_subscription(
                String, '/stack_command', self._on_stack_command, 10)
            self._ros2_sub['target_pose'] = self._ros2_node.create_subscription(
                Pose, '/target_pose', self._on_target_pose, 10)
            print("[ROS2] ✅ Initialized")
            print("  Pub: /isaac/{cube_detections, stack_status, ee_pose, pointcloud}")
            print("  Sub: /stack_command, /target_pose")
        except Exception as e:
            print(f"[ROS2] 초기화 실패: {e}")
            self.ros2_bridge['enabled'] = False

    def _on_stack_command(self, msg):
        cmd = msg.data.strip().lower()
        print(f"[ROS2] ← /stack_command: '{cmd}'")
        self._external_command = cmd

    def _on_target_pose(self, msg):
        pos = np.array([msg.position.x, msg.position.y, msg.position.z])
        print(f"[ROS2] ← /target_pose: {pos.round(3)}")
        self._external_target = pos

    def _publish_cube_detections(self, detected):
        """항상 4칸(색 순서)으로 퍼블리시. 못 본 큐브는 NaN으로 채운다."""
        if not self.ros2_bridge.get('enabled'):
            return
        try:
            from geometry_msgs.msg import PoseArray, Pose
            by_index = {c['index']: c for c in detected}
            msg = PoseArray()
            msg.header.frame_id = "world"
            for i in range(len(COLOR_ORDER)):
                pose = Pose()
                if i in by_index:
                    p, yaw = by_index[i]['position'], by_index[i]['yaw']
                    pose.orientation.z = float(np.sin(yaw / 2))
                    pose.orientation.w = float(np.cos(yaw / 2))
                else:
                    p = (np.nan, np.nan, np.nan)
                pose.position.x, pose.position.y, pose.position.z = map(float, p)
                msg.poses.append(pose)
            self._ros2_pub['cube_detections'].publish(msg)
        except Exception as e:
            print(f"[ROS2] cube_detections 오류: {e}")

    def _publish_stack_status(self, status_str):
        if not self.ros2_bridge.get('enabled'):
            return
        try:
            from std_msgs.msg import String
            msg = String()
            msg.data = status_str
            self._ros2_pub['stack_status'].publish(msg)
            print(f"[ROS2] → /stack_status: '{status_str}'")
        except Exception as e:
            print(f"[ROS2] stack_status 오류: {e}")

    def _publish_ee_pose(self):
        if not self.ros2_bridge.get('enabled'):
            return
        try:
            from geometry_msgs.msg import PoseStamped
            ee_pos = get_grasp_center()
            _, ee_ori = self.franka.end_effector.get_world_pose()  # (w, x, y, z)
            if ee_pos is None:
                return
            msg = PoseStamped()
            msg.header.frame_id = "world"
            msg.pose.position.x = float(ee_pos[0])
            msg.pose.position.y = float(ee_pos[1])
            msg.pose.position.z = float(ee_pos[2])
            msg.pose.orientation.w = float(ee_ori[0])
            msg.pose.orientation.x = float(ee_ori[1])
            msg.pose.orientation.y = float(ee_ori[2])
            msg.pose.orientation.z = float(ee_ori[3])
            self._ros2_pub['ee_pose'].publish(msg)
        except Exception as e:
            print(f"[ROS2] ee_pose 오류: {e}")

    def _publish_pointcloud(self, rgb, depth):
        if not self.ros2_bridge.get('enabled'):
            return
        if rgb is None or depth is None:
            return
        try:
            import sensor_msgs.msg as sensor_msgs
            h, w = depth.shape[:2]
            step = 4
            us = np.arange(0, w, step)
            vs = np.arange(0, h, step)
            uu, vv = np.meshgrid(us, vs)
            uu = uu.flatten().astype(np.int32)
            vv = vv.flatten().astype(np.int32)
            dd = depth[vv, uu]
            valid = (dd > 0.3) & (dd < 2.5)
            uu, vv, dd = uu[valid], vv[valid], dd[valid]
            if len(uu) == 0:
                return
            pts_world = self._pixels_to_world(uu, vv, dd)
            mask      = pts_world[:, 2] > 0.48
            pts_world = pts_world[mask]
            uu_f      = uu[mask]
            vv_f      = vv[mask]
            if len(pts_world) == 0:
                return
            rgb_s = rgb[vv_f, uu_f]
            cloud = sensor_msgs.PointCloud2()
            cloud.header.frame_id = "world"
            cloud.height = 1
            cloud.width  = len(pts_world)
            cloud.fields = [
                sensor_msgs.PointField(name='x', offset=0,  datatype=sensor_msgs.PointField.FLOAT32, count=1),
                sensor_msgs.PointField(name='y', offset=4,  datatype=sensor_msgs.PointField.FLOAT32, count=1),
                sensor_msgs.PointField(name='z', offset=8,  datatype=sensor_msgs.PointField.FLOAT32, count=1),
                sensor_msgs.PointField(name='rgb', offset=12, datatype=sensor_msgs.PointField.FLOAT32, count=1),
            ]
            cloud.is_bigendian = False
            cloud.point_step   = 16
            cloud.row_step     = 16 * len(pts_world)
            cloud.is_dense     = True
            c   = rgb_s.astype(np.uint32)
            buf = np.empty((len(pts_world), 4), dtype=np.float32)
            buf[:, :3] = pts_world
            buf[:, 3]  = ((c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]).view(np.float32)
            cloud.data = buf.tobytes()
            self._ros2_pub['pointcloud'].publish(cloud)
        except Exception as e:
            print(f"[ROS2] pointcloud 오류: {e}")

    def _spin_ros2(self):
        if not self.ros2_bridge.get('enabled') or self._ros2_node is None:
            return
        try:
            import rclpy
            rclpy.spin_once(self._ros2_node, timeout_sec=0)
        except Exception:
            pass

    # ------------------------------------------------------------------ #
    #  카메라
    # ------------------------------------------------------------------ #

    def _load_camera_params(self):
        """USD 카메라 프림에서 내부/외부 파라미터를 읽는다."""
        prim = get_current_stage().GetPrimAtPath(CAM_PRIM_PATH)
        cam  = UsdGeom.Camera(prim)
        focal = cam.GetFocalLengthAttr().Get()
        self.fx = focal / cam.GetHorizontalApertureAttr().Get() * CAM_RES_W
        self.fy = self.fx            # 렌더러는 정사각 픽셀
        self.cx = CAM_RES_W / 2.0
        self.cy = CAM_RES_H / 2.0

        # Gf 행렬은 row-vector 규약이라 전치해서 사용
        m = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()))
        self._cam_pos = m[3, :3]
        self._cam_rot = m[:3, :3].T

    def _pixels_to_world(self, u, v, depth):
        """픽셀 + distance_to_image_plane → 월드 좌표 (N, 3)"""
        x = (np.asarray(u) + 0.5 - self.cx) * depth / self.fx
        y = (np.asarray(v) + 0.5 - self.cy) * depth / self.fy
        # USD 카메라: +X 오른쪽, +Y 위, -Z 정면 (이미지 v는 아래로 증가)
        pts_cam = np.stack([x, -y, -np.asarray(depth)], axis=-1)
        return pts_cam @ self._cam_rot.T + self._cam_pos

    def _ensure_camera_ready(self):
        if self.rgb_annot is not None:
            return
        rp = rep.create.render_product(CAM_PRIM_PATH, (CAM_RES_W, CAM_RES_H))
        self.rgb_annot   = rep.AnnotatorRegistry.get_annotator("rgb")
        self.depth_annot = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        self.rgb_annot.attach([rp])
        self.depth_annot.attach([rp])
        for _ in range(15):          # 렌더러 워밍업
            self.world.step(render=True)

    def _read_annotators(self):
        rgb   = np.asarray(self.rgb_annot.get_data())
        depth = np.asarray(self.depth_annot.get_data(), dtype=np.float32)
        if rgb.ndim != 3 or depth.ndim != 2:
            return None, None
        return rgb[:, :, :3], depth

    def _get_frames(self):
        self._ensure_camera_ready()
        if not self.timeline.is_playing():
            self.timeline.play()
        # 목표 표시 구슬이 스택 위에 떠 있으면 큐브 높이로 잘못 재므로 촬영 중 숨긴다
        marker = get_current_stage().GetPrimAtPath(TARGET_MARKER_PATH)
        marker = UsdGeom.Imageable(marker) if marker.IsValid() else None
        if marker:
            marker.MakeInvisible()
        for _ in range(5):
            self.world.step(render=True)
        frames = self._read_annotators()
        if marker:
            marker.MakeVisible()
        return frames

    def _publish_pointcloud_periodic(self):
        """RViz2용 포인트클라우드를 일정 주기로 퍼블리시"""
        if not self.ros2_bridge.get('enabled'):
            return
        self._pc_frame_count += 1
        if self._pc_frame_count >= POINTCLOUD_EVERY:
            self._pc_frame_count = 0
            self._ensure_camera_ready()
            self._publish_pointcloud(*self._read_annotators())

    # ------------------------------------------------------------------ #
    #  큐브 감지
    # ------------------------------------------------------------------ #

    def _locate_cube(self, box_xyxy, depth):
        """
        bbox 안에서 큐브 윗면을 찾아 (큐브 중심 월드 좌표, yaw)를 반환.
        yaw는 정사각형이라 [-45, 45)도 범위. 큐브가 아닌 영역이면 None.
        """
        x1, y1, x2, y2 = box_xyxy
        x1, y1 = max(int(x1) - 3, 0), max(int(y1) - 3, 0)
        x2, y2 = min(int(x2) + 4, CAM_RES_W), min(int(y2) + 4, CAM_RES_H)
        vv, uu = np.mgrid[y1:y2, x1:x2]
        dd     = depth[y1:y2, x1:x2]
        valid  = np.isfinite(dd) & (dd > 0)
        if not valid.any():
            return None
        pts   = self._pixels_to_world(uu, vv, np.where(valid, dd, 100.0))
        top_z = np.percentile(pts[valid][:, 2], 95)

        # 윗면 높이는 테이블 위 n층(1~4)이어야 한다
        layer = round((top_z - TABLE_TOP_Z) / CUBE_SCALE)
        if not 1 <= layer <= 4:
            return None
        if abs(top_z - (TABLE_TOP_Z + layer * CUBE_SCALE)) > TOP_Z_TOL:
            return None

        # 옆 큐브의 일부가 bbox에 들어와도 가장 큰 덩어리만 사용
        mask = (np.abs(pts[:, :, 2] - top_z) < TOP_FACE_BAND).astype(np.uint8)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=4)
        if n < 2:
            return None
        face = pts[labels == 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])]

        # mm 단위로 변환해 최소 외접 사각형을 구한다
        (cx, cy), size, angle = cv2.minAreaRect((face[:, :2] * 1000).astype(np.float32))
        side = np.array(size) / 1000 + top_pixel_size(self._cam_pos[2] - top_z, self.fx)
        if side.min() < FACE_SIZE[0] or side.max() > FACE_SIZE[1]:
            return None
        return np.array([cx / 1000, cy / 1000, top_z - CUBE_HALF]), square_yaw(np.radians(angle))

    def _finger_zone_blocked(self, pos, yaw, depth):
        """yaw로 잡을 때 손가락이 내려갈 자리에 다른 물체가 있는지 depth로 확인"""
        # 주변만 잘라서 계산
        h, w  = depth.shape
        rel   = self._cam_rot.T @ (pos - self._cam_pos)
        u0    = self.cx + self.fx * rel[0] / -rel[2]
        v0    = self.cy - self.fy * rel[1] / -rel[2]
        vv, uu = np.mgrid[max(int(v0) - 80, 0):min(int(v0) + 80, h),
                          max(int(u0) - 80, 0):min(int(u0) + 80, w)]
        dd    = depth[vv, uu]
        valid = np.isfinite(dd) & (dd > 0)
        d     = self._pixels_to_world(uu[valid], vv[valid], dd[valid]) - pos
        along  = np.abs(-np.sin(yaw) * d[:, 0] + np.cos(yaw) * d[:, 1])
        across = np.abs(np.cos(yaw) * d[:, 0] + np.sin(yaw) * d[:, 1])
        hit = ((along > FINGER_ZONE_ALONG[0]) & (along < FINGER_ZONE_ALONG[1])
               & (across < FINGER_ZONE_ACROSS) & (d[:, 2] > -CUBE_HALF + 0.015))
        return np.count_nonzero(hit) > 5

    def detect_cubes_from_camera(self, exclude_cubes=None):
        """카메라만으로 큐브를 찾는다. 못 찾은 큐브는 결과에 없다."""
        rgb, depth = self._get_frames()
        candidates = []
        if rgb is not None:
            results = self.yolo_model(rgb[:, :, ::-1], conf=0.25, iou=0.3, verbose=False)
            for box in (b for r in results for b in r.boxes):
                cls_id = int(box.cls)
                xyxy   = box.xyxy[0].tolist()
                found  = self._locate_cube(xyxy, depth) if cls_id < len(COLOR_ORDER) else None
                if found is not None:
                    candidates.append({
                        'color': COLOR_ORDER[cls_id], 'index': cls_id,
                        'position': found[0], 'yaw': found[1], 'conf': float(box.conf),
                        'pixel_pos': (int((xyxy[0] + xyxy[2]) / 2),
                                      int((xyxy[1] + xyxy[3]) / 2)),
                    })

        # 신뢰도 순으로 색 하나에 큐브 하나, 큐브 하나에 색 하나만 배정
        detected = []
        for c in sorted(candidates, key=lambda c: -c['conf']):
            if all(c['index'] != d['index'] and
                   np.linalg.norm(c['position'] - d['position']) > SAME_CUBE_DIST
                   for d in detected):
                c['blocked'] = [y for y in (c['yaw'], c['yaw'] + np.pi / 2)
                                if self._finger_zone_blocked(c['position'], y, depth)]
                detected.append(c)
        detected.sort(key=lambda c: c['index'])

        print(f"[Vision] 감지 {len(detected)}/{len(COLOR_ORDER)}개")
        self._log_errors(detected)
        self._publish_cube_detections(detected)

        def allowed(c):
            if c['index'] in (exclude_cubes or ()):
                return False
            # 이미 쌓은 탑은 다른 색으로 오인되더라도 건드리지 않는다
            return (self._keep_out is None or
                    np.linalg.norm(c['position'][:2] - self._keep_out) > 0.06)
        return [c for c in detected if allowed(c)]

    def _verify_placed(self):
        """놓은 자리의 높이를 depth로 재서 큐브가 실제로 그 층에 있는지 확인"""
        return self._check_top(self._place_goal[:2], self._place_goal[2] + CUBE_HALF)

    def stack_intact(self, xy, layers):
        """xy에 쌓은 탑이 layers층 높이 그대로인지 확인"""
        return self._check_top(xy, TABLE_TOP_Z + layers * CUBE_SCALE)

    def _check_top(self, xy, top_z):
        """
        xy 주변 네 점의 높이가 모두 top_z인지 확인.
        큐브 중심에서 CHECK_RADIUS만큼 떨어진 점을 재므로 옆으로 밀린 것도 걸러진다.
        """
        _, depth = self._get_frames()
        if depth is None:
            return False
        r, heights = CHECK_RADIUS, []
        for dx, dy in ((r, r), (r, -r), (-r, r), (-r, -r)):
            rel = self._cam_rot.T @ (np.array([xy[0] + dx, xy[1] + dy, top_z]) - self._cam_pos)
            u   = int(self.cx + self.fx * rel[0] / -rel[2])
            v   = int(self.cy - self.fy * rel[1] / -rel[2])
            if not (1 <= u < CAM_RES_W - 1 and 1 <= v < CAM_RES_H - 1):
                print("[Vision] 확인할 위치가 카메라 밖")
                return False
            heights.append(self._cam_pos[2] - float(np.median(depth[v-1:v+2, u-1:u+2])))
        ok = all(abs(h - top_z) < TOP_Z_TOL for h in heights)
        print(f"[Vision] 높이 확인: 측정 {min(heights):.3f}~{max(heights):.3f}m / "
              f"기대 {top_z:.3f}m {'✅' if ok else '❌'}")
        return ok

    def _log_errors(self, detected):
        """[평가 전용] 시뮬레이터 정답과 비교해 오차를 출력한다. 제어에는 쓰지 않는다."""
        for c in detected:
            p, err = c['position'], ""
            pose = get_cube_pose(c['index'])
            if pose is not None:
                c['detection_error'] = float(np.linalg.norm(p - pose[0]))
                c['yaw_error'] = abs(square_yaw(c['yaw'] - pose[1]))
                err = (f" | 오차 {c['detection_error']*1000:.1f}mm"
                       f" {np.degrees(c['yaw_error']):.1f}°")
            print(f"  {c['color']} (Cube_{c['index']}): Pixel={c['pixel_pos']} | "
                  f"Pos=({p[0]:.3f},{p[1]:.3f},{p[2]:.3f}) "
                  f"yaw={np.degrees(c['yaw']):.0f}° conf={c['conf']:.2f}{err}")

    def calibrate_homography(self):
        """
        [평가 전용] 좌표 변환 점검. 카메라 파라미터는 USD에서 정확히 읽으므로 보정할
        값은 없고, 비전 좌표와 정답 좌표의 오차만 확인한다.
        """
        print("\n[Calibration] 비전 좌표 점검")
        self._load_camera_params()
        cubes = self.detect_cubes_from_camera()
        ok = bool(cubes) and max(c.get('detection_error', 0.0) for c in cubes) < 0.01
        self._publish_stack_status("calibrated" if ok else "calibration_failed")
        return ok

    # ------------------------------------------------------------------ #
    #  관절 제어 보조
    # ------------------------------------------------------------------ #

    def _arm_joints(self):
        return np.asarray(self.franka.get_joint_positions(), dtype=float)[:7]

    def _finger_width(self):
        return float(np.sum(self.franka.get_joint_positions()[7:9]))

    def _holding(self):
        """손가락이 큐브 폭만큼 벌어진 채 막혀 있으면 쥐고 있는 것"""
        return GRASP_WIDTH[0] < self._finger_width() < GRASP_WIDTH[1]

    def _command(self, q_arm, finger):
        self.controller.apply_action(ArticulationAction(with_fingers(q_arm, finger)))

    def _follow(self, finger):
        """현재 궤적을 한 스텝 진행. 끝점에 실제로 도달하면 True."""
        i = min(self.step_count, len(self._traj) - 1)
        self._command(self._traj[i], finger)
        self.step_count += 1
        extra = self.step_count - len(self._traj)
        if extra < 0:
            return False
        err = np.max(np.abs(self._arm_joints() - self._traj[-1]))
        return err < SETTLE_TOL_RAD or extra >= SETTLE_MAX_FRAMES

    def _enter(self, state, traj=None):
        self.state      = state
        self.step_count = 0
        if traj is not None:
            self._traj = traj

    def _move_home(self, finger=FINGER_OPEN):
        """팔을 카메라 시야 밖으로 뺀다 (감지 직전 호출)."""
        if np.max(np.abs(self._arm_joints() - HOME_ARM)) < 0.05:
            return
        self._traj, self.step_count = self.ik.plan_home(self._arm_joints()), 0
        while not self._follow(finger):
            self.world.step(render=True)

    # ------------------------------------------------------------------ #
    #  외부 명령
    # ------------------------------------------------------------------ #

    def process_external_commands(self):
        """
        stop/reset/calibrate/status를 처리한다.
        'start'와 /target_pose는 UnifiedController가 take_*()로 가져간다.
        """
        self._spin_ros2()
        cmd = self._external_command
        if cmd is None or cmd == "start":
            return
        self._external_command = None
        if cmd in ("stop", "reset"):
            self.abort_requested = True
            if cmd == "reset":
                self._release_cube()
            # 현재 자세에서 정지. 큐브를 들고 있지 않으면 손가락을 연다
            self._command(self._arm_joints(),
                          FINGER_SQUEEZE if self.cube_attached else FINGER_OPEN)
            self._enter(STATE_IDLE)
            self._publish_stack_status("stopped" if cmd == "stop" else "reset")
        elif cmd == "calibrate":
            if self.state == STATE_IDLE and not self.cube_attached:
                self._move_home()
                self.calibrate_homography()
        elif cmd == "status":
            self._publish_stack_status(
                f"state={self.state}|attached={self.cube_attached}|cube={self.current_cube_index}")
        else:
            print(f"[ROS2] 알 수 없는 명령: '{cmd}'")

    def take_start_command(self):
        if self._external_command != "start":
            return False
        self._external_command = None
        return True

    def take_external_target(self):
        target, self._external_target = self._external_target, None
        return target

    def _release_cube(self, keep_index=False):
        self.cube_attached = False
        if not keep_index:
            self.current_cube_index = None

    def _report_drop(self):
        self.performance['drops'] += 1
        print(f"[Vision] ⚠️ {self.state} 중 큐브를 놓침 "
              f"(손가락 폭 {self._finger_width()*1000:.0f}mm)")

    # ------------------------------------------------------------------ #
    #  Grasp / Place
    # ------------------------------------------------------------------ #

    def auto_grasp(self, cube_index=None, exclude_cubes=None, keep_out=None):
        """
        exclude_cubes: 대상에서 뺄 큐브 인덱스
        keep_out     : 이 XY 근처의 큐브는 집지 않는다 (이미 쌓은 탑)
        """
        if self.state != STATE_IDLE or self.cube_attached:
            print("[Vision] 이미 동작 중이거나 큐브를 들고 있음")
            return False
        print("\n[Phase 3: Vision] Starting grasp...")
        self._retry_count = 0
        self._keep_out    = None if keep_out is None else np.asarray(keep_out, dtype=float)
        self.start_time   = time.time()
        return self._start_grasp(cube_index, exclude_cubes)

    def _start_grasp(self, cube_index=None, exclude_cubes=None):
        """감지 → IK 경로 계산 → 동작 시작"""
        self._move_home()
        for shot in range(DETECT_SHOTS):
            cubes = self.detect_cubes_from_camera(exclude_cubes=exclude_cubes)
            if cube_index is not None:
                cubes = [c for c in cubes if c['index'] == cube_index]
            if cubes:
                break
            self.performance['missed_shots'] += 1
            print(f"[Vision] 대상 큐브가 안 보임 (촬영 {shot + 1}/{DETECT_SHOTS})")
        if not cubes:
            print("[Vision] ❌ 대상 큐브 없음")
            return False

        # 손가락 자리가 비어 있는 큐브부터, 앞의 것이 불가능하면 다음 것으로
        cubes.sort(key=lambda c: len(c['blocked']))
        plan = None
        for target in cubes:
            pos  = target['position']
            yaws = self.ik.rank_square_yaws(pos, target['yaw'])
            free = [y for y in yaws if not any(
                abs(np.sin(y - b)) < 1e-3 for b in target['blocked'])]
            plan = self.ik.plan_reach(self._arm_joints(), pos, free) if free else None
            if plan is not None:
                break
            reason = "도달 불가" if free or not yaws else "양쪽 모두 손가락 자리 없음"
            print(f"[Vision] {target['color']} 건너뜀: {reason}")
        if plan is None:
            print("[Vision] ❌ 집을 수 있는 큐브 없음")
            return False

        self.current_cube_index = target['index']
        self._transit, self._down_path, self._grasp_yaw = plan
        self._grasp_target = pos
        if 'detection_error' in target:
            self.performance['detection_errors'].append(target['detection_error'])
            self.performance['yaw_errors'].append(target['yaw_error'])
        print(f"[Vision] Target: {target['color']} (Cube_{target['index']}) {pos.round(3)} "
              f"큐브 yaw={np.degrees(target['yaw']):.0f}° "
              f"그리퍼 yaw={np.degrees(self._grasp_yaw):.0f}°")

        self._publish_stack_status(f"grasping_cube_{self.current_cube_index}")
        self._enter(STATE_OPEN_GRIPPER)
        return True

    def place(self, target_pos, stack_index=0):
        if not self.cube_attached or self.state != STATE_IDLE:
            print("[Vision] 놓을 큐브가 없거나 동작 중")
            return False
        self.dropped = False
        if not self._holding():
            self._report_drop()
            self.dropped = True
            self._release_cube()
            return False
        print("\n[Vision] Starting place...")
        target_z = TABLE_TOP_Z + CUBE_SCALE * (stack_index + 0.5) + PLACE_CLEARANCE
        cube_goal = np.array([target_pos[0], target_pos[1], target_z])
        # 그리퍼 yaw를 90도 단위로 놓으면 큐브도 월드 축에 맞춰진다.
        # 파지 때 생긴 그리퍼-큐브 오프셋도 보정한다.
        plan = None
        for yaw in self.ik.rank_square_yaws(cube_goal, 0.0):
            goal = cube_goal - rot_z(yaw) @ self._cube_offset
            plan = self.ik.plan_reach(self._arm_joints(), goal, [yaw], down_steps=150,
                                      max_speed=CARRY_SPEED)
            if plan is not None:
                break
        if plan is None:
            print(f"[Vision] ❌ IK 해 없음: {cube_goal.round(3)}")
            return False
        print(f"[Vision] Stack={stack_index} | 목표={cube_goal.round(3)}")

        transit, self._down_path, _ = plan
        self._place_goal   = cube_goal
        self.last_place_ok = False
        self._publish_stack_status(f"placing_layer_{stack_index}")
        self.start_time = time.time()
        self._enter(STATE_PLACE_HOVER, transit)
        return True

    def is_busy(self):
        return self.state != STATE_IDLE

    def _on_grasp_failed(self):
        self._retry_count += 1
        cube = self.current_cube_index
        print(f"[Vision] ❌ 파지 실패 (시도 {self._retry_count}/{MAX_RETRY})")
        if self._retry_count < MAX_RETRY and self._start_grasp(cube_index=cube):
            return
        self.current_cube_index = None
        self._publish_stack_status("grasp_failed")
        self._enter(STATE_IDLE)

    # ------------------------------------------------------------------ #
    #  상태머신
    # ------------------------------------------------------------------ #

    def update(self):
        self.process_external_commands()
        self._publish_ee_pose()
        self._publish_pointcloud_periodic()

        if self.state == STATE_IDLE:
            return

        if self.state == STATE_OPEN_GRIPPER:
            self._command(self._transit[0], FINGER_OPEN)
            self.step_count += 1
            if self.step_count >= GRIPPER_FRAMES:
                self._enter(STATE_TRANSIT, self._transit)

        elif self.state == STATE_TRANSIT:
            if self._follow(FINGER_OPEN):
                self._enter(STATE_APPROACH, self._down_path)

        elif self.state == STATE_APPROACH:
            if self._follow(FINGER_OPEN):
                self._enter(STATE_CLOSE_GRIPPER)

        elif self.state == STATE_CLOSE_GRIPPER:
            self._command(self._down_path[-1], FINGER_SQUEEZE)
            self.step_count += 1
            if self.step_count >= GRIPPER_FRAMES:
                if not self._holding():
                    print(f"[Vision] 손가락 폭 {self._finger_width()*1000:.0f}mm → 큐브를 쥐지 못함")
                    self._enter(STATE_GRASP_FAILED, self._down_path[::-1])
                    return
                self.cube_attached = True
                # 여닫는 축으로는 손가락이 큐브를 중앙에 맞추므로 0
                offset = rot_z(self._grasp_yaw).T @ (self._grasp_target - get_grasp_center())
                self._cube_offset = np.array([offset[0], 0.0, offset[2]])
                self._enter(STATE_LIFT, self._down_path[::-1])

        elif self.state == STATE_GRASP_FAILED:
            # 주변 큐브를 쓸지 않도록 손가락을 열고 수직으로 빠진 뒤 재시도
            if self._follow(FINGER_OPEN):
                self._on_grasp_failed()

        elif self.state == STATE_LIFT:
            if not self._holding():
                # 남은 상승 경로를 마저 올라간 뒤 다시 찾아 집는다
                self._report_drop()
                self._release_cube(keep_index=True)
                self._enter(STATE_GRASP_FAILED, self._traj[self.step_count:]
                            if self.step_count < len(self._traj) else self._traj[-1:])
            elif self._follow(FINGER_SQUEEZE):
                elapsed = time.time() - self.start_time
                self.performance['grasp_times'].append(elapsed)
                print(f"[Phase 3] ✓ Grasp Complete! ({elapsed:.2f}s)")
                self._enter(STATE_IDLE)

        elif self.state in (STATE_PLACE_HOVER, STATE_PLACE_DOWN) and not self._holding():
            # 내려가던 중이면 온 길로 올라가고, 이동 중이면 그 자리에서 바로 복귀
            self._report_drop()
            self.dropped = True
            back = (self._traj[:self.step_count + 1][::-1]
                    if self.state == STATE_PLACE_DOWN else self._arm_joints()[None])
            self._release_cube()
            self._enter(STATE_DROPPED, back)

        elif self.state == STATE_DROPPED:
            if self._follow(FINGER_OPEN):
                self._enter(STATE_GO_HOME, self.ik.plan_home(self._arm_joints()))

        elif self.state == STATE_PLACE_HOVER:
            if self._follow(FINGER_SQUEEZE):
                self._enter(STATE_PLACE_DOWN, self._down_path)

        elif self.state == STATE_PLACE_DOWN:
            if self._follow(FINGER_SQUEEZE):
                self._enter(STATE_PLACE_SETTLE)

        elif self.state == STATE_PLACE_SETTLE:
            self.step_count += 1
            if self.step_count >= PLACE_SETTLE_FRAMES:
                self._release_cube()
                self._enter(STATE_OPEN_AFTER)

        elif self.state == STATE_OPEN_AFTER:
            self._command(self._down_path[-1], FINGER_OPEN)
            self.step_count += 1
            if self.step_count >= GRIPPER_FRAMES:
                self._enter(STATE_RETREAT, self._down_path[::-1])

        elif self.state == STATE_RETREAT:
            if self._follow(FINGER_OPEN):
                self._enter(STATE_GO_HOME, self.ik.plan_home(self._arm_joints()))

        elif self.state == STATE_GO_HOME:
            if self._follow(FINGER_OPEN):
                if self.dropped:
                    self._publish_stack_status("dropped")
                    self._enter(STATE_IDLE)
                    return
                elapsed = time.time() - self.start_time
                self.performance['place_times'].append(elapsed)
                print(f"[Phase 3] ✓ Place complete ({elapsed:.2f}s)")
                self.last_place_ok = self._verify_placed()
                self._publish_stack_status("idle" if self.last_place_ok else "place_failed")
                self._enter(STATE_IDLE)

    # ------------------------------------------------------------------ #
    #  성능 / 종료
    # ------------------------------------------------------------------ #

    def get_performance_summary(self):
        perf = self.performance
        s = {'total_grasps': len(perf['grasp_times']),
             'total_places': len(perf['place_times']),
             'missed_shots': perf['missed_shots'],
             'drops':        perf['drops']}
        if perf['grasp_times']:
            s['avg_grasp_time'] = np.mean(perf['grasp_times'])
            s['std_grasp_time'] = np.std(perf['grasp_times'])
        if perf['place_times']:
            s['avg_place_time'] = np.mean(perf['place_times'])
            s['std_place_time'] = np.std(perf['place_times'])
        if perf['detection_errors']:
            s['avg_detection_error'] = np.mean(perf['detection_errors'])
            s['std_detection_error'] = np.std(perf['detection_errors'])
        return s

    def print_performance(self):
        s = self.get_performance_summary()
        print(f"\n{'='*60}")
        print("PHASE 3: VISION CONTROL - PERFORMANCE")
        print(f"{'='*60}")
        print(f"Total Grasps : {s.get('total_grasps', 0)}")
        print(f"Total Places : {s.get('total_places', 0)}")
        print(f"재촬영       : {s.get('missed_shots', 0)}회")
        print(f"놓침         : {s.get('drops', 0)}회")
        if 'avg_grasp_time' in s:
            print(f"Grasp Time   : {s['avg_grasp_time']:.2f}s ± {s['std_grasp_time']:.2f}s")
        if 'avg_place_time' in s:
            print(f"Place Time   : {s['avg_place_time']:.2f}s ± {s['std_place_time']:.2f}s")
        if 'avg_detection_error' in s:
            print(f"Vision Error : {s['avg_detection_error']*1000:.2f}mm ± {s['std_detection_error']*1000:.2f}mm")
        if self.performance['yaw_errors']:
            print(f"Yaw Error    : {np.degrees(np.mean(self.performance['yaw_errors'])):.2f}°")
        print(f"Camera fx/fy : {self.fx:.1f} / {self.fy:.1f}")
        print(f"{'='*60}\n")

    def shutdown(self):
        if self._ros2_node is not None:
            try:
                self._ros2_node.destroy_node()
                print("[ROS2] Node destroyed")
            except Exception:
                pass
