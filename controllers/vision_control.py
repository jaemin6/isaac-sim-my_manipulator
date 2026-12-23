# controllers/vision_control.py
"""
Phase 3: Vision-based Control v15

파이프라인:
  /World/TopCamera (RGB + Depth)
    → YOLO bbox
    → bbox 안의 depth를 월드 좌표로 변환, 큐브 윗면 중심 계산
    → Lula IK로 그리퍼 중심을 큐브 중심에 정렬 → 수직 하강 → 파지

[v15]
  - 카메라 내/외부 파라미터를 USD 카메라 프림에서 직접 읽는다 (축 부호 하드코딩 제거)
  - 경험식 관절각 대신 IK 사용
  - attach는 cube_utils.attach_cube_to_ee() 하나로 통일
"""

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
    attach_cube_to_ee,
    detach_cube,
    get_cube_position,
    get_grasp_center,
)
from franka_ik import (
    FrankaIK, with_fingers, HOME_ARM, FINGER_OPEN, FINGER_CLOSED,
)

# ── 상태 ──────────────────────────────────────────────────────────────
STATE_IDLE           = "idle"
STATE_OPEN_GRIPPER   = "open_gripper"
STATE_TRANSIT        = "transit"
STATE_APPROACH       = "approach"
STATE_CLOSE_GRIPPER  = "close_gripper"
STATE_LIFT           = "lift"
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
CAM_RES_W     = 1024
CAM_RES_H     = 768

# ── YOLO ──────────────────────────────────────────────────────────────
YOLO_MODEL_PATH = "/home/jemini/isaac-sim/standalone_examples/my_manipulator/yolo/runs/cubes_v1/weights/best.pt"
COLOR_ORDER     = ['red', 'green', 'blue', 'yellow']

# ── 감지 검증 ─────────────────────────────────────────────────────────
TOP_FACE_BAND  = 0.008           # 최고점에서 이 두께 안의 픽셀을 윗면으로 본다
FACE_SIZE      = (0.035, 0.075)  # 윗면으로 인정할 XY 크기 (한 변 0.05m)
TOP_Z_TOL      = 0.012

# ── 동작 ──────────────────────────────────────────────────────────────
PLACE_CLEARANCE      = 0.002
MAX_RETRY            = 3
GRIPPER_FRAMES       = 40
PLACE_SETTLE_FRAMES  = 30
SETTLE_TOL_RAD       = 0.005
SETTLE_MAX_FRAMES    = 90
POINTCLOUD_EVERY     = 30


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
        self.cube_attached      = False
        self.abort_requested    = False
        self._retry_count       = 0
        self._traj              = None
        self._cube_offset       = np.zeros(3)
        self._external_command  = None
        self._external_target   = None

        self.performance = {
            'grasp_times':      [],
            'place_times':      [],
            'detection_errors': [],
            'depth_used':       0,
            'gt_fallback':      0,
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

        print("[VisionController v15]")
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
        if not self.ros2_bridge.get('enabled'):
            return
        try:
            from geometry_msgs.msg import PoseArray, Pose
            msg = PoseArray()
            msg.header.frame_id = "world"
            for cube in detected:
                p = cube['position']
                pose = Pose()
                pose.position.x = float(p[0])
                pose.position.y = float(p[1])
                pose.position.z = float(p[2])
                pose.orientation.w = 1.0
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
        for _ in range(5):
            self.world.step(render=True)
        return self._read_annotators()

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
        bbox 안에서 큐브 윗면을 찾아 큐브 중심의 월드 좌표를 반환.
        큐브로 볼 수 없는 영역(로봇, 그림자 등)이면 None.
        """
        x1, y1, x2, y2 = box_xyxy
        x1, y1 = max(int(x1) - 3, 0), max(int(y1) - 3, 0)
        x2, y2 = min(int(x2) + 4, CAM_RES_W), min(int(y2) + 4, CAM_RES_H)
        vv, uu = np.mgrid[y1:y2, x1:x2]
        dd     = depth[y1:y2, x1:x2]
        valid  = np.isfinite(dd) & (dd > 0)
        if not valid.any():
            return None
        pts   = self._pixels_to_world(uu[valid], vv[valid], dd[valid])
        top_z = np.percentile(pts[:, 2], 95)
        face  = pts[np.abs(pts[:, 2] - top_z) < TOP_FACE_BAND]

        # 윗면 높이는 테이블 위 n층(1~4)이어야 한다
        layer = round((top_z - TABLE_TOP_Z) / CUBE_SCALE)
        if not 1 <= layer <= 4:
            return None
        if abs(top_z - (TABLE_TOP_Z + layer * CUBE_SCALE)) > TOP_Z_TOL:
            return None
        lo, hi = face[:, :2].min(axis=0), face[:, :2].max(axis=0)
        if np.any(hi - lo < FACE_SIZE[0]) or np.any(hi - lo > FACE_SIZE[1]):
            return None
        center = (lo + hi) / 2.0
        return np.array([center[0], center[1], top_z - CUBE_HALF])

    def detect_cubes_from_camera(self, exclude_cubes=None):
        rgb, depth = self._get_frames()
        best = {}
        if rgb is not None:
            results = self.yolo_model(rgb[:, :, ::-1], conf=0.25, iou=0.3, verbose=False)
            for box in (b for r in results for b in r.boxes):
                cls_id, conf = int(box.cls), float(box.conf)
                if cls_id >= len(COLOR_ORDER):
                    continue
                if cls_id in best and best[cls_id]['conf'] >= conf:
                    continue
                xyxy = box.xyxy[0].tolist()
                pos  = self._locate_cube(xyxy, depth)
                if pos is None:
                    continue
                best[cls_id] = {
                    'color': COLOR_ORDER[cls_id], 'index': cls_id,
                    'position': pos, 'conf': conf, 'method': 'yolo_depth',
                    'pixel_pos': (int((xyxy[0] + xyxy[2]) / 2),
                                  int((xyxy[1] + xyxy[3]) / 2)),
                }

        detected = []
        for i, color in enumerate(COLOR_ORDER):
            gt = get_cube_position(i)
            if i in best:
                cube = best[i]
                # 정답 좌표는 오차 표시용으로만 쓴다
                cube['detection_error'] = (
                    float(np.linalg.norm(cube['position'] - gt)) if gt is not None else 0.0)
                self.performance['depth_used'] += 1
            elif gt is not None:
                cube = {'color': color, 'index': i, 'position': gt, 'conf': 0.0,
                        'method': 'gt_fallback', 'pixel_pos': None, 'detection_error': 0.0}
                self.performance['gt_fallback'] += 1
            else:
                continue
            detected.append(cube)

        print(f"[Vision] YOLO 감지 {len(best)}개 / GT 대체 {len(detected) - len(best)}개")
        for cube in detected:
            p = cube['position']
            print(f"  {cube['color']} (Cube_{cube['index']}): Pixel={cube['pixel_pos']} | "
                  f"Pos=({p[0]:.3f},{p[1]:.3f},{p[2]:.3f}) | [{cube['method']}] "
                  f"conf={cube['conf']:.2f} Err={cube['detection_error']*1000:.1f}mm")

        # 마커 색이 인덱스 순서로 정해지므로 제외 전 전체 목록을 퍼블리시
        self._publish_cube_detections(detected)
        return [c for c in detected if c['index'] not in (exclude_cubes or ())]

    def calibrate_homography(self):
        """
        좌표 변환 점검. 카메라 파라미터는 USD에서 정확히 읽으므로 보정할 값은 없고,
        비전 좌표와 정답 좌표의 오차만 확인한다.
        """
        print("\n[Calibration] 비전 좌표 점검")
        self._load_camera_params()
        cubes = [c for c in self.detect_cubes_from_camera() if c['method'] == 'yolo_depth']
        ok = bool(cubes) and max(c['detection_error'] for c in cubes) < 0.01
        self._publish_stack_status("calibrated" if ok else "calibration_failed")
        return ok

    # ------------------------------------------------------------------ #
    #  관절 제어 보조
    # ------------------------------------------------------------------ #

    def _arm_joints(self):
        return np.asarray(self.franka.get_joint_positions(), dtype=float)[:7]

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
                          FINGER_CLOSED if self.cube_attached else FINGER_OPEN)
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

    def _release_cube(self):
        if self.cube_attached:
            detach_cube(self.current_cube_index)
        self.cube_attached      = False
        self.current_cube_index = None

    # ------------------------------------------------------------------ #
    #  Grasp / Place
    # ------------------------------------------------------------------ #

    def auto_grasp(self, cube_index=None, exclude_cubes=None):
        if self.state != STATE_IDLE or self.cube_attached:
            print("[Vision] 이미 동작 중이거나 큐브를 들고 있음")
            return False
        print("\n[Phase 3: Vision] Starting grasp...")
        self._retry_count = 0
        self.start_time   = time.time()
        return self._start_grasp(cube_index, exclude_cubes)

    def _start_grasp(self, cube_index=None, exclude_cubes=None):
        """감지 → IK 경로 계산 → 동작 시작"""
        self._move_home()
        cubes = self.detect_cubes_from_camera(exclude_cubes=exclude_cubes)
        if cube_index is not None:
            cubes = [c for c in cubes if c['index'] == cube_index]
        if not cubes:
            print("[Vision] ❌ 대상 큐브 없음")
            return False

        target = cubes[0]
        pos    = target['position']
        plan   = self.ik.plan_reach(self._arm_joints(), pos)
        if plan is None:
            print(f"[Vision] ❌ IK 해 없음: {pos.round(3)}")
            return False

        self.current_cube_index = target['index']
        self.performance['detection_errors'].append(target['detection_error'])
        print(f"[Vision] Target: {target['color']} (Cube_{target['index']}) {pos.round(3)}")

        self._transit, self._down_path = plan
        self._publish_stack_status(f"grasping_cube_{self.current_cube_index}")
        self._enter(STATE_OPEN_GRIPPER)
        return True

    def place(self, target_pos, stack_index=0):
        if not self.cube_attached or self.state != STATE_IDLE:
            print("[Vision] 놓을 큐브가 없거나 동작 중")
            return False
        print("\n[Vision] Starting place...")
        target_z = TABLE_TOP_Z + CUBE_SCALE * (stack_index + 0.5) + PLACE_CLEARANCE
        cube_goal = np.array([target_pos[0], target_pos[1], target_z])
        # 파지 때 생긴 그리퍼-큐브 오프셋을 보정해 큐브가 정확히 목표에 오게 한다
        plan = self.ik.plan_reach(
            self._arm_joints(), cube_goal - self._cube_offset, down_steps=150)
        if plan is None:
            print(f"[Vision] ❌ IK 해 없음: {cube_goal.round(3)}")
            return False
        print(f"[Vision] Stack={stack_index} | 목표={cube_goal.round(3)}")

        transit, self._down_path = plan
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
            self._command(self._down_path[-1], FINGER_CLOSED)
            self.step_count += 1
            if self.step_count >= GRIPPER_FRAMES:
                if not attach_cube_to_ee(self.current_cube_index):
                    self._on_grasp_failed()
                    return
                self.cube_attached = True
                self._cube_offset  = (get_cube_position(self.current_cube_index)
                                      - get_grasp_center())
                self._enter(STATE_LIFT, self._down_path[::-1])

        elif self.state == STATE_LIFT:
            if self._follow(FINGER_CLOSED):
                elapsed = time.time() - self.start_time
                self.performance['grasp_times'].append(elapsed)
                print(f"[Phase 3] ✓ Grasp Complete! ({elapsed:.2f}s)")
                self._enter(STATE_IDLE)

        elif self.state == STATE_PLACE_HOVER:
            if self._follow(FINGER_CLOSED):
                self._enter(STATE_PLACE_DOWN, self._down_path)

        elif self.state == STATE_PLACE_DOWN:
            if self._follow(FINGER_CLOSED):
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
                elapsed = time.time() - self.start_time
                self.performance['place_times'].append(elapsed)
                print(f"[Phase 3] ✓ Place complete ({elapsed:.2f}s)")
                self._publish_stack_status("idle")
                self._enter(STATE_IDLE)

    # ------------------------------------------------------------------ #
    #  성능 / 종료
    # ------------------------------------------------------------------ #

    def get_performance_summary(self):
        perf = self.performance
        s = {'total_grasps': len(perf['grasp_times']),
             'total_places': len(perf['place_times']),
             'depth_used':   perf['depth_used'],
             'gt_fallback':  perf['gt_fallback']}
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
        print(f"Vision 사용  : {s.get('depth_used', 0)}회")
        print(f"GT Fallback  : {s.get('gt_fallback', 0)}회")
        if 'avg_grasp_time' in s:
            print(f"Grasp Time   : {s['avg_grasp_time']:.2f}s ± {s['std_grasp_time']:.2f}s")
        if 'avg_place_time' in s:
            print(f"Place Time   : {s['avg_place_time']:.2f}s ± {s['std_place_time']:.2f}s")
        if 'avg_detection_error' in s:
            print(f"Vision Error : {s['avg_detection_error']*1000:.2f}mm ± {s['std_detection_error']*1000:.2f}mm")
        print(f"Camera fx/fy : {self.fx:.1f} / {self.fy:.1f}")
        print(f"{'='*60}\n")

    def shutdown(self):
        if self._ros2_node is not None:
            try:
                self._ros2_node.destroy_node()
                print("[ROS2] Node destroyed")
            except Exception:
                pass
