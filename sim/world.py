# sim/world.py
"""
World Setup v13 - OmniGraph 기반 ROS2 Bridge

퍼블리시 토픽:
  /clock
  /joint_states
  /tf
  /isaac/rgb
  /isaac/depth
  /isaac/camera_info
  /tf_static (world → camera_frame)
"""

import numpy as np
from omni.isaac.core import World
from isaacsim.core.api.materials.physics_material import PhysicsMaterial
from omni.isaac.core.objects import DynamicCuboid, FixedCuboid, GroundPlane
from omni.isaac.franka import Franka
from pxr import UsdLux, UsdGeom, UsdShade, Gf
from omni.isaac.core.utils.stage import get_current_stage
import omni.usd
import usdrt.Sdf


# 마찰 계수 (정지, 운동). 접촉 시 두 재질의 평균이 적용된다.
# Isaac 기본값(정지 0.2 < 운동 1.0)은 비현실적이라 직접 지정한다.
CUBE_FRICTION       = (0.6, 0.5)   # 플라스틱
FINGER_PAD_FRICTION = (1.0, 0.9)   # 고무 패드


def _bind_finger_pads():
    pad = PhysicsMaterial("/World/Physics_Materials/finger_pad",
                          static_friction=FINGER_PAD_FRICTION[0],
                          dynamic_friction=FINGER_PAD_FRICTION[1], restitution=0.0)
    stage = get_current_stage()
    for side in ("left", "right"):
        prim = stage.GetPrimAtPath(f"/World/Franka/panda_{side}finger")
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            pad.material, UsdShade.Tokens.strongerThanDescendants, "physics")


def setup_world():
    print("[Setup] Creating world...")
    world = World()
    # PhysX stabilization은 느린 물체의 운동을 인위적으로 줄여, 쥔 큐브가 흘러내리거나
    # 놓은 큐브가 기울어진 채 굳고 위 큐브가 미끄러진다. 마찰 파지에서는 반드시 끈다.
    world.get_physics_context().enable_stablization(False)

    _add_lights()

    world.scene.add(
        GroundPlane("/World/Ground", z_position=0, color=np.array([0.1, 0.2, 0.4]))
    )

    franka = world.scene.add(
        Franka(prim_path="/World/Franka", name="franka")
    )

    world.scene.add(
        FixedCuboid(
            prim_path="/World/Table", name="table",
            position=np.array([0.5, 0.0, 0.25]),
            scale=np.array([0.6, 0.8, 0.5]),
            color=np.array([0.6, 0.4, 0.2])
        )
    )

    cube_positions = [
        [0.40,  0.25, 0.526],
        [0.40, -0.25, 0.526],
        [0.55,  0.10, 0.526],
        [0.55, -0.18, 0.526],
    ]
    cube_colors = [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 1.0, 0.0],
    ]
    color_names = ['Red', 'Green', 'Blue', 'Yellow']
    cube_material = PhysicsMaterial("/World/Physics_Materials/cube",
                                    static_friction=CUBE_FRICTION[0],
                                    dynamic_friction=CUBE_FRICTION[1], restitution=0.0)

    for i, (pos, color) in enumerate(zip(cube_positions, cube_colors)):
        dist = np.sqrt(pos[0]**2 + pos[1]**2)
        world.scene.add(
            DynamicCuboid(
                prim_path=f"/World/Cube_{i}", name=f"cube_{i}",
                position=pos, scale=[0.05, 0.05, 0.05],
                mass=0.1,  # 1.0 → 0.1 (가벼워서 테이블 위에 안정적으로 놓임)
                color=np.array(color),
                physics_material=cube_material
            )
        )
        print(f"  Cube_{i} ({color_names[i]}): "
              f"XY=({pos[0]:.2f},{pos[1]:+.2f}) dist={dist:.3f}m")

    _bind_finger_pads()

    # 카메라 프림 생성 (ROS2 그래프보다 먼저)
    _create_camera_prim()

    # 월드 리셋
    print("[Setup] Resetting world...")
    world.reset()

    franka.set_joint_positions(
        np.array([0.0, -1.5, 0.0, -2.5, 0.0, 1.5, 0.7, 0.04, 0.04])
    )

    # 안정화 (큐브가 테이블 위에 완전히 안착할 때까지)
    print("[Setup] Stabilizing (200 frames)...")
    for _ in range(200):  # 120 → 200
        world.step(render=True)

    # ROS2 Bridge (안정화 후 초기화)
    ros2_bridge = _setup_ros2_bridge()

    print("[Setup] ✓ World setup complete!\n")
    return world, franka, ros2_bridge


def _create_camera_prim():
    """
    탑다운 카메라 프림 생성
    Isaac Sim Z-up 좌표계 기준:
      - 위치: X=0.5(테이블 중앙), Y=0, Z=1.5(위)
      - USD 카메라는 회전이 없을 때 이미 월드 -Z(아래)를 본다.
        X=-90도를 주면 수평(-Y)을 보게 되므로 Z축 회전만 준다.
      - Z=90도 → 이미지 오른쪽 = 월드 +Y, 이미지 아래쪽 = 월드 +X
    비전 컨트롤러와 ROS2 퍼블리셔가 이 카메라 하나를 함께 사용한다.
    """
    stage = get_current_stage()
    cam_path = "/World/TopCamera"

    cam_prim = UsdGeom.Camera(stage.DefinePrim(cam_path, "Camera"))
    xform_api = UsdGeom.XformCommonAPI(cam_prim)

    xform_api.SetTranslate(Gf.Vec3d(0.5, 0.0, 1.5))
    xform_api.SetRotate((0, 0, 90), UsdGeom.XformCommonAPI.RotationOrderXYZ)

    cam_prim.GetHorizontalApertureAttr().Set(20.955)
    cam_prim.GetVerticalApertureAttr().Set(20.955 * 768 / 1024)  # fx == fy
    # 기본 near clip은 1.0m → 1.0m 거리의 상판과 0.95m 거리의 큐브 윗면이 잘려 안 보인다
    cam_prim.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 100.0))
    cam_prim.GetProjectionAttr().Set("perspective")
    cam_prim.GetFocalLengthAttr().Set(12.0)
    cam_prim.GetFocusDistanceAttr().Set(400)

    print(f"[Setup] Camera prim: {cam_path} | pos=(0.5, 0, 1.5) | rot=(0, 0, 90)")
    return cam_path


def _setup_ros2_bridge():
    """OmniGraph 기반 ROS2 Bridge 초기화"""
    print("[ROS2] Initializing ROS2 Bridge (OmniGraph)...")

    try:
        import rclpy
        if not rclpy.ok():
            rclpy.init()

        import omni.graph.core as og

        _create_clock_graph(og)
        _create_joint_state_tf_graph(og)
        _create_camera_graph(og)

        print("[ROS2] ✅ ROS2 Bridge initialized!")
        return {'enabled': True}

    except Exception as e:
        print(f"[ROS2] ⚠️  Bridge 초기화 실패: {e}")
        import traceback
        traceback.print_exc()
        return {'enabled': False}


def _create_clock_graph(og):
    try:
        keys = og.Controller.Keys
        og.Controller.edit(
            {"graph_path": "/Graph/ROS_Clock", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime",    "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("PublishClock",   "isaacsim.ros2.bridge.ROS2PublishClock"),
                    ("Context",        "isaacsim.ros2.bridge.ROS2Context"),
                ],
                keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick",        "PublishClock.inputs:execIn"),
                    ("Context.outputs:context",            "PublishClock.inputs:context"),
                    ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                ],
            },
        )
        print("[ROS2] ✓ /clock")
    except Exception as e:
        print(f"[ROS2] Clock 실패: {e}")


def _create_joint_state_tf_graph(og):
    try:
        keys = og.Controller.Keys
        og.Controller.edit(
            {"graph_path": "/Graph/ROS_Robot", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime",    "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("PublishJoints",  "isaacsim.ros2.bridge.ROS2PublishJointState"),
                    ("PublishTF",      "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                    ("PublishCamTF",   "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
                    ("Context",        "isaacsim.ros2.bridge.ROS2Context"),
                ],
                keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick",        "PublishJoints.inputs:execIn"),
                    ("OnPlaybackTick.outputs:tick",        "PublishTF.inputs:execIn"),
                    ("OnPlaybackTick.outputs:tick",        "PublishCamTF.inputs:execIn"),
                    ("Context.outputs:context",            "PublishJoints.inputs:context"),
                    ("Context.outputs:context",            "PublishTF.inputs:context"),
                    ("Context.outputs:context",            "PublishCamTF.inputs:context"),
                    ("ReadSimTime.outputs:simulationTime", "PublishJoints.inputs:timeStamp"),
                    ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                    ("ReadSimTime.outputs:simulationTime", "PublishCamTF.inputs:timeStamp"),
                ],
                keys.SET_VALUES: [
                    ("PublishJoints.inputs:topicName",  "/joint_states"),
                    ("PublishJoints.inputs:targetPrim", ["/World/Franka"]),
                    ("PublishTF.inputs:topicName",      "/tf"),
                    ("PublishTF.inputs:targetPrims",    ["/World/Franka"]),
                    # 이미지의 frame_id(camera_frame)를 TF에 연결.
                    # ROS optical 규약: x=오른쪽(+Y), y=아래(+X), z=정면(-Z)
                    ("PublishCamTF.inputs:topicName",       "/tf_static"),
                    ("PublishCamTF.inputs:staticPublisher", True),
                    ("PublishCamTF.inputs:parentFrameId",   "world"),
                    ("PublishCamTF.inputs:childFrameId",    "camera_frame"),
                    ("PublishCamTF.inputs:translation",     [0.5, 0.0, 1.5]),
                    ("PublishCamTF.inputs:rotation",        [0.70710678, 0.70710678, 0.0, 0.0]),
                ],
            },
        )
        print("[ROS2] ✓ /joint_states, /tf")
    except Exception as e:
        print(f"[ROS2] JointState/TF 실패: {e}")


def _create_camera_graph(og):
    """
    RGB + Depth + CameraInfo 퍼블리시
    뷰포트 0(Isaac Sim 기본 뷰)을 건드리지 않고
    별도 렌더 프로덕트를 새로 만들어서 사용
    """
    try:
        import omni.replicator.core as rep

        render_product = rep.create.render_product(
            "/World/TopCamera",
            resolution=(1024, 768)
        )
        render_product_path = render_product.path

        keys = og.Controller.Keys
        # ONDEMAND로 한 번만 실행하면 이후 world.reset()에서 퍼블리셔가 해제된 뒤
        # 복구되지 않으므로, 재생 중 매 프레임 실행되는 execution 그래프를 쓴다.
        og.Controller.edit(
            {"graph_path": "/Graph/ROS_Camera", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("OnTick",            "omni.graph.action.OnPlaybackTick"),
                    ("cameraHelperRgb",   "isaacsim.ros2.bridge.ROS2CameraHelper"),
                    ("cameraHelperInfo",  "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
                    ("cameraHelperDepth", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ],
                keys.CONNECT: [
                    ("OnTick.outputs:tick", "cameraHelperRgb.inputs:execIn"),
                    ("OnTick.outputs:tick", "cameraHelperInfo.inputs:execIn"),
                    ("OnTick.outputs:tick", "cameraHelperDepth.inputs:execIn"),
                ],
                keys.SET_VALUES: [
                    ("cameraHelperRgb.inputs:frameId",              "camera_frame"),
                    ("cameraHelperRgb.inputs:topicName",            "isaac/rgb"),
                    ("cameraHelperRgb.inputs:type",                 "rgb"),
                    ("cameraHelperRgb.inputs:renderProductPath",    render_product_path),
                    ("cameraHelperInfo.inputs:frameId",             "camera_frame"),
                    ("cameraHelperInfo.inputs:topicName",           "isaac/camera_info"),
                    ("cameraHelperInfo.inputs:renderProductPath",   render_product_path),
                    ("cameraHelperDepth.inputs:frameId",            "camera_frame"),
                    ("cameraHelperDepth.inputs:topicName",          "isaac/depth"),
                    ("cameraHelperDepth.inputs:type",               "depth"),
                    ("cameraHelperDepth.inputs:renderProductPath",  render_product_path),
                ],
            },
        )

        print("[ROS2] ✓ /isaac/rgb, /isaac/depth, /isaac/camera_info")
        print(f"[ROS2]   render_product: {render_product_path}")

    except Exception as e:
        print(f"[ROS2] Camera 실패: {e}")
        import traceback
        traceback.print_exc()


def _add_lights():
    stage = get_current_stage()
    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(1000)
    dome.CreateColorAttr((0.8, 0.9, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/World/DirectionalLight")
    sun.CreateIntensityAttr(5000)
    sun.CreateColorAttr((1.0, 0.95, 0.85))
    xform = UsdGeom.Xformable(sun)
    xform.AddRotateXYZOp().Set((-45, 45, 0))