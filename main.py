"""
main.py
- ROS2 Bridge 통합 버전

rclpy는 ROS2 환경(source /opt/ros/humble/setup.bash)의 것을 사용한다.
sys.path에 브릿지의 humble 폴더를 직접 넣으면 rclpy가 빈 상위 폴더로 잡혀
브릿지 초기화가 실패하므로 넣지 않는다.
"""

from isaacsim.simulation_app import SimulationApp
simulation_app = SimulationApp({"headless": False})

from omni.isaac.core.utils.extensions import enable_extension

# Isaac Sim ros2 브릿지 강제 연결
print("[System] ROS2 Bridge 강제 활성화 시도 중...")
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

# SimulationApp 실행 후에 다른 모듈들을 불러와야 안전합니다.
import omni.kit.app
import omni.timeline
from sim.world import setup_world
from controllers.unified_controller import UnifiedController

def main():
    print("\n" + "="*60)
    print("로봇 학습 시스템 시작 (ROS2 Bridge 연동 모드)")
    print("="*60)

    # world 생성 시 ROS2 Bridge가 정상적으로 초기화되는지 확인
    try:
        world, franka, ros2_bridge = setup_world()
    except Exception as e:
        print(f"[Setup Error] World 설정 중 오류 발생: {e}")
        return

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()

    world.reset()

    # 시뮬레이션 초기 안정화
    for _ in range(60):
        world.step(render=True)

    controller = UnifiedController(franka, world, ros2_bridge)
    app = omni.kit.app.get_app()

    print("\n[Ready] Press 1/2/3/4 to select phase")
    print("        Press SPACE to start grasp\n")

    while simulation_app.is_running():
        controller.update()
        world.step(render=True)
        app.update()

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"[Error] {e}")
        import traceback
        traceback.print_exc()
    finally:
        simulation_app.close()
