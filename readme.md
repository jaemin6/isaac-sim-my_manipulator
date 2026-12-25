# 🦾 Isaac Sim Manipulator (Franka + YOLO + 강화학습 + ROS2)

Isaac Sim의 Franka 로봇으로 큐브 집기를 **두 가지 방법**으로 구현하고 비교한 프로젝트입니다.

1. **규칙 기반 비전 파지:** 카메라로 큐브를 찾아 마찰력으로 집어 쌓기
2. **강화학습:** 규칙 없이 연습만으로 큐브를 집어 목표 위치로 옮기기

| 규칙 기반: 큐브 4개 쌓기 (4배속) | 강화학습: 학습 전 / 후, 로봇 10대 (0.5배속) |
|---|---|
| ![스태킹 데모](img/demo.gif) | ![로봇 10대 학습 전/후 비교](img/rl_compare_10.gif) |

---

## 📌 결과 요약

| 항목 | 결과 |
|---|---|
| 비전 파지로 쌓기 (무작위 배치 20회) | **80 / 80개 성공**, 쌓인 위치 오차 최대 0.8mm |
| 카메라 노이즈를 넣은 시험 | 가장 센 단계에서도 8 / 8개 성공 |
| 강화학습으로 들어 옮기기 (1,024대) | 학습 전 0 → **1,022대 성공 (99.8%)**, 학습 16분 |
| 강화학습 모델을 `main.py` 환경으로 옮기기 | **미완성.** 재학습 2회, 성공률 8.5% ([과정과 원인](#-3-강화학습을-mainpy-환경으로-옮기기-미완성)) |
| ROS2 / RViz2 연동 | 카메라, 관절, TF, 큐브 위치 퍼블리시와 명령 수신 |

---

## 🧱 프로젝트 구조

```
my_manipulator/
├── main.py                   # 메인 실행 (키보드로 제어 모드 선택)
├── sim/world.py              # 시뮬레이션 환경 + ROS2 Bridge
├── controllers/
│   ├── unified_controller.py # 제어 모드 관리, 스태킹
│   ├── joint_control.py      # 1번 모드: 관절 제어
│   ├── ik_control.py         # 2번 모드: IK 제어
│   ├── vision_control.py     # 3번 모드: 비전 파지 상태머신
│   └── ros2_controller.py    # 별도 터미널용 ROS2 조작 노드
├── utils/
│   ├── cube_utils.py         # 큐브 위치, 무작위 재배치
│   └── franka_ik.py          # Lula IK 경로 계획
├── yolo/generate_dataset.py  # YOLO 데이터셋 자동 생성
├── eval_vision_grasp.py      # 비전 파지 성공률 평가
├── record_demo.py            # 데모 영상 녹화
├── rl_robot/                 # 강화학습 (Isaac Lab), 단계별 기록
├── config/                   # RViz2 설정
└── img/                      # 결과 이미지와 영상
```

---

## ⚙️ 실행 방법

**사용한 환경:** Isaac Sim 4.5, ROS2 Humble, ultralytics(YOLOv8), Isaac Lab 2.3.2 + rsl_rl 5.0.1 (강화학습), RTX 4070 Laptop 8GB

저장소를 `~/isaac-sim/standalone_examples/my_manipulator`에 두고 `~/isaac-sim`에서 실행합니다.

### 처음 받았다면: YOLO 모델 준비

데이터셋과 학습된 YOLO 모델은 저장소에 없습니다. 아래 두 명령으로 만든 뒤,
`controllers/vision_control.py`의 `YOLO_MODEL_PATH`를 자신의 경로로 바꿔야 합니다.

```bash
# 1. 데이터셋 생성 (yolo/dataset/에 저장)
./python.sh standalone_examples/my_manipulator/yolo/generate_dataset.py

# 2. YOLO 학습 (yolo/runs/cubes_v1/에 저장)
./python.sh -c "
from ultralytics import YOLO
model = YOLO('yolov8n.pt')
D = 'standalone_examples/my_manipulator/yolo'
model.train(data=f'{D}/dataset/cubes.yaml', epochs=100, imgsz=640, project=f'{D}/runs', name='cubes_v1')
"
```

### 실행과 조작

```bash
./python.sh standalone_examples/my_manipulator/main.py
```

| 키 | 동작 |
|---|---|
| 1 | 관절 제어 모드 (비교용, 정답 좌표 사용) |
| 2 | IK 제어 모드 (비교용, 정답 좌표 사용) |
| **3** | **비전 파지 모드 (카메라만 사용)** |
| 4 | 강화학습 모드 (준비중, 지금은 `rl_robot/`에서 따로 실행) |
| SPACE / P | 집기 / 놓기 |
| M | 큐브 4개 쌓기 |
| N | 큐브 무작위 재배치 (위치 + 회전) |

---

# 🎯 1. 규칙 기반 비전 파지

### 시뮬레이션 환경

<img width="640" height="360" alt="Screenshot from 2026-03-18 18-26-06" src="https://github.com/user-attachments/assets/2ea9f964-144c-4feb-93c0-e7713beb7f1d" />

Franka 로봇, 높이 0.5m 테이블, 5cm 큐브 4개, 위에서 내려다보는 카메라로 구성했습니다.

### 데이터셋 자동 생성

![yolo_test](https://github.com/user-attachments/assets/66915076-5a7f-4f98-b817-e95055ab18e1)

큐브와 카메라 위치를 무작위로 바꿔 가며 촬영하고, semantic segmentation 결과를 YOLO 라벨로 자동 변환합니다. 손으로 라벨을 붙이지 않습니다.

### 큐브 인식 (YOLO + Depth)

![output](https://github.com/user-attachments/assets/c220dd08-12ea-4e4e-a285-2a98c0cb73df)

```
RGB → YOLO bbox → bbox 안의 depth를 월드 좌표로 변환
    → 큐브 윗면의 최소 외접 사각형 → 중심 위치 + 회전각
```

못 찾으면 다시 촬영하고, 그래도 없으면 실패로 처리합니다. 시뮬레이터의 정답 좌표로 대신하지 않습니다.

### 집고 쌓는 순서

```
1. 카메라 촬영 → 위치와 회전각 추정
2. 손가락이 들어갈 자리가 빈 방향으로 손목 회전, IK 경로 계획
3. 수직 하강 후 그리퍼 닫기
4. 손가락 폭으로 집었는지 판정 (실패 시 재시도)
5. 이동 중 놓침 감시 (놓치면 다시 찾아 집기)
6. 목표 위치에 반듯하게 놓기
7. depth로 놓인 높이 확인
```

### 안정적으로 집기 위해 해결한 것

- **마찰력만으로 집기:** 큐브를 손에 고정하는 가상 관절(Fixed Joint)을 쓰지 않습니다.
- **팔이 튀는 문제:** 수직 경로를 아래에서 위로 이어서 풀어, IK가 갑자기 다른 자세로 바뀌지 않게 했습니다.
- **큐브가 미끄러지는 문제:** PhysX stabilization이 원인이었습니다. 끄고 나서 쌓인 위치 오차가 최대 19mm에서 0.8mm로 줄었습니다.

### 성능 평가

```bash
./python.sh standalone_examples/my_manipulator/eval_vision_grasp.py --trials 5 --seed 2
./python.sh standalone_examples/my_manipulator/eval_vision_grasp.py --trials 2 --seed 6 --noise off normal strong
```

노이즈 없이 무작위 배치 20회(seed 2~5)에서 **80 / 80개**를 쌓았습니다. 카메라 노이즈별 결과는 다음과 같습니다 (seed 6, 단계마다 같은 배치 2회).

| 노이즈 | depth 표준편차 (1m) | depth 누락 | RGB 표준편차 | 감지 | 감지 위치 오차 (평균) | 쌓기 |
|---|---|---|---|---|---|---|
| off | 0 | 0% | 0 | 8/8 | 0.0mm | 8/8 |
| normal | 2mm | 1% | 5 | 8/8 | 2.1mm | 8/8 |
| strong | 5mm | 5% | 15 | 8/8 | 5.3mm | 8/8 |

노이즈 값은 가정한 것이며 실제 카메라로 측정한 값이 아닙니다.

---

# 🧠 2. 강화학습 (Isaac Lab + PPO)

동작 규칙을 짜지 않고, 로봇 4,096대를 동시에 연습시켜 큐브를 집어 목표 위치로 옮기는 동작을 학습했습니다.

![학습 전, 400회, 1,500회 모델 비교](img/rl_compare.gif)

같은 시작 위치에서 비교한 모습입니다 (0.5배속). 작은 좌표축이 목표 위치입니다.

| 모델 | 큐브를 든 로봇 | 목표까지 옮기기 성공 | 목표까지 거리 (평균) |
|---|---|---|---|
| 학습 전 | 0 / 1024 | 0 / 1024 | 41.1cm |
| 400회 학습 | 1024 / 1024 | 0 / 1024 (테이블 밖으로 튕겨 냄) | 52.1cm |
| **1,500회 학습** | **1024 / 1024** | **1022 / 1024 (99.8%)** | **1.1cm** |

맨 위의 로봇 10대 영상은 모두 같은 모델 하나로 움직입니다. 큐브와 목표 위치가 로봇마다 달라도 학습 전 0/10, 학습 후 10/10 성공했습니다.

### 학습 곡선

![학습 곡선](img/rl_training.png)

- 500회 무렵까지는 큐브를 들지만 80~90%가 떨어뜨리며 끝납니다.
- 움직임 벌점이 커지는 417회에 보상이 잠시 떨어졌다가, 큐브를 쥐기 시작하면서 빠르게 오릅니다.

### 규칙 기반과 비교

| | 규칙 기반 | 강화학습 |
|---|---|---|
| 하는 일 | 큐브 4개를 집어 쌓기 | 큐브 1개를 집어 공중의 목표 위치에서 유지 |
| 큐브 위치를 아는 방법 | 카메라 (YOLO + depth) | 시뮬레이터의 정답 좌표 |
| 손가락 하나가 쥐는 힘 | 3.6N | 약 50N |
| 성공 기준 | 1cm, 5° 이내 | 5cm 이내 |
| 성공 | 80 / 80개 | 1022 / 1024대 |
| 걸리는 시간 (시뮬레이션) | 큐브 1개당 평균 22.1초 | 평균 0.9초 |

하는 일과 조건이 달라 숫자만으로 우열을 가릴 수는 없습니다.
규칙 기반은 느리지만 정밀하게 쌓고, 강화학습은 동작을 직접 짜지 않고 16분 학습으로 빠른 움직임을 얻었습니다.

실행 방법과 단계별 기록은 [rl_robot/README.md](rl_robot/README.md)에 있습니다.

---

# 🔬 3. 강화학습을 main.py 환경으로 옮기기 (미완성)

학습한 모델을 `main.py`의 4번 모드에 연결하려고, 학습 환경을 `main.py`에 하나씩 맞추며 성공률을 쟀습니다.

| 바꾼 조건 (누적) | 기존 모델의 성공 |
|---|---|
| 원래 학습 환경 | 1022 / 1024 (99.8%) |
| 손가락 힘을 맞춤 (약 50N → 3.6N) | 455 / 1024 (44.4%) |
| 로봇과 테이블 높이까지 맞춤 | 0 / 1024 (0%) |

**같은 시뮬레이터 안에서도 조건이 조금 다르면 학습한 동작이 통하지 않았습니다.** 그래서 큐브 각도까지 무작위로 바꾼 환경에서 처음부터 다시 학습했습니다.

| 재학습 | 성공 | 실패한 모습 | 원인 |
|---|---|---|---|
| 1차 | 63 / 1024 (6.2%) | 큐브를 던졌다 받기를 반복 | 들기 보상이 큐브의 높이만 봐서, 던져도 점수를 받음 |
| 2차: 쥐고 있을 때만 보상 | 87 / 1024 (8.5%) | 큐브를 꼭 쥐지만(99%) 손을 옆으로 눕힌 채 멈춤 | 그 자세로도 점수를 꽤 받아 더 나은 자세를 찾지 않음 (추정) |

다음에는 손이 많이 누우면 벌점을 주는 방법을 시험할 계획입니다.

---

# 🔗 ROS2 연동

| 토픽 | 내용 |
|---|---|
| `/clock`, `/joint_states`, `/tf`, `/tf_static` | 시뮬레이션 시간, 관절, 좌표계 |
| `/isaac/rgb`, `/isaac/depth`, `/isaac/camera_info`, `/isaac/pointcloud` | 카메라 |
| `/isaac/cube_detections`, `/isaac/ee_pose`, `/isaac/stack_status` | 찾은 큐브, 손 위치, 진행 상태 |
| `/stack_command` (구독) | `start` / `stop` / `reset` / `status` 명령 |
| `/target_pose` (구독) | 놓을 위치 지정 (geometry_msgs/Pose) |

```bash
# 쌓기 시작
ros2 topic pub /stack_command std_msgs/String "data: 'start'" --once

# RViz2 (저장소 폴더에서)
rviz2 -d config/isaac_sim.rviz --ros-args -p use_sim_time:=true
```

로봇 모델은 `/robot_description` 퍼블리셔가 없어 아직 표시되지 않습니다 (TF 축만 표시).

---

# 📌 향후 개선

- 강화학습 재학습 3차(손 기울기 벌점) 후 `main.py` 4번 모드에 연결
- 강화학습에서 정답 좌표 대신 카메라로 찾은 위치 사용
- 실제 카메라 연동, 실제 노이즈 값 측정
- MoveIt2 연동 (장애물 회피 경로 계획)
- YOLO 실시간 추적 적용
- Mobile Robot 결합 (Navigation)

---

# 💡 한줄 요약

👉 **데이터 생성 → 인식 → 로봇 제어까지 이어지는 파이프라인을 만들고, 같은 큐브 집기를 강화학습으로도 풀어 두 방법을 비교한 프로젝트**
