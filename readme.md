# 🦾 Isaac Sim Manipulator Tutorial (Franka + YOLO + ROS2)

Isaac Sim 환경에서 Franka 로봇을 이용하여  
**객체 인식 → 집기 → 목표 위치 이동**까지 수행하는 End-to-End 프로젝트입니다

![demo](img/demo.gif)

무작위로 놓인 큐브를 카메라만으로 찾아 마찰력으로 집어 쌓는 모습 (4배속).
왼쪽 아래는 탑다운 카메라의 YOLO 감지 결과입니다.

---

## 📌 프로젝트 개요

- Isaac Sim 기반 로봇 시뮬레이션
- Replicator를 활용한 데이터셋 자동 생성
- YOLO 기반 객체 인식
- Franka Manipulator를 이용한 Pick & Place
- 강화학습(PPO)으로 큐브 들기 학습
- ROS2 Bridge를 통한 데이터 퍼블리싱

---

## 🧱 프로젝트 구조

```
my_manipulator/
├── main.py                  # 메인 실행 (Phase 기반 제어)
├── sim/
│   └── world.py             # 시뮬레이션 환경 + ROS2 Bridge
├── controllers/
│   ├── unified_controller.py # 전체 제어 로직 (Phase 관리)
│   ├── joint_control.py      # 1번 모드: 관절 제어
│   ├── ik_control.py         # 2번 모드: IK 제어
│   ├── vision_control.py     # 3번 모드: 비전 파지 상태머신
│   └── ros2_controller.py    # 별도 터미널용 ROS2 조작 노드
│
├── vision/
│   └── detector.py          # HSV 감지 (초기 버전, 현재 미사용)
├── yolo/
│   └── generate_dataset.py  # 데이터셋 생성
│
├── utils/
│   ├── cube_utils.py        # 큐브 위치 / 무작위 재배치 / attach (1, 2번 모드)
│   └── franka_ik.py         # Lula IK 경로 계획
│
├── config/                  # 설정 파일
├── rl_robot/                # 로봇 강화학습 (Isaac Lab, 큐브 들기)
│
├── eval_vision_grasp.py     # 무작위 배치 성공률 평가
├── record_demo.py           # README용 데모 영상 녹화
├── camera_debug.py          # 카메라 디버깅
├── img/                     # 결과 이미지, 비교 영상
└── readme.md
```

---

# 🚀 Phase 1: Simulation Environment 구축
<img width="640" height="360" alt="Screenshot from 2026-03-18 18-26-06" src="https://github.com/user-attachments/assets/2ea9f964-144c-4feb-93c0-e7713beb7f1d" />

### ✔️ 목표
- Franka 로봇 생성
- 테이블 + 큐브 배치
- 카메라 및 ROS2 Bridge 설정

### 🔧 핵심 코드
- `world.py`

### 📌 주요 기능
- Ground / Table / Cube 생성
- Franka 로봇 초기화
- Top Camera 생성
- ROS2 Topic 퍼블리시

```
/clock
/joint_states
/tf
/isaac/rgb
/isaac/depth
/isaac/camera_info
```

---

# 🧠 Phase 2: Dataset 생성 (Replicator)

### ✔️ 목표
- 자동 데이터셋 생성
- semantic segmentation → YOLO 라벨 변환
![yolo_test](https://github.com/user-attachments/assets/66915076-5a7f-4f98-b817-e95055ab18e1)


### 🔧 실행 방법

```bash
cd ~/isaac-sim
./python.sh standalone_examples/my_manipulator/yolo/generate_dataset.py
```

### 📌 특징
- 큐브 위치 랜덤화
- 카메라 위치 랜덤화
- semantic → bbox 자동 변환

### 📁 결과 구조

```
yolo/dataset/
├── images/
│   ├── train/
│   └── val/
├── labels/
│   ├── train/
│   └── val/
└── cubes.yaml
```

---

# 🤖 Phase 3: YOLO 학습 & Detection
![output](https://github.com/user-attachments/assets/c220dd08-12ea-4e4e-a285-2a98c0cb73df)

### ✔️ 목표
- 생성된 데이터로 YOLO 학습
- 실시간 객체 위치 검출

### 🔧 학습

```bash
./python.sh -c "
from ultralytics import YOLO
model = YOLO('yolov8n.pt')
D = 'standalone_examples/my_manipulator/yolo'
model.train(data=f'{D}/dataset/cubes.yaml', epochs=100, imgsz=640, project=f'{D}/runs', name='cubes_v1')
"
```

데이터셋과 학습된 모델은 저장소에 없습니다. 처음 받았다면 Phase 2의 데이터셋 생성과 이 학습을 먼저 실행하고,
`controllers/vision_control.py`의 `YOLO_MODEL_PATH`를 자신의 경로로 바꿔야 합니다.

### 🔍 Detection 방식 (YOLO + Depth)

```
RGB → YOLO bbox → bbox 안의 depth를 월드 좌표로 변환
    → 큐브 윗면의 최소 외접 사각형 → 중심 위치 + 회전각
```

- 카메라 파라미터는 USD 카메라 프림에서 직접 읽습니다
- 못 찾으면 재촬영하고, 그래도 없으면 실패로 처리합니다 (시뮬레이터 정답 좌표로 대체하지 않음)

---

# 🎯 Phase 4: Grasp & Manipulation


### ✔️ 목표
- 인식된 객체를 Franka가 집기
- 원하는 위치로 이동

### 🔧 실행

```bash
./python.sh standalone_examples/my_manipulator/main.py
```

### 🎮 조작

```
1         → 관절 제어 (정답 좌표 사용)
2         → IK 제어 (정답 좌표 사용)
3         → 비전 파지 (카메라만 사용)
4         → 강화학습 (준비중, 지금은 rl_robot/에서 따로 실행)
SPACE     → Grasp 실행
P         → Place
M         → 4개 큐브 스태킹
N         → 큐브 무작위 재배치 (위치 + 회전)
```

이 번호는 프로그램의 제어 모드이고, 이 문서 제목의 Phase 1~4(개발 단계)와는 다릅니다.

---

## ⚙️ 동작 흐름 (3번 비전 파지)

```
1. 카메라 촬영 → YOLO + depth로 위치와 회전각 추정
2. 손가락이 들어갈 자리가 빈 방향으로 손목 회전, IK 경로 계획
3. 수직 하강 후 그리퍼 닫기
4. 손가락 폭으로 파지 성공 판정 (실패 시 재시도)
5. 이동 중 놓침 감시 (놓치면 다시 찾아 파지)
6. 목표 위치에 반듯하게 놓기
7. depth로 놓인 높이 확인
```

---

## 🧩 핵심 로직

### 📍 Grasp 방식
- 3번 비전 파지: 손가락 힘과 마찰만으로 파지
- 1, 2번: 비교용. 정답 좌표와 Fixed Joint 사용

### 📍 안정성 처리
- 수직 경로를 아래에서 위로 연속되게 풀어 IK 자세가 튀는 것을 방지
- PhysX stabilization 비활성화 (켜면 쥔 큐브가 흘러내리고 쌓은 큐브가 미끄러짐)

---

## 📊 성능 평가

```bash
./python.sh standalone_examples/my_manipulator/eval_vision_grasp.py --trials 5 --seed 2
./python.sh standalone_examples/my_manipulator/eval_vision_grasp.py --trials 2 --seed 6 --noise off normal strong
```

노이즈 없음, 무작위 배치 20회(seed 2~5): **스택 80/80**, 쌓인 위치 오차 최대 0.8mm

카메라 노이즈별 비교 (seed 6, 단계마다 같은 무작위 배치 2회)

| 노이즈 | depth 표준편차 (1m) | depth 누락 | RGB 표준편차 | 감지 | 감지 위치 오차 (평균) | 스택 |
|---|---|---|---|---|---|---|
| off | 0 | 0% | 0 | 8/8 | 0.0mm | 8/8 |
| normal | 2mm | 1% | 5 | 8/8 | 2.1mm | 8/8 |
| strong | 5mm | 5% | 15 | 8/8 | 5.3mm | 8/8 |

노이즈 값은 가정한 것이며 실제 카메라로 측정한 값이 아닙니다.

---

# 🧠 강화학습: 큐브 들기 (Isaac Lab + PPO)

규칙을 짜지 않고, 로봇 4,096대를 동시에 연습시켜 큐브를 집어 목표 위치로 옮기는 동작을 학습합니다.

![학습 전, 400회, 1,500회 모델 비교](img/rl_compare.gif)

같은 시작 위치에서 비교한 모습 (0.5배속). 작은 좌표축이 목표 위치입니다.
400회 모델은 큐브를 떨어뜨리면 처음부터 다시 시작합니다.

| 모델 | 큐브를 든 로봇 | 목표까지 옮기기 성공 | 목표까지 거리 (평균) |
|---|---|---|---|
| 학습 전 | 0 / 1024 | 0 / 1024 | 41.1cm |
| 400회 학습 | 1024 / 1024 | 0 / 1024 (테이블 밖으로 튕겨 냄) | 52.1cm |
| **1,500회 학습** | **1024 / 1024** | **1022 / 1024 (99.8%)** | **1.1cm** |

### 로봇 10대로 비교

![로봇 10대로 학습 전/후 비교](img/rl_compare_10.gif)

위아래는 같은 시작 배치입니다 (0.5배속). 큐브와 목표 위치는 로봇마다 다르고, 10대 모두 같은 모델 하나로 움직입니다.
학습 전에는 0/10, 1,500회 학습 후에는 10/10 성공했습니다.

### 학습 곡선

![학습 곡선](img/rl_training.png)

- 500회 무렵까지는 큐브를 들지만 80~90%가 떨어뜨리며 끝납니다
- 움직임 벌점이 커지는 417회에 보상이 잠시 떨어졌다가, 큐브를 쥐기 시작하면서 빠르게 오릅니다
- 학습 시간은 RTX 4070 Laptop에서 16분입니다

### 규칙 기반(비전 파지)과 비교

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

# 🔗 ROS2 연동

### 퍼블리시 토픽

```
/clock
/joint_states
/tf
/tf_static
/isaac/rgb
/isaac/depth
/isaac/camera_info
/isaac/pointcloud
/isaac/cube_detections
/isaac/ee_pose
/isaac/stack_status
```

### 명령 토픽

```bash
ros2 topic pub /stack_command std_msgs/String "data: 'start'" --once   # start / stop / reset / status
# 놓을 위치 지정은 /target_pose (geometry_msgs/Pose)
```

### RViz2

```bash
rviz2 -d config/isaac_sim.rviz --ros-args -p use_sim_time:=true
```

로봇 모델은 `/robot_description` 퍼블리셔가 없어 아직 표시되지 않습니다 (TF 축만 표시).

👉 실제 로봇 시스템 확장 가능

---

# 🏁 결과

- 카메라만으로 색상별 큐브의 위치와 회전각 인식
- 마찰력만으로 집어 4층 쌓기: 무작위 배치 20회 80/80
- 강화학습으로 큐브 들기: 1,024대 중 1,022대 성공
- ROS2 기반 확장 가능 구조 완성

---

# 📌 향후 개선

- YOLO → 실시간 추적 적용
- MoveIt2 연동 (장애물 회피 경로 계획)
- 강화학습 모델을 `main.py` 4번에 연결 (손가락 힘과 테이블 높이를 맞춰 재학습 필요)
- 강화학습에서 정답 좌표 대신 카메라로 찾은 위치 사용
- 실제 카메라로 노이즈 값 측정
- Mobile Robot 결합 (Navigation)
- 실제 카메라 연동

---

# 💡 한줄 요약

👉 **"데이터 생성 → 학습 → 인식 → 로봇 제어까지 이어지는 완전한 로봇 AI 파이프라인"**
