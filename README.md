# 텀프로젝트 (Standard) 실행 명령어 안내

`공유 폴더` 안의 두 폴더를 각 장비 홈 디렉토리(`~/`)에 배치한 뒤 아래 순서대로 실행합니다.
- **PC (WSL2 Ubuntu 22.04)** ← `pc_sac_lab/`
- **Jetson Orin** ← `jetson_ros2_ws/`

---

## 1. PC (WSL2) — 가상환경 준비 및 시뮬레이션 학습

### 1.1 폴더 배치 및 가상환경 설치 (최초 1회)
```bash
cd ~/pc_sac_lab
python3 -m venv .venv --system-site-packages
source .venv/bin/activate
export PYTHONDONTWRITEBYTECODE=1

python3 -m pip install --no-cache-dir torch==2.9.1 --index-url https://download.pytorch.org/whl/cpu
python3 -m pip install --no-cache-dir -r requirements.txt
python3 -m pip check
```
*(이미 `~/week12/.venv`에 패키지가 설치되어 있다면 `source ~/week12/.venv/bin/activate`로 대체 가능)*

새 터미널을 열었을 때는 아래 명령으로 환경 복원:
```bash
cd ~/pc_sac_lab
source .venv/bin/activate
export PYTHONDONTWRITEBYTECODE=1
```

### 1.2 환경 및 초기 배치 확인
```bash
python3 -m week12_sac.inspect_environment --reset-only
python3 -m week12_sac.visualize
```

### 1.3 짧은 확인 학습 (5,200 Step)
```bash
python3 -m week12_sac.train --run-name smoke --steps 5200 --device cpu --threads 1
python3 -m week12_sac.evaluate --run smoke --episodes-per-scenario 2
```

### 1.4 본 학습 (120,000 Step, Z좌표 보정 모델)
```bash
python3 -m week12_sac.train --run-name standard_z --steps 120000 --device cpu --threads 1
```
- 학습 완료 시 `outputs/standard_z/policy_final.zip` 생성

### 1.5 비교실험용 기본 모델 학습 (선택: 보고서 비교실험용)
`week12_sac/reward.py`와 `week12_sac/reward_baseline.py`를 교체해 실행한 뒤 결과를 비교합니다.
```bash
# reward_baseline.py를 reward.py로 임시 복사 후 학습 시:
python3 -m week12_sac.train --run-name standard_base --steps 120000 --device cpu --threads 1
```

### 1.6 평가 및 시각화 (최종 정책 검증)
```bash
# 전체 평가 (config.yaml 기준 100 Episode)
python3 -m week12_sac.evaluate --run standard_z

# 텀프로젝트 시뮬레이션 제출 기준 Seed 0~9 (10회 반복) 확인
python3 -m week12_sac.evaluate --run standard_z --seed 0 --episodes-per-scenario 4

# Viewer로 학습된 정책 움직임 확인 (R: 초기화, Q/Esc: 종료)
python3 -m week12_sac.visualize --run standard_z
```

---

## 2. Jetson Orin — 로봇 드라이버 및 카메라·YOLO 빌드/실행

### 2.1 폴더 배치 및 빌드
```bash
cd ~/jetson_ros2_ws
source ~/ros2_base/install/setup.bash
colcon build --packages-select week09_mujoco_ros week07_vision_control
source install/setup.bash
```

### 2.2 실물 로봇 드라이버 + 카메라/YOLO 실행
PC와 **동일한 `ROS_DOMAIN_ID`**를 적용해야 통신됩니다. (터미널 2개 사용)

**Jetson 터미널 1 (로봇 드라이버 `arm_io`)**:
```bash
source ~/ros2_base/install/setup.bash
source ~/jetson_ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=<조별_Domain_ID>

ros2 run week09_mujoco_ros arm_io
```

**Jetson 터미널 2 (Top 카메라 + YOLO 인식)**:
*(Jetson에 Ultralytics가 설치된 venv가 있다면 해당 venv를 먼저 activate)*
```bash
source ~/ros2_base/install/setup.bash
source ~/jetson_ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=<조별_Domain_ID>

ros2 launch week07_vision_control object_detection.launch.py
```

---

## 3. 실물 연동 시 PC 터미널 실행

PC에서 학습된 `.venv`(SB3/PyTorch)와 ROS 2(`rclpy`)를 동시에 사용하려면 실행 전 아래 환경 변수를 적용합니다.
```bash
source /opt/ros/humble/setup.bash
cd ~/pc_sac_lab
source .venv/bin/activate
export PYTHONPATH=/opt/ros/humble/local/lib/python3.10/dist-packages:$PYTHONPATH
export ROS_DOMAIN_ID=<조별_Domain_ID>
export PYTHONDONTWRITEBYTECODE=1
```

### 3.1 토크 해제/활성화 및 수신 확인
```bash
# 토크 OFF (안전 정지 / 손으로 위치 확인)
ros2 service call /robot/set_torque std_srvs/srv/SetBool "{data: false}"

# 토크 ON (구동 준비)
ros2 service call /robot/set_torque std_srvs/srv/SetBool "{data: true}"

# 실시간 관절 상태 및 YOLO 인식 수신 확인
ros2 topic echo /real/joint_states --once
ros2 topic echo /vision/cube1/pixel --once
```

### 3.2 학습된 SAC 정책으로 실물 로봇 구동
```bash
# 1단계: 모터 안 움직이고 예측값만 로그로 확인 (안전 점검)
python3 deploy/real_policy_runner.py --run standard_z --model final --dry-run

# 2단계: 실제 로봇 구동 (토크 ON 상태에서 실행, 이상 시 Ctrl+C 후 토크 OFF)
python3 deploy/real_policy_runner.py --run standard_z --model final
```
*(대상 큐브/목표 큐브 클래스가 반대면 `--object-class cube2 --target-class cube1` 옵션 추가)*


---

### 실물 테스트 방법


1. 정책 파일 로드 테스트
   
```bash
cd ~/pc_sac_lab
python3 -c 'from week12_sac.env import PushEnv; from stable_baselines3 import SAC; env = PushEnv(); SAC.load("outputs/standard_z/policy_best.zip", env=env, device="cpu"); print("OK"); env.close()'
```

---

2. Jetson 터미널 3개로 실물 구동 (`ROS_DOMAIN_ID=3` 통일)

* **터미널 1 (로봇 드라이버)**:
  ```bash
  source ~/ros2_base/install/setup.bash && source ~/jetson_ros2_ws/install/setup.bash
  export ROS_DOMAIN_ID=3
  ros2 run week09_mujoco_ros arm_io
  ```
* **터미널 2 (카메라 + YOLO)**:
  ```bash
  source ~/ros2_base/install/setup.bash && source ~/jetson_ros2_ws/install/setup.bash
  export ROS_DOMAIN_ID=3
  ros2 launch week07_vision_control object_detection.launch.py
  ```
* **터미널 3 (정책 추론 + 제어)**:
  ```bash
  source ~/ros2_base/install/setup.bash && source ~/week7/.venv/bin/activate
  export ROS_DOMAIN_ID=3
  cd ~/pc_sac_lab

  # 1) 모터 정지 상태로 예측값만 먼저 확인
  python3 deploy/real_policy_runner.py --run standard_z --model best --dry-run

  # 2) 정상 확인되면 토크 ON 후 실제 구동 (위험 시 Ctrl+C -> 토크 OFF)
  ros2 service call /robot/set_torque std_srvs/srv/SetBool "{data: true}"
  python3 deploy/real_policy_runner.py --run standard_z --model best
  ```

