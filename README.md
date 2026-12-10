# 3조_embedded_system__repo

## 기여 부분
    - **김지윤**
        - 폴더, 파일 전체 구조 통합 및 구축
        - 호환성, 환경 문제 해소 및 병합
        - 전체 파이프라인 연결 ( yolo, policy, 로봇팔 )
    - **이석현**
        - yolo 모델 데이터셋 구축 및 학습
        - 리눅스 환경 상에서 코드 수정 및 디버깅 담당
        - config.yaml 의 최적 수치 조합 탐색
    - **원성범**
        - reward 함수 제작 및 ros2 policy 학습
        - config.yaml 수치 수정 근거 제공 기학습된 yolo 및 policy 재학습 없이 목표 달성
        - 기간별 과정, 전체적인 문서 및 오류 로그 기록

---

## [ 작동 되는 명령어 목록 : 순서대로 실행 ] 

source ~/ros2
가상환경 활성화 : source ~/week7/.venv/bin/activate
source ~/week7/.venv/bin/activate

yolo 데이터셋 확보 시작 코드 : PYTHONPATH=. python3 vision_train/yolo_dataset_tool.py --config vision_control/vision.yaml
yolo pine_tune 실행 코드 : PYTHONNOUSERSITE=1 PYTHONPATH=. python3 vision_train/yolo_finetune.py --config vision_control/vision.yaml

1. 기존에 켜둔 터미널들 전부 `Ctrl+C`로 종료 후 카메라 초기화
sudo systemctl restart nvargus-daemon

2. `runner.py` 실행
source ~/ros2_base/install/setup.bash
source ~/week7/.venv/bin/activate
cd ~/Desktop/tue_termProject
PYTHONNOUSERSITE=1 python3 runner.py

3. 토크 켜기, 끄기 (새 터미널에서 1번 실행)
source ~/ros2_base/install/setup.bash
ros2 topic pub --once /safety/torque_enable std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /safety/torque_enable std_msgs/msg/Bool "{data: false}"


---

## [ 기간별 과정 ]

- 2026-12-10
    - 로봇팔이 연결이 안되던 문제
        - 게임 패드에 있던 c to c선으로 연결하여 해결함.
    - 실물과 연동을 완료함.
    - 그러나 1번 큐브를 제대로 밀지도 못함.
        - 오류 발생 → 해결책 시행
            - flip-method 를 0, 1, 2, 3 전부해보며 카메라 각도 문제인지 체크해보았다.
                - 이게 아니였음
            - 손목을 바닥에 수평으로 뒀을 때는 손 끝으로 인식을 하는데, 옆으로 세우면 손 끝을 yolo가 인식을 못한다. 그런데 계속 90도로 돌아가면서 인식이 잘 안됐다.
                - 손목 초기 각을 1.5708 or -1.5708 로 고정해서 그 각도를 고정했다.
            - 손 끝을 자꾸 가린다. 위에 선 다발, 부속 장비가 가리기도 하고, 손 끝이 기울어지면서 위쪽 카메라에서 안 보이면 또 인식을 못 한다.
                - 손 끝은 yolo로 하지 않고 역기구학 계산값만 쓰도록 했다 → 실패
                - yolo의 confidence ( 임계값 ) 을 낮춰서 좀 관대하게 손 끝을 인식하게 했다.
            - 대각선으로 미는걸 못한다
                - config 수정
                    - runner.py의 rate 를 0.8로 해보았다.
                    - action_scale_m을 키워서 더 미는 힘을 크게 했다. ( 0.012으로 )
                    - eef_z를 0.008로 낮추었다.
                    - gripper를 0.1로 해서 좀 더 다물게 만들었다.
                    - 다 고치니 좌측에서 우측 대각선으로 미는건 된다.
                - 다 고쳐서 그리퍼를 아예 다물게 해도, 우측에서 좌측 대각선으로 미는게 안된다.
                    - 로그를 보니 밀기는 하는데, 이게 너무 약하게 밀어서 인식을 못한거다.
                    - action_scale_m를 0.020로 올리니까 이제 잘 된다.
                - 블록 대각선 배치 고치니까, 이제 블록 직선 배치가 안됐다. 그리퍼는 왼쪽에 배치했다.
                    - action_scale_m을 0.022로 올렸다.
                - 바닥을 자꾸 긁으며 그 곳에 갇히는 현상이 있었다.
                    - eef_z 하한을 살짝 높여서 손목의 위치가 절대 그 이하로 안 내려가게 했다.
                    - 갇히는 이유
                        
                        바닥을 긁으면서 제자리에 갇히는 이유는 **물리적 마찰**과 **`runner.py`의 제어 방식**이 겹쳐서 그렇습니다:
                        
                        1. **바닥 마찰 때문에 서보가 못 밀고 걸림**
                            - 그리퍼 끝이 바닥을 강하게 누르면 마찰력이 커져서, 서보 모터가 옆이나 앞으로 미는 힘을 이기지 못하고 그 자리에 물리적으로 걸려버립니다.
                        2. **`current_eef`가 제자리에 묶여서 같은 명령만 무한 반복됨**
                            - [runner.py]는 매 스텝 **현재 실제 서보 각도(`real_qpos`)** 에서 조금만 더 간 위치를 목표(`target_xyz`)로 보냅니다.
                            - 바닥에 걸려 `real_qpos`가 못 움직이면, 다음 스텝에도 여전히 같은 위치에서 똑같은 작은 목표값만 계속 보내므로 **스스로 빠져나오지 못하고 그 자리에서 계속 긁으며 갇히게 됩니다.**
                        3. **바닥에서 꺾여 IK 한계에 걸림**
                            - 바닥에 닿아 관절이 더 못 내려가면 IK(역기구학) 오차가 커져서 `runner.py`가 안전상 이동 명령을 무시하고 제자리에 멈추기도 합니다.
                        
                        그래서 **`eef_z` 하한(첫 번째 숫자)** 을 바닥에 절대 안 닿는 높이까지 올려주는 게 가장 확실합니다.
                        

- 2026-12-8, 10
    - 파일 구조를 직관적으로 정리하고, 환경 호환 문제를 해결함.
    - 파일 구조를 간결하게 정리한 것에서 큰 효용을 보았다.
        - 드라이브에 백업하는 속도가 빨라짐.
        - 작업이 단순해짐

<<<<<<< HEAD
- 2026-12-08
    - AI를 기반으로 수업 자료들을 엮어서 구성하니 겪은 난관
        - 폴더 구조를 깔끔하게 만들었어야 했다. pc용, jetson용으로 나눈 뒤에 즉흥으로 jetson에서만 파일을 단독으로 이용해서 하려하니 문제가 생겼다. 파일 경로가 난잡해졌다.
            - 소프트웨어 공학적으로 매우 난잡했다. 인간이 이해하기 난잡하게 그냥 버그를 고치기 위해 덕지덕지 붙이는 식으로 수정이 되어갔고 나중에는 이해가 거의 불가능했다.
        - 그리고 뭔가 변조가 생겨서 문제가 생긴 것 같다.
        - 폴더, 파일의 용도가 공유가 어려웠다.
            - 애초에 코드 전체를 구성한 나도 AI로 했기에 어떤 폴더, 파일이 어떤 역할을 하는 지 몰랐다. 그래서 탐색, 디버깅에 어려움을 겪었다.
            - 바로 각 파일이 어떤 역할을 하는지 명확히 공유하기가 어려웠다.
            - 그러니까 협업이 불가능했다. 그냥 AI를 들고있는 내가 CLI에 넣고 받아서 붙이고 외에 상황 공유도 불가능했고, 그냥 나 혼자만 할 수 있었고 그것도 제대로 안 됐다.
        - 파일들의 역할, 어디까지 문제가 고쳐졌는 지 ( 환경 문제, 호환성 문제, 라이브러리 문제 ) 파악이 어려웠다. 로그 복붙 반복으로는 고치기 어려웠다.
            - AI가 생성했지만, 그것들을 차근차근 보면서 디버깅을 하고 이해를 해야한다.
    - Jetson이라는 환경 ( 제한된 사용 )이 있어야만 실습을 진행할 수 있어서 그것도 어려웠다. 미리 뭔가 디버깅을 하거나 할 수 없었으니까.
    - 원래는 교안에서 코드를 복사해서 붙여넣는 식으로 했는데 이번에는 로봇팔, policy, jetson의 카메라를 연결해야했기에 새로운 실행 코드를 py로 짜서 넣고, 그것을 실행하기 위한 가이드를 생성해서 했는데 계속 중간중간 오류가 나거나 어디서 걸려서 난감했다.
    - 오류 원인 파악의 어려움
        - 하드웨어적으로 로봇 팔이 인식이 안된다는 원인인 것으로 보였다.
        - 그러나 코드에 대한 신뢰가 떨어지니, ‘정말 그것만이 원인일까?’라는 의문이 생겨서 하드웨어적인 원인 하나로 100% 특정짓기가 어려웠다.
=======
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

>>>>>>> b8b259d38afac8968cfc43b70710c98bb1cc1adc
