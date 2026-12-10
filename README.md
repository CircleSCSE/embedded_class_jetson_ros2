# [ 3조_embedded_system__repo ]

## [ 작업 과정 날짜별 기록 : Issue로 기록 ]

* [2026_12_01 : issue #1](https://github.com/CircleSCSE/embedded_class_jetson_ros2/issues/1) / reward 가량 및 policy 학습 완료, AI기반 파이프라인 구축 시도 및 실패
* [2026_12_08 : issue #2](https://github.com/CircleSCSE/embedded_class_jetson_ros2/issues/2) / 폴더 구조 단순화 및 환경, 호환성 문제 해결 시도
* [2026_12_10 : issue #3](https://github.com/CircleSCSE/embedded_class_jetson_ros2/issues/3) / 폴더 구조 단순화 및 환경, 호환성 문제 해결 완료 및 yolo 재학습 완료, config.yaml 수정을 통한 실물 구동 완료


* [전체 에러 및 디버깅 로그](https://github.com/CircleSCSE/embedded_class_jetson_ros2/blob/main/error_n_debug_log)
## [ 기여 부분 ]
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
  
## [ tue_termProject : root 폴더 구조 ] 

```text
tue_termProject/
├── config.yaml                          # SAC 학습·제어·작업공간 전체 설정
├── requirements.txt                     # 실행 환경 패키지 목록
├── runner.py                            # 실물 로봇 통합 실행기 (카메라 + YOLO + 팔 제어 + SAC)
│
├── arm_control/                         # 로봇 팔(Feetech 서보) 제어 모듈
│   ├── hardware_interface.py            # 서보 시리얼 통신 및 관절 변환
│   ├── joint_controller.py              # ROS 2 관절 제어 노드
│   └── joints.yaml                      # 서보 ID, 방향, 영점, 각도 제한, 속도 설정
│
├── vision_control/                      # 비전(Topcam + YOLO) 실행 모듈
│   ├── top_camera_publisher.py          # ROS 2 카메라 퍼블리셔 노드
│   ├── yolo_object_detector.py          # ROS 2 YOLO 추론 노드
│   ├── vision_common.py                 # 카메라 오픈(CSI/USB) 및 추론 공통 함수
│   ├── vision.yaml                      # 카메라·클래스·추론 설정
│   ├── vision_pose_best.pt              # 학습된 YOLO Pose 가중치
│   └── vision_pose_best.vision.json     # 모델 클래스/입력 규격 메타데이터
│
├── vision_train/                        # YOLO 데이터 수집 및 파인튜닝
│   ├── yolo_dataset_tool.py             # 데이터셋 수집·라벨링 도구
│   ├── yolo_finetune.py                 # YOLO Pose 학습 스크립트
│   ├── yolo_pose_live.py                # 실시간 YOLO 테스트 스크립트
│   ├── yolo11n-pose.pt                  # 사전학습 기본 가중치
│   ├── requirements-training.txt        # 학습용 패키지 목록
│   ├── datasets/                        # 수집된 이미지·라벨 데이터셋
│   ├── runs/                            # YOLO 학습 로그 및 체크포인트
│   └── week07_vision_control/           # 학습 결과 모델 저장 폴더
│
├── week12_sac/                          # SAC 강화학습 환경·학습·평가
│   ├── env.py                           # MuJoCo 기반 환경 (IK/FK, 접촉 판정)
│   ├── observation.py                   # 38차원 관측 벡터 생성
│   ├── reward.py                        # 보상 함수
│   ├── reward_baseline.py               # 기본 보상 함수 백업
│   ├── train.py                         # SAC 학습 스크립트
│   ├── evaluate.py                      # 시뮬레이션 평가 스크립트
│   ├── inspect_environment.py           # 환경 점검 스크립트
│   ├── visualization.py                 # 시각화 유틸리티
│   └── visualize.py                     # 평가 결과 시각화 실행
│
├── models/                              # MuJoCo 시뮬레이션 모델
│   ├── physicai_arm.xml
│   ├── push_scene.xml
│   ├── robot.xml
│   └── assets/                          # 로봇/그리퍼 STL 메쉬 파일들
│
├── outputs/                             # SAC 학습 완료 정책
│   └── policy_best.zip
│
└── runs/                                # 실행/학습 결과 로그
    └── pose/
```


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

## [ 회고 ]

<div align="center">
<img src="https://github.com/user-attachments/assets/ad6ebfae-8270-4f3c-a693-8017ff3c153e" width="700" alt="공중다리">
<p><em>[그림] 이 팀프로젝트의 회고를 대표하는 이미지 </em></p>
</div>

- 하나씩 고쳤기에 팀원과의 협업이 가능했다. AI를 갖고 혼자 했을 때는 공유가 거의 불가능했다. 왜냐면 나도 잘 모르니까. 지시를 하려해도 아는게 있어야 하지. 하나씩 고치고, 천천히 같이 내역을 보며 각자의 해결책을 제시하니 어쩔 때는 누가 진전에 도움이 되는 의견을 내어서 적용해서 진행이 나아가기도 했고, 어쩔 때는 내가 낸 의견과 솔루션이 효과를 발하기도 했다.
    - 1명이라도 없었다면 더 오래걸리거나, 쉽지 않았을 것이다.
    - 마치 아래와 같은 다리의 판자로 비유할 수 있겠다. 어떤 부분에서는 A가 특정 부분에 판자를 댈 능력이 있어서 건너게 해주고, 어떤 부분에서는 C가 건너게 해준다. B도 마찬가지이고.
        - A가 시작 부분을 댈 수 있어도, 그 뒤를 댈 수 없다면 건널 수 없다.
        - B가 중간, C가 끝부분을 댈 수 있어도 A가 시작을 대주지 않으면 그 곳에 판자를 올릴 기회도 얻을 수 없다.

- 내가 팀원들보다 잘 못한다는 것을 받아들이고, AI 슬롭 ( 사실 대단할 정도로 노력도 안 했지만, 내가 짜서 그것에 대해 조금 고집이 있던 ) 폴더 구조는 버리고, 팀원이 바닥부터 단순하게 구축한 구조에서 차근차근 AI의 도움을 받아 하나씩 디버깅을 했기 때문에 해결할 수 있었다.
    - 만약 전체를 주고 또 AI에게 전체 틀을 고치라 했으면 재사용성, DIP 온갖 소웨공 원칙을 위배하는 선택을 하게 되었을 것이다.
        - 그것은 매우 유혹이 강하다. 전혀 생각할 필요가 없으니까.
        - 시험 기간이고, 그냥 빨리 끝내고 마무리 짓고 집에 가고 싶고, 그냥 잘 안되어서 짜증나고 스트레스 받을 때는 아주 쉽고 단순한 해결책을 바로 옆에 두고 자제하기 어려운 법이다.
        - 그러나 마구잡이로 그렇게 하면 오히려 전체 구조가 망가지고, 오히려 더 오래 걸리고, 무엇보다 팀원 사이의 협업이 불가능해지고, 진행이 누적이 안되고 0 아니면 100이 되는 문제가 생긴다는 것을 깨달았다.
  
            
- 파일 구조, 폴더를 단순하게 짜는 것이 중요하다.
    - 그리고 단순히 AI로 에러 주고 고치라는거 고치는 식으로 왔다갔다 해서는 시간 안에 그걸 못할 수 있다.
    - 내가 이해가 없는 상태로 구성하라고 하면 복잡하고, 꼬여있게 짜준다. 돌아가기는 하지만 소프트웨어 공학적으로 엉망인 것을 준다 ( 디버깅, 직접 구조 파악, 심지어 터미널 상에서 실행할 때 경로를 찾아가는 것조차 ). 이렇게 되면 하나만 막혀도 전체가 막히고, 그것을 분리하기도 힘들고, 일부를 테스트 하는 것도 어려웠다. 왜냐면 어떤 파일이 어떤 작동을 하는 지 모르니까.
        - 그러나 문제를 관찰하며, Step_by_Step으로 상황을 하나하나 쪼개어서 하나씩 묻고 해결해나가는 것에는 AI가 유용하다. 빠른 해결책 검색 보조자 역할로 말이다.
