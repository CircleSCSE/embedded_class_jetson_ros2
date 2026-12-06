# PC 실물 배포 폴더 (`deploy/`)

PC에서 학습된 SAC 정책(`../outputs/<run>/policy_final.zip`)을 불러와 실물 로봇과 ROS 2로 연결하는 실행 코드를 두는 곳입니다.

## 추가할 파일
1. `calibration.yaml`: 작업판 기준점 `(0.270, 0.000)` 및 바닥 Z 오프셋 보정값
2. `vision_to_base.py`: 카메라 픽셀 좌표를 `base_link` 미터(m) 좌표로 변환
3. `real_policy_runner.py`:
   - `/real/joint_states` 및 카메라 큐브 좌표 수신
   - `week12_sac`과 동일한 형식의 Observation 조립
   - `SAC.load()` / `model.predict(obs, deterministic=True)` 추론
   - `models/` 기준 IK 계산 후 `/joint_targets` 발행
