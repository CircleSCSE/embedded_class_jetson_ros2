"""Design the reward from the positions before and after one action."""

import numpy as np


def _behind_point(green_xy: np.ndarray, blue_xy: np.ndarray, offset: float = 0.03) -> np.ndarray:
    """Return the staging point behind the green cube along the push direction."""
    # 1) 초록 큐브 -> 파랑 큐브 방향 벡터 구하기 (밀어야 할 방향)
    direction = blue_xy - green_xy

    # 2) np.linalg.norm: 벡터의 길이(두 점 사이의 유클리드 직선 거리)를 구함
    norm = float(np.linalg.norm(direction)) # 뺀 두 변수 사이의 유클리드 거리 구함.

    # 안전장치: 두 큐브가 완전히 겹쳐 거리가 0에 가까우면 0으로 나누기 에러 방지
    if norm < 1e-8:
        return green_xy

    # 3) (direction / norm): 방향 벡터를 자기 길이로 나누어 '길이 1짜리 단위 방향 벡터'로 만듦 -> 단위 벡터로 만든다.
    #    초록 큐브 중심에서 밀기 방향의 반대쪽(-)으로 offset(0.03 m = 3 cm)만큼 뒤로 간 '준비점' 반환
    return green_xy - offset * (direction / norm)


def week12_reward(step: dict) -> tuple[float, dict[str, float]]:
    """Return the total reward and the scores that make up that total.

    before / after contain eef_xyz (gripperframe), tip_xyz (moving_fingertip),
    green_xyz and blue_xyz (cube centers). All are XYZ arrays in base_link,
    in meters. Action is the normalized XYZ request, not displacement.
    success and failure are booleans determined by the environment.
    """
    # TODO 1 — step의 before·after 좌표로 유도하고 싶은 행동에 점수를 준다.
    #
    # [유도하려는 행동 (한 문장)]
    # 손끝(tip_xyz)을 초록 큐브와 준비점 사이의 선에서, 초록큐브로 부터 0.03 미터 떨어진 부분으로 보낸다.
    # 초록 큐브를 파랑 큐브 방향으로 밀어 두 큐브를 접촉시킨다.

    # 행동(1 Step) 실행 직전(before)과 직후(after)의 좌표 묶음 꺼내기
    before = step["before"]
    after = step["after"]

    # ------------------------------------------------------------------
    # 1. reach_behind (준비점 접근 보상)
    # - [:2]를 붙이는 이유: (x, y, z) 3차원 좌표 중 바닥 평면인 (x, y)만 사용하기 위함
    # - 행동 전후 손끝과 뒤쪽 3 cm 준비점 사이의 거리 변화를 계산
    # - (전 거리 - 후 거리): 가까워지면 +, 멀어지면 -
    # - 계수 20.0 이유: 1 Step 최대 이동이 0.008 m(8 mm)로 작으므로, 최대 +0.16점 수준으로 키움
    # ------------------------------------------------------------------
    behind_before = _behind_point(before["green_xyz"][:2], before["blue_xyz"][:2]) 
    behind_after = _behind_point(after["green_xyz"][:2], after["blue_xyz"][:2])
    dist_behind_before = float(np.linalg.norm(before["tip_xyz"][:2] - behind_before))
    dist_behind_after = float(np.linalg.norm(after["tip_xyz"][:2] - behind_after))
    reach_behind = 20.0 * (dist_behind_before - dist_behind_after)

    # ------------------------------------------------------------------
    # 2. push (큐브 밀기 보상)
    # - 초록 큐브와 파랑 큐브 중심 사이의 XY 거리가 줄어들수록 +점수
    # - 계수 45.0 이유: 손끝만 뒤에 대고 멈추는 것보다 '실제로 미는 행동'에 더 큰 보상을 주기 위함
    # ------------------------------------------------------------------
    dist_cubes_before = float(np.linalg.norm(before["green_xyz"][:2] - before["blue_xyz"][:2])) # 이전 거리
    dist_cubes_after = float(np.linalg.norm(after["green_xyz"][:2] - after["blue_xyz"][:2])) # 이후 거리
    push = 45.0 * (dist_cubes_before - dist_cubes_after)

    # ------------------------------------------------------------------
    # 2.5 z_align (Z축 밀기 높이 유지 보상 — 허공 주행 방지)
    # - eef_xyz[2]가 밀기 적정 높이(push_height_m = 0.0125 m)에 가까워질수록 +점수
    # - 현재 높이가 적정 높이에서 벗어나 허공에 떠 있으면 지속 감점
    # ------------------------------------------------------------------
    target_eef_z = 0.0125
    z_err_before = abs(float(before["eef_xyz"][2]) - target_eef_z)
    z_err_after = abs(float(after["eef_xyz"][2]) - target_eef_z)
    z_align = 15.0 * (z_err_before - z_err_after) - 2.0 * z_err_after

    # ------------------------------------------------------------------
    # 3. success / failure / time (종료 및 시간 비용)
    # - success (+20.0): 두 큐브가 접촉하면 큰 보상 (접촉 없이 점수만 버는 꼼수 방지)
    # - failure (-10.0): 큐브가 작업대 범위를 벗어나면 감점
    # - time    (-0.05): 매 Step 소폭 감점하여 시간 끌기 방지 (너무 크면 장외 자폭 유도하므로 작게 설정)
    # ------------------------------------------------------------------
    success = 20.0 if step["success"] else 0.0
    failure = -10.0 if step["failure"] else 0.0
    time = -0.05

    terms = {
        "reach_behind": reach_behind,
        "push": push,
        "z_align": z_align,
        "success": success,
        "failure": failure,
        "time": time,
    }
    return float(sum(terms.values())), terms
