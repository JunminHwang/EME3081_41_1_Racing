"""Path planning interface: replace the stub without changing the contract."""

import math
import os
from config import WHEELBASE, MAX_STEER
from reference_path import ReferencePath

# ---------------------------------------------------------------------------
# 코스 데이터 (CARLA 월드 좌표, m) - 공지사항 '사전 공지 데이터' 기준
# ---------------------------------------------------------------------------
PP_OBSTACLE_TAGS = {
    1: (84.0, -59.4),     # 태그 1: 동쪽 세로 직선
    2: (60.71, -67.66),   # 태그 2: 남쪽 반환 구간 (커브 바로 옆)
    3: (-5.625, 24.0),    # 태그 3: 북서쪽 가로 직선
    4: (64.975, 24.0),    # 태그 4: 북동쪽 가로 직선 (커브 바로 옆)
}
PP_OBSTACLES = tuple(PP_OBSTACLE_TAGS[t] for t in sorted(PP_OBSTACLE_TAGS))   # 전체 4곳

# ---------------------------------------------------------------------------
# 이번 주행에서 피할 태그 고르기 (환경변수 RACING_OBSTACLES)
#   설정 안 함      → 4곳 모두 피함 (가장 안전한 기본값)
#   "1,3"          → 태그 1, 3만 피하고 나머지 자리는 직진
#   "none"         → 아무것도 피하지 않음 (장애물 없는 연습용)
# 주행 중에는 장애물을 감지할 수 없으므로, 실제로 놓인 태그를 출발 전에 정확히
# 지정해야 한다. 잘못 지정하면 충돌한다. 모르면 설정하지 말 것.
# ---------------------------------------------------------------------------
PP_TAGS_ENV = "RACING_OBSTACLES"


def pp_active_tags(text=None):
    """환경변수(또는 text) 값을 읽어 피할 태그 번호 튜플을 돌려준다. 잘못된 값이면 에러."""
    if text is None:
        text = os.environ.get(PP_TAGS_ENV)
    if text is None or not text.strip():
        return tuple(sorted(PP_OBSTACLE_TAGS))
    if text.strip().lower() in ("none", "0", "off"):
        return ()
    tags = []
    for part in text.replace(" ", "").split(","):
        if not part.isdigit() or int(part) not in PP_OBSTACLE_TAGS:
            raise ValueError(f"{PP_TAGS_ENV}={text!r}: use tag numbers 1-4 separated by commas, or 'none'")
        if int(part) not in tags:
            tags.append(int(part))
    return tuple(sorted(tags))


def pp_active_obstacles(text=None):
    """선택된 태그의 장애물 좌표 튜플."""
    return tuple(PP_OBSTACLE_TAGS[t] for t in pp_active_tags(text))
PP_ROAD_HALF_WIDTH = 4.0          # 도로 폭 8 m의 절반. 기준 경로가 도로 중앙이라고 가정 (CARLA에서 확인 필요)

# ---------------------------------------------------------------------------
# 차량·장애물 크기 (m)
# ---------------------------------------------------------------------------
PP_VEHICLE_HALF_WIDTH = 0.60      # ERP42 폭 1.20 m의 절반
PP_VEHICLE_HALF_LENGTH = 1.04     # ERP42 길이 2.08 m의 절반 (PP_HOLD 정할 때 참고한 값)
PP_OBSTACLE_HALF_WIDTH = 0.61     # 바리케이드 긴 방향 1.215 m의 절반. 도로를 '가로질러' 놓임
PP_OBSTACLE_HALF_DEPTH = 0.19     # 바리케이드 두께 0.372 m의 절반. 진행 방향 쪽 크기

# ---------------------------------------------------------------------------
# 튜닝 값
# ---------------------------------------------------------------------------
PP_SAFETY_MARGIN = 0.50           # 차체 ↔ 장애물/도로 끝 사이에 꼭 남길 여유 (m)
PP_TRACKING_MARGIN = 0.50         # 제어기가 경로를 정확히 못 따라갈 때를 대비한 추가 여유 (m)
PP_HOLD = 3.0                     # 장애물 앞뒤 ±3 m 동안은 비켜간 상태 유지 (차 반길이 + 장애물 반두께 + 여유)
PP_RAMP = 10.0                    # 비켜가기/복귀에 쓰는 거리 (m). 짧을수록 급한 S자 → 곡률 증가
PP_KAPPA_LIMIT = 0.8 * math.tan(MAX_STEER) / WHEELBASE
#   최대 허용 곡률 = 차량이 돌 수 있는 최대 곡률(tan20°/1.023 ≈ 0.356)의 80 %
#   → 약 0.285 1/m, 최소 회전 반경 약 3.5 m
PP_SIDE_WINDOW = 12.0             # 비켜갈 방향을 정할 때 장애물 앞뒤 ±12 m의 커브 방향을 본다


def _pp_arc_gap(path, s_a, s_b):
    """폐곡선 위에서 두 위치 사이의 부호 있는 거리 (s_a - s_b).

    한 바퀴 끝과 시작이 이어지므로, 결과를 -길이/2 ~ +길이/2 범위로 맞춘다.
    예) 둘레 100 m에서 s_a = 1, s_b = 99 → +2 m (바로 앞)
    """
    return (s_a - s_b + path.length / 2) % path.length - path.length / 2


def _pp_weight(gap):
    """장애물까지 경로 거리 gap에 따른 '비켜가는 정도' (0 ~ 1).

    |gap| ≤ PP_HOLD           → 1   (완전히 비켜간 상태)
    PP_HOLD < |gap| < +RAMP   → 1 → 0 으로 코사인 곡선처럼 부드럽게 감소
    그 밖                      → 0   (기준 경로 그대로)
    코사인을 쓰는 이유: 시작·끝에서 기울기가 0이라 경로가 꺾이지 않는다.
    """
    a = abs(gap)
    if a <= PP_HOLD:
        return 1.0
    if a >= PP_HOLD + PP_RAMP:
        return 0.0
    return 0.5 * (1.0 + math.cos(math.pi * (a - PP_HOLD) / PP_RAMP))


def _pp_max_offset():
    """차체가 도로 밖으로 나가지 않는 최대 옆 이동량 (m).

    도로 반폭 4.0 - 차 반폭 0.6 - 여유 0.5 = 2.9 m
    """
    return PP_ROAD_HALF_WIDTH - PP_VEHICLE_HALF_WIDTH - PP_SAFETY_MARGIN


def _pp_obstacle_targets(path, obstacles):
    """장애물마다 (경로상 위치 s, 목표 옆 이동량 d)를 계산한다.

    목표 이동량 크기 = 장애물 반폭 + 차 반폭 + 안전 여유 + 추종 여유
                    = 0.61 + 0.60 + 0.50 + 0.50 = 2.21 m
    """
    needed = PP_OBSTACLE_HALF_WIDTH + PP_VEHICLE_HALF_WIDTH + PP_SAFETY_MARGIN + PP_TRACKING_MARGIN
    limit = _pp_max_offset()
    targets = []
    for ox, oy in obstacles:
        # 장애물을 경로에 수직으로 투영: 가장 가까운 경로 점, 그 점의 방향(yaw), 위치 s, 거리
        qx, qy, yaw, _, s, dist = path.project(ox, oy)
        if dist > PP_ROAD_HALF_WIDTH:
            continue  # 도로 밖에 있는 장애물은 무시 (다른 맵의 좌표 등)
        # e_o: 장애물이 경로 중심에서 왼쪽(+)/오른쪽(-)으로 얼마나 치우쳐 있는지
        e_o = -math.sin(yaw) * (ox - qx) + math.cos(yaw) * (oy - qy)
        if abs(e_o) > 0.3:
            # 한쪽으로 치우친 장애물 → 반대쪽(넓은 쪽)으로 비켜간다
            sides = (-1.0 if e_o > 0 else 1.0,)
        else:
            # 가운데 놓인 장애물 → 근처 커브의 '안쪽'을 먼저 시도
            #   (이동 거리가 짧고, 비켜가는 곡선이 커브와 자연스럽게 이어짐)
            # 곡률 kappa > 0 이면 왼쪽으로 도는 커브 → 안쪽은 왼쪽(+)
            turn = sum(path.kappa[i] for i in range(path.n)
                       if abs(_pp_arc_gap(path, path.s[i], s)) <= PP_SIDE_WINDOW)
            first = 1.0 if turn >= 0 else -1.0
            sides = (first, -first)   # 안 되면 반대쪽도 시도
        chosen = None
        for side in sides:
            target = e_o + side * needed
            if abs(target) <= limit:   # 도로 안에서 가능한 쪽만 선택
                chosen = target
                break
        if chosen is None:
            raise ValueError(f"Obstacle at ({ox}, {oy}) cannot be passed on this road width")
        targets.append((s, chosen, e_o))

    # 장애물 두 개의 '비켜가는 구간'이 겹치면 같은 쪽으로 피해야 한다.
    # (좁은 구간에서 왼쪽→오른쪽 지그재그는 차가 못 돈다)
    targets.sort()
    for k in range(1, len(targets)):
        s_prev, t_prev, _ = targets[k - 1]
        s_k, t_k, e_k = targets[k]
        if abs(_pp_arc_gap(path, s_k, s_prev)) < 2 * (PP_HOLD + PP_RAMP) and t_prev * t_k < 0:
            forced = e_k + math.copysign(needed, t_prev)   # 앞 장애물과 같은 쪽으로 강제
            if abs(forced) > limit:
                raise ValueError("Obstacles too close together to pass on one side")
            targets[k] = (s_k, forced, e_k)
    return [(s, t) for s, t, _ in targets]


def plan_path(points, obstacles=None):
    """기준 경로 points를 받아 장애물을 피하는 새 경로를 돌려준다.

    입력 : 주행 순서대로 정렬된 (x, y) 튜플 (CARLA 월드 좌표, m). 수정하지 않는다.
    출력 : 같은 순서·같은 출발점의 (x, y) 리스트, 폐곡선.
    obstacles : 피할 장애물 중심 좌표 목록. () 를 주면 기준 경로를 그대로 반환.
                생략하면 환경변수 RACING_OBSTACLES로 고른 태그를 피한다 (기본: 4곳 모두).
    """
    if obstacles is None:
        obstacles = pp_active_obstacles()
        tags = pp_active_tags()
        print(f"[path_planner] avoiding obstacle tags: {', '.join(map(str, tags)) or 'none'}")
    # ReferencePath: 각 점의 누적 거리 s, 방향 yaw, 곡률 kappa를 계산해 주는 공통 클래스
    path = ReferencePath(points)
    targets = _pp_obstacle_targets(path, obstacles)
    planned = []
    for i, (x, y) in enumerate(path.points):
        # 이 점에서의 옆 이동량 d 계산.
        # 장애물 하나면 d = weight × 목표값.
        # 여러 장애물 구간이 겹치면 단순히 큰 값을 고르면 경계에서 경로가 꺾이므로
        # '부드러운 합치기'를 쓴다:
        #   전체 비켜가는 정도 W = 1 - Π(1 - w_i)   (0~1, 매끄러움)
        #   목표값            T = Σ w_i·T_i / Σ w_i  (가중 평균)
        #   d = W × T
        free, w_sum, wt_sum = 1.0, 0.0, 0.0
        for s_o, target in targets:
            w = _pp_weight(_pp_arc_gap(path, path.s[i], s_o))
            free *= 1.0 - w
            w_sum += w
            wt_sum += w * target
        offset = (1.0 - free) * wt_sum / w_sum if w_sum > 0 else 0.0
        # 왼쪽 법선 방향 (-sin yaw, cos yaw) 으로 offset만큼 이동
        yaw = path.yaw[i]
        planned.append((x - math.sin(yaw) * offset, y + math.cos(yaw) * offset))

    # 만든 경로를 스스로 검사해서 문제가 있으면 콘솔에 경고 출력
    # (주행을 막지는 않는다. 테스트에서는 실패로 잡는다)
    report = check_planned_path(points, planned, obstacles)
    if not report["ok"]:
        print(f"[path_planner] WARNING: planned path failed checks: {report}")
    return planned


def _pp_rect_distance(px, py, ox, oy, yaw):
    """점 (px, py)에서 바리케이드(직사각형)까지의 최단 거리 (m). 안에 있으면 0.

    yaw는 장애물 위치의 도로 방향. 바리케이드는 도로를 가로질러 놓이므로
      도로 방향(along)  쪽 반크기 = PP_OBSTACLE_HALF_DEPTH (0.19)
      도로 수직(across) 쪽 반크기 = PP_OBSTACLE_HALF_WIDTH (0.61)
    """
    c, s = math.cos(yaw), math.sin(yaw)
    along = c * (px - ox) + s * (py - oy)        # 장애물 기준 도로 방향 좌표
    across = -s * (px - ox) + c * (py - oy)      # 장애물 기준 도로 수직 좌표
    da = max(abs(along) - PP_OBSTACLE_HALF_DEPTH, 0.0)
    dc = max(abs(across) - PP_OBSTACLE_HALF_WIDTH, 0.0)
    return math.hypot(da, dc)


def check_planned_path(reference_points, planned, obstacles=PP_OBSTACLES):
    """만든 경로가 안전 기준을 지키는지 측정한다 (plan_path와 테스트에서 사용).

    반환값 (dict):
      min_clearance : 차 옆면(중심 ± 반폭)과 장애물 사이 최소 간격 [m]
                      → PP_SAFETY_MARGIN(0.5) 이상이어야 통과
      max_offset    : 기준 경로에서 가장 많이 벗어난 거리 [m]
                      → _pp_max_offset()(2.9) 이하여야 통과 (도로 이탈 방지)
      max_kappa     : 새 경로의 최대 곡률 [1/m]
                      → PP_KAPPA_LIMIT(약 0.285) 이하여야 통과 (차가 돌 수 있는지)
      ok            : 세 조건을 모두 만족하면 True
    주의: 차를 '폭만 있는 점'으로 근사한 검사다. 실제 주행 확인은 CARLA에서 한다.
    """
    ref = ReferencePath(reference_points)
    plan = ReferencePath(planned)

    # 1) 장애물 간격: 새 경로의 각 구간을 5등분한 점마다 장애물까지 거리 측정
    min_clear = math.inf
    for ox, oy in obstacles:
        _, _, yaw, _, _, dist = ref.project(ox, oy)
        if dist > PP_ROAD_HALF_WIDTH:
            continue
        for i in range(plan.n):
            x0, y0 = plan.points[i]
            x1, y1 = plan.points[(i + 1) % plan.n]
            for k in range(5):
                t = k / 5
                d = _pp_rect_distance(x0 + t * (x1 - x0), y0 + t * (y1 - y0), ox, oy, yaw)
                min_clear = min(min_clear, d - PP_VEHICLE_HALF_WIDTH)

    # 2) 도로 이탈: 새 경로의 각 점이 기준 경로(도로 중앙)에서 얼마나 떨어졌는지
    max_off = 0.0
    prev = None
    for x, y in plan.points:
        _, _, _, _, prev, dist = ref.project(x, y, prev)
        max_off = max(max_off, dist)

    # 3) 곡률: 새 경로에서 가장 급한 곳
    max_kappa = max(abs(k) for k in plan.kappa)

    ok = (min_clear >= PP_SAFETY_MARGIN - 1e-9
          and max_off <= _pp_max_offset() + 1e-9
          and max_kappa <= PP_KAPPA_LIMIT)
    return {"min_clearance": min_clear, "max_offset": max_off, "max_kappa": max_kappa, "ok": ok}

