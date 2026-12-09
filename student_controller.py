"""ERP42 Racing — single-file student controller. Copy into serial_gateway as-is."""
from __future__ import annotations

import argparse
import csv
import math
import os
import statistics
import time
from bisect import bisect_right
from pathlib import Path

# ============================================================================
# 01 SHARED CONFIGURATION (team agreement)
# ============================================================================

STANLEY_K = 1.65
TARGET_SPEED = 15.28   # m/s; conservative baseline, not racing speed
SPEED_KP = 0.8

WHEELBASE = 1.023
MAX_STEER = math.radians(20.0)
SOFTENING = 0.1
EPS = 1e-8


# ============================================================================
# 02 REFERENCE PATH GEOMETRY (shared)
# ============================================================================

def clip(value, lo, hi):
    return max(lo, min(hi, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def load_xy(filename):
    points = []
    with open(filename, encoding="utf-8-sig", newline="") as f:
        for line, row in enumerate(csv.reader(f), 1):
            if not row or not any(cell.strip() for cell in row):
                continue
            if len(row) < 2:
                raise ValueError(f"CSV line {line}: expected x,y")
            if not points and row[0].strip().lower() in ("x", "x_m") and row[1].strip().lower() in ("y", "y_m"):
                continue
            points.append((float(row[0]), float(row[1])))
    return tuple(points)


class ReferencePath:
    """Closed polyline with vertex arc length, tangent and signed curvature."""
    def __init__(self, points):
        clean = []
        for x, y in points:
            if not (math.isfinite(x) and math.isfinite(y)):
                raise ValueError("Non-finite path point")
            if not clean or math.dist(clean[-1], (x, y)) > EPS:
                clean.append((x, y))
        if len(clean) > 1 and math.dist(clean[0], clean[-1]) <= EPS:
            clean.pop()
        self.points = tuple(clean)
        self.n = len(clean)
        if self.n < 3:
            raise ValueError("Closed path needs at least three points")
        segments = []
        arc = [0.0]
        for i, (x, y) in enumerate(clean):
            nx, ny = clean[(i + 1) % self.n]
            dx, dy = nx - x, ny - y
            ds = math.hypot(dx, dy)
            segments.append((dx, dy, ds))
            arc.append(arc[-1] + ds)
        self.segments = tuple(segments)
        self.s = tuple(arc)  # n+1 entries; last is total length
        self.length = arc[-1]
        if segments[-1][2] > 5 * statistics.median(d[2] for d in segments[:-1]):
            raise ValueError("Endpoints too far apart for a closed loop")
        yaw, raw = [], []
        for i in range(self.n):
            ax, ay, la = segments[(i-1) % self.n]
            bx, by, lb = segments[i]
            tx, ty = ax/la + bx/lb, ay/la + by/lb
            chord = math.hypot(ax+bx, ay+by)
            if math.hypot(tx, ty) < EPS or chord < EPS:
                raise ValueError("Path contains a reversal")
            yaw.append(math.atan2(ty, tx))
            raw.append(2*(ax*by-ay*bx)/(la*lb*chord))
        self.yaw = tuple(yaw)
        self.kappa = tuple((raw[(i-1)%self.n]+2*raw[i]+raw[(i+1)%self.n])/4 for i in range(self.n))

    def project(self, x, y, prev_s=None):
        """Return (qx, qy, yaw, kappa, s, distance) on the same path."""
        best = None
        for i, (dx, dy, ds) in enumerate(self.segments):
            if prev_s is not None:
                diff = (self.s[i]+0.5*ds-prev_s+self.length/2)%self.length-self.length/2
                if abs(diff) > 10.0+0.5*ds:
                    continue
            px, py = self.points[i]
            t = clip(((x-px)*dx+(y-py)*dy)/(ds*ds), 0.0, 1.0)
            qx, qy = px+t*dx, py+t*dy
            d2 = (qx-x)**2+(qy-y)**2
            if best is None or d2 < best[0]:
                best = (d2, i, t, qx, qy)
        if best is None:
            raise RuntimeError("No path segment found")
        d2, i, t, qx, qy = best
        j = (i+1)%self.n
        yaw = wrap(self.yaw[i]+t*wrap(self.yaw[j]-self.yaw[i]))
        kappa = (1-t)*self.kappa[i]+t*self.kappa[j]
        s = (self.s[i]+t*self.segments[i][2])%self.length
        return qx, qy, yaw, kappa, s, math.sqrt(d2)

    def interpolate(self, values, s):
        """Periodic linear interpolation of one scalar per path vertex."""
        if len(values) != self.n:
            raise ValueError("Expected one value per vertex")
        s = s % self.length
        i = bisect_right(self.s, s)-1
        t = (s-self.s[i])/self.segments[i][2]
        return (1-t)*values[i]+t*values[(i+1)%self.n]


# ============================================================================
# 03 PATH PLANNING (path-planning)
# ============================================================================

# ---------------------------------------------------------------------------
# 코스 데이터 (CARLA 월드 좌표, m) - 공지사항 '사전 공지 데이터' 기준
# ---------------------------------------------------------------------------
PP_OBSTACLE_TAGS = {
    1: (-196.77, 223.91),    
    2: (-248.85, 138.42),  
    3: (-69.44, -48.91),   
    4: (79.53, -75.77),  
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

# ---------------------------------------------------------------------------
# 레이싱 라인 (코너를 크게 돌아 감속을 줄이는 경로)
# ---------------------------------------------------------------------------
PP_RACE_HALF_WIDTH = 2.4          # 레이싱 라인이 기준 경로에서 벗어날 수 있는 최대 거리 (m). 0이면 끔
#   도로 끝까지의 한계는 2.9 m. 기준 경로가 도로 중앙이 아닐 수도 있어서 여유를 둔 값.
#   1.0 m만 써도 이상적 랩타임 개선의 대부분을 얻는다 (연습 코스 계산 기준).
PP_RACE_CENTER_WEIGHT = 1e-4      # 직선에서는 가운데로 돌아오려는 성질의 세기 (클수록 덜 벗어남)
PP_RACE_ITERS = 3000              # 최적화 반복 횟수 (코너 가중치 때문에 수렴이 느려져 1500 → 3000)
PP_RACE_START_FIX = 3.0           # 출발점 앞뒤 ±3 m는 기준 경로 그대로 (차가 스폰되는 위치와 맞춤)
PP_RACE_KAPPA_TARGET = 0.9 * PP_KAPPA_LIMIT   # 레이싱 라인이 넘지 않을 곡률 (약 0.257 1/m, 반지름 약 3.9 m)
PP_RACE_GUARD_ROUNDS = 4          # 그래도 넘는 곳이 있으면 그 주변만 바깥쪽으로 밀며 다시 최적화하는 횟수
PP_RACE_GUARD_WINDOW = 6.0        # 다시 조일 때 문제 지점 앞뒤로 함께 조이는 거리 (m)
PP_RACE_GUARD_STEP = 0.3          # 한 번에 바깥쪽으로 미는 거리 (m)
# 코너 가중치: 속도를 깎는 급한 곳의 꺾임에 더 큰 벌점을 준다 (맵과 무관, 곡률로만 판단)
#   가중치 = 1 + GAIN × (max(0, 주변 평균 |곡률| - CORNER_KAPPA) / 0.1)²
#   → 직선·완만한 곳은 1 이라 조금 휘어도 싸고, 급커브는 비싸서
#     최적화가 직선 쪽에서 미리 바깥으로 빠져 코너를 더 크게 돌게 된다.
PP_RACE_CORNER_KAPPA = 0.064      # 이보다 급하면 속도가 곡률에 묶이는 코너로 본다 (실측 횡가속도 약 15 / 최고속도² ≈ 0.064)
PP_RACE_CORNER_GAIN = 3.0         # 급커브 벌점 세기. 0이면 끔 (기존과 같은 '꺾임 총합 최소')
PP_RACE_CORNER_SMOOTH = 2.0       # 곡률을 앞뒤 ±2 m 평균해서 쓴다 (점 하나의 튀는 값 무시)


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


def _pp_obstacle_targets(path, obstacles, preferred_offset=None):
    """장애물마다 (경로상 위치 s, 목표 옆 이동량 d)를 계산한다.

    목표 이동량 크기 = 장애물 반폭 + 차 반폭 + 안전 여유 + 추종 여유
                    = 0.61 + 0.60 + 0.50 + 0.50 = 2.21 m
    preferred_offset(s) : 레이싱 라인이 그 위치에서 원래 가려던 옆 이동량.
                          주어지면 가운데 장애물은 레이싱 라인이 있는 쪽으로 비켜간다.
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
        elif preferred_offset is not None:
            # 레이싱 라인이 이미 지나가는 쪽으로 비켜가면 경로를 덜 바꿔도 된다
            first = 1.0 if preferred_offset(s) >= e_o else -1.0
            sides = (first, -first)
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


def _pp_nearest_index(path, s):
    """경로상 위치 s에 가장 가까운 점 번호."""
    return min(range(path.n), key=lambda i: abs(_pp_arc_gap(path, path.s[i], s)))


def _pp_avoid_offset(path, i, targets):
    """[기본 모드] 점 i의 옆 이동량: 장애물 근처만 코사인 곡선으로 비켜간다.

    장애물 하나면 d = weight × 목표값.
    여러 장애물 구간이 겹치면 단순히 큰 값을 고르면 경계에서 경로가 꺾이므로
    '부드러운 합치기'를 쓴다:
      전체 비켜가는 정도 W = 1 - Π(1 - w_i)   (0~1, 매끄러움)
      목표값            T = Σ w_i·T_i / Σ w_i  (가중 평균)
      d = W × T
    """
    free, w_sum, wt_sum = 1.0, 0.0, 0.0
    for s_o, target in targets:
        w = _pp_weight(_pp_arc_gap(path, path.s[i], s_o))
        free *= 1.0 - w
        w_sum += w
        wt_sum += w * target
    return (1.0 - free) * wt_sum / w_sum if w_sum > 0 else 0.0


def _pp_race_bounds(path, targets, inner_cap=None):
    """[레이싱 모드] 점마다 옆 이동량 d가 가질 수 있는 범위 [lo, hi].

    - 기본: ±PP_RACE_HALF_WIDTH
    - 급커브(맵과 무관하게 곡률로 판단): 기준 반지름 R에서 안쪽으로 d만큼 가면 반지름이
      약 R - d 가 되므로, 안쪽 이동을 R - 1/PP_RACE_KAPPA_TARGET 이하로 제한한다.
      → 헤어핀처럼 급한 곳에서 레이싱 라인이 안쪽으로 파고들어 더 급해지는 것을 막는다.
    - inner_cap: 다시 최적화할 때 점마다 따로 줄인 안쪽 이동 한계 (없으면 위 규칙만)
    - 출발점 근처(±PP_RACE_START_FIX): 0 으로 고정 (스폰 위치와 경로를 맞춤)
    - 장애물 근처: 정한 쪽으로 '최소한 기본 모드만큼은' 비켜가도록 한쪽 경계를 막고,
      반대쪽 경계는 도로 한계(2.9 m)까지 넓혀 준다. 램프 구간은 weight로 서서히.
    """
    limit = _pp_max_offset()
    race = min(PP_RACE_HALF_WIDTH, limit)
    lo, hi = [-race] * path.n, [race] * path.n
    for i in range(path.n):
        k = path.kappa[i]
        if abs(k) > 1e-6:
            inward = max(0.0, 1.0 / abs(k) - 1.0 / PP_RACE_KAPPA_TARGET)
            if inner_cap is not None:
                inward = min(inward, inner_cap[i])
            if k > 0:
                hi[i] = min(hi[i], inward)      # 왼쪽으로 도는 커브: 안쪽 = +d
            else:
                lo[i] = max(lo[i], -inward)     # 오른쪽으로 도는 커브: 안쪽 = -d
        if abs(_pp_arc_gap(path, path.s[i], 0.0)) <= PP_RACE_START_FIX:
            lo[i] = hi[i] = 0.0
    for s_o, target in targets:
        for i in range(path.n):
            w = _pp_weight(_pp_arc_gap(path, path.s[i], s_o))
            if w <= 0.0:
                continue
            reach = race + (limit - race) * w
            if target > 0:
                lo[i] = max(lo[i], target * w)
                hi[i] = max(hi[i], reach, lo[i])
            else:
                hi[i] = min(hi[i], target * w)
                lo[i] = min(lo[i], -reach, hi[i])
    return lo, hi


def _pp_corner_weights(path):
    """점마다 꺾임 벌점의 가중치 W_i (≥ 1). PP_RACE_CORNER_* 설명 참고.

    기준 경로의 |곡률|을 앞뒤 ±PP_RACE_CORNER_SMOOTH m 평균한 값 K_i 로
    W_i = 1 + GAIN × (max(0, K_i - PP_RACE_CORNER_KAPPA) / 0.1)²
    """
    n = path.n
    weights = []
    for i in range(n):
        total, count = abs(path.kappa[i]), 1
        for direction in (1, -1):
            j = (i + direction) % n
            while j != i and abs(_pp_arc_gap(path, path.s[j], path.s[i])) <= PP_RACE_CORNER_SMOOTH:
                total += abs(path.kappa[j])
                count += 1
                j = (j + direction) % n
        excess = max(0.0, total / count - PP_RACE_CORNER_KAPPA) / 0.1
        weights.append(1.0 + PP_RACE_CORNER_GAIN * excess * excess)
    return weights


def _pp_race_offsets(path, targets, start=None, inner_cap=None, weights=None):
    """[레이싱 모드] 곡률이 가장 작아지는 옆 이동량 d를 최적화로 구한다.

    점 i의 새 위치 P_i = R_i + d_i·N_i  (R: 기준 점, N: 왼쪽 법선)
    최소화할 값 = Σ W_i·|P_(i-1) - 2·P_i + P_(i+1)|²  +  가중치 × Σ d_i²
      - 앞항: 연속한 세 점이 얼마나 꺾였는지(≈ 곡률²). 작을수록 코너를 크게 돈다.
        W_i(코너 가중치, 없으면 1)가 큰 급커브일수록 꺾임을 더 아껴서,
        그 앞 직선에서 미리 바깥으로 빠지는 쪽을 택하게 된다.
      - 뒷항: 필요 없으면 도로 가운데로 돌아오게 하는 약한 힘.
    조건  = lo_i ≤ d_i ≤ hi_i  (도로 폭, 출발점, 장애물)

    풀이: 가속 투영 경사하강법(FISTA). 한 번 내려간 뒤 범위 밖이면 경계로 잘라낸다.
    볼록 문제라 반복하면 하나의 최적해로 수렴한다.
    """
    n = path.n
    lo, hi = _pp_race_bounds(path, targets, inner_cap)
    rx = [p[0] for p in path.points]
    ry = [p[1] for p in path.points]
    nx = [-math.sin(a) for a in path.yaw]
    ny = [math.cos(a) for a in path.yaw]
    w = PP_RACE_CENTER_WEIGHT
    cw = weights if weights is not None else [1.0] * n
    step = 1.0 / (32.0 * max(cw) + 2.0 * w)   # 1 / (기울기의 최대 변화율)
    d = [min(hi[i], max(lo[i], (start[i] if start else 0.0))) for i in range(n)]
    # 이전 해에서 이어서 풀 때(start 있음)는 이미 답 근처라 반복을 절반만 한다.
    iters = PP_RACE_ITERS if start is None else PP_RACE_ITERS // 2

    def prev(a):
        return a[-1:] + a[:-1]          # prev(a)[i] = a[i-1]  (폐곡선이라 처음의 앞은 끝)

    def nxt(a):
        return a[1:] + a[:1]            # nxt(a)[i]  = a[i+1]

    y, t = d[:], 1.0
    for _ in range(iters):
        px = [a + b * c for a, b, c in zip(rx, y, nx)]
        py = [a + b * c for a, b, c in zip(ry, y, ny)]
        qx = [c * (a - 2.0 * b + e) for c, a, b, e in zip(cw, prev(px), px, nxt(px))]
        qy = [c * (a - 2.0 * b + e) for c, a, b, e in zip(cw, prev(py), py, nxt(py))]
        gx = [a - 2.0 * b + e for a, b, e in zip(prev(qx), qx, nxt(qx))]
        gy = [a - 2.0 * b + e for a, b, e in zip(prev(qy), qy, nxt(qy))]
        new = [min(h, max(l, yi - step * (2.0 * (gxi * nxi + gyi * nyi) + 2.0 * w * yi)))
               for l, h, yi, gxi, gyi, nxi, nyi in zip(lo, hi, y, gx, gy, nx, ny)]
        t_next = (1.0 + math.sqrt(1.0 + 4.0 * t * t)) / 2.0
        momentum = (t - 1.0) / t_next
        y = [a + momentum * (a - b) for a, b in zip(new, d)]
        d, t = new, t_next
    return d


def _pp_apply_offsets(path, offsets):
    """각 기준 점을 왼쪽 법선 방향 (-sin yaw, cos yaw)으로 offsets[i]만큼 옮긴 점 리스트."""
    return [(x - math.sin(path.yaw[i]) * offsets[i], y + math.cos(path.yaw[i]) * offsets[i])
            for i, (x, y) in enumerate(path.points)]


def _pp_race_line(path, targets, start=None):
    """레이싱 라인을 구하고, 곡률이 PP_RACE_KAPPA_TARGET 을 넘는 곳이 남으면 그 주변만
    안쪽 이동 한계를 PP_RACE_GUARD_STEP 씩 줄여 다시 최적화한다 (맵 형태와 무관한 일반 규칙)."""
    inner_cap = [math.inf] * path.n
    weights = _pp_corner_weights(path)
    offsets = _pp_race_offsets(path, targets, start, weights=weights)
    for _ in range(PP_RACE_GUARD_ROUNDS):
        kappa = ReferencePath(_pp_apply_offsets(path, offsets)).kappa
        bad = [i for i in range(path.n) if abs(kappa[i]) > PP_RACE_KAPPA_TARGET]
        if not bad:
            break
        for b in bad:
            for i in range(path.n):
                if abs(_pp_arc_gap(path, path.s[i], path.s[b])) <= PP_RACE_GUARD_WINDOW:
                    inside = offsets[i] if path.kappa[i] > 0 else -offsets[i]   # 지금 안쪽으로 간 거리
                    inner_cap[i] = min(inner_cap[i], max(0.0, inside - PP_RACE_GUARD_STEP))
        offsets = _pp_race_offsets(path, targets, offsets, inner_cap, weights)
    return offsets


def plan_path(points, obstacles=None):
    """기준 경로 points를 받아 장애물을 피하는 새 경로를 돌려준다.

    입력 : 주행 순서대로 정렬된 (x, y) 튜플 (CARLA 월드 좌표, m). 수정하지 않는다.
    출력 : 같은 순서·같은 출발점의 (x, y) 리스트, 폐곡선.
    obstacles : 피할 장애물 중심 좌표 목록. () 를 주면 장애물을 피하지 않음 (레이싱 라인은 설정에 따라 적용).
                생략하면 환경변수 RACING_OBSTACLES로 고른 태그를 피한다 (기본: 4곳 모두).
    """
    if obstacles is None:
        obstacles = pp_active_obstacles()
        tags = pp_active_tags()
        print(f"[path_planner] avoiding obstacle tags: {', '.join(map(str, tags)) or 'none'}")
    # ReferencePath: 각 점의 누적 거리 s, 방향 yaw, 곡률 kappa를 계산해 주는 공통 클래스
    path = ReferencePath(points)
    if PP_RACE_HALF_WIDTH > 0:
        # [레이싱 라인 모드]
        # 1) 장애물 없이 코너를 가장 완만하게 도는 옆 이동량을 먼저 구하고
        # 2) 그 라인이 지나가는 쪽으로 장애물을 비켜가도록 방향을 정한 뒤
        # 3) 장애물 조건까지 넣어 다시 최적화한다.
        free_line = _pp_race_line(path, [])
        targets = _pp_obstacle_targets(
            path, obstacles, lambda s_o: free_line[_pp_nearest_index(path, s_o)])
        offsets = _pp_race_line(path, targets, free_line) if targets else free_line
        if not check_planned_path(points, _pp_apply_offsets(path, offsets), obstacles)["ok"]:
            # 처음 보는 맵에서 레이싱 라인이 기준을 못 지키면 안전한 기본 모드로 되돌아간다.
            print("[path_planner] WARNING: racing line failed checks; falling back to centre-line avoidance")
            targets = _pp_obstacle_targets(path, obstacles)
            offsets = [_pp_avoid_offset(path, i, targets) for i in range(path.n)]
    else:
        # [기본 모드] 기준 경로 그대로 + 장애물 근처만 코사인 곡선으로 비켜가기
        targets = _pp_obstacle_targets(path, obstacles)
        offsets = [_pp_avoid_offset(path, i, targets) for i in range(path.n)]
    planned = _pp_apply_offsets(path, offsets)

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


# ============================================================================
# 04 VELOCITY PLANNING (velocity-planning)
# ============================================================================

# MATLAB experimental settings; not validated CARLA vehicle limits.
VELOCITY_MAX = 15.28
VELOCITY_AY = 20
VELOCITY_ACCEL = 8.5
VELOCITY_DECEL = 6.5
VELOCITY_ACCEL_MIN = 4.5
VELOCITY_ACCEL_C = 5.0
VELOCITY_ADAPTIVE = True
VELOCITY_RACING_MODE = os.environ.get("RACING_SPEED_MODE", "baseline").strip().lower() == "racing"
# Baseline by default; set RACING_SPEED_MODE=racing to enable experimental limits.


def plan_velocity(path):
    """Return n finite nonnegative target speeds (m/s) on the shared path."""
    n = path.n
    vmax = VELOCITY_MAX if VELOCITY_RACING_MODE else min(TARGET_SPEED, VELOCITY_MAX)
    speeds = [min(vmax, math.sqrt(VELOCITY_AY / max(abs(k), 1e-6)))
              for k in path.kappa]
    accel = [max(VELOCITY_ACCEL_MIN, VELOCITY_ACCEL / (1.0 + VELOCITY_ACCEL_C * abs(k)))
             if VELOCITY_ADAPTIVE else VELOCITY_ACCEL for k in path.kappa]

    # MATLAB uses three cyclic forward/backward sweeps. Use actual segment
    # lengths rather than MATLAB's uniform ds, including the closing segment.
    for _ in range(3):
        for i in range(n):
            j = (i + 1) % n
            ds = path.s[i + 1] - path.s[i]
            a_local = min(accel[i], accel[j])
            speeds[j] = min(speeds[j], math.sqrt(speeds[i] ** 2 + 2 * a_local * ds))
        for i in range(n - 1, -1, -1):
            j = (i + 1) % n
            ds = path.s[i + 1] - path.s[i]
            speeds[i] = min(speeds[i], math.sqrt(speeds[j] ** 2 + 2 * VELOCITY_DECEL * ds))
    return speeds


# ============================================================================
# 05 VEHICLE CONTROL (vehicle-control)
# ============================================================================

# Conservative v0.1 settings (not calibrated on CARLA).
FRONT_OFFSET = 0.500  # m; assumed actor origin to front axle
CONTROL_DT = 1.0 / 60.0  # nominal simulation tick; frame number not exposed
STEER_RATE = math.radians(60.0)  # rad/s, requested command slew
BASELINE_K_E = 1.0
BASELINE_K_SOFT = 1.0  # m/s
BASELINE_KP = 0.35
BASELINE_KI = 0.08
BASELINE_KD = 0.0  # Integral-reset PI baseline; 0.01 for PID comparison
D_FILTER_TAU = 0.15  # seconds
CURVATURE_FF_GAIN = 0.75  # 0.50 → 0.75 after steering-ratio compensation (Monaco log: still ~0.7 m wide in corners); 0.0 disables
MAX_TRACK_DISTANCE = 2.5  # m; stop and inspect
# 조향 비율 보정: steer 1.0을 보내도 실제 앞바퀴(좌우 평균)는 20°보다 덜 꺾이고,
# 빨라질수록 더 덜 꺾인다 (공지: '속도별 조향 설정'). 모나코 로그 2개에서 맞춘 값:
#   실제 조향각 ≈ r(v) × 20° × steer,   r(v) = 0.85 - 0.0068·v  (10 m/s → 0.78, 15 m/s → 0.75)
# 원하는 실제 각도를 r(v)로 나눠서 보내면 원하는 만큼 꺾인다.
# 끄려면 실행 전에 RACING_STEER_COMP=0 (이전 동작과 같아짐)
STEER_RATIO_0 = 0.85
STEER_RATIO_SLOPE = 0.0068  # 1/(m/s)
STEER_RATIO_MIN = 0.60
STEER_COMP = os.environ.get("RACING_STEER_COMP", "1").strip() not in ("0", "off", "false")


def steer_ratio(speed):
    """steer 1.0일 때 실제 조향각 / MAX_STEER (속도에 따라 줄어듦). 보정을 끄면 1."""
    if not STEER_COMP:
        return 1.0
    return clip(STEER_RATIO_0 - STEER_RATIO_SLOPE * speed, STEER_RATIO_MIN, 1.0)


class StanleyBaseline:
    """Front-axle Stanley + integral-reset PID with brake priority."""

    def __init__(self, path, speeds, *, k_e=BASELINE_K_E,
                 k_soft=BASELINE_K_SOFT, kp=BASELINE_KP, ki=BASELINE_KI,
                 curvature_feedforward=False, kd=BASELINE_KD,
                 curvature_ff_gain=1.0):
        self.path = path
        self.speeds = tuple(speeds)
        if len(self.speeds) != path.n or not all(
                math.isfinite(v) and v >= 0 for v in self.speeds):
            raise ValueError("Velocity profile must contain n finite nonnegative speeds")
        if not all(math.isfinite(v) and v >= 0 for v in (k_e, kp, ki, kd)):
            raise ValueError("Controller gains must be finite and nonnegative")
        if not math.isfinite(k_soft) or k_soft <= 0:
            raise ValueError("Softening constant must be finite and positive")
        self.k_e, self.k_soft, self.kp, self.ki = k_e, k_soft, kp, ki
        self.kd = kd
        self.prev_speed = None
        self.filtered_accel = 0.0
        self.longitudinal_last = None
        if not math.isfinite(curvature_ff_gain) or not 0.0 <= curvature_ff_gain <= 1.0:
            raise ValueError("Curvature feedforward gain must be in [0, 1]")
        self.curvature_feedforward = curvature_feedforward
        self.curvature_ff_gain = curvature_ff_gain
        self.prev_s = None
        self.progress = 0.0
        self.integral = 0.0
        self.last_delta = 0.0
        self.last = None

    def step(self, x, y, yaw, speed):
        if not all(math.isfinite(v) for v in (x, y, yaw, speed)) or speed < 0:
            raise ValueError("Invalid vehicle state")

        # Project front axle, not actor origin, to the shared path.
        fx = x + FRONT_OFFSET * math.cos(yaw)
        fy = y + FRONT_OFFSET * math.sin(yaw)
        qx, qy, ref_yaw, kappa, s, distance = self.path.project(fx, fy, self.prev_s)
        heading = wrap(ref_yaw - yaw)
        if distance > MAX_TRACK_DISTANCE:
            raise RuntimeError(f"Front axle too far from path: {distance:.2f} m")
        if abs(heading) > math.pi / 2:
            raise RuntimeError("Vehicle heading opposes path; stop and inspect")
        if self.prev_s is not None:
            ds = (s - self.prev_s + self.path.length / 2) % self.path.length - self.path.length / 2
            if abs(ds) > 3.0:
                raise RuntimeError("Unexpected path progress jump; restart after respawn")
            self.progress += ds
        self.prev_s = s

        # CARLA +yaw and +steer both turn toward +y from +x.
        e_y = -math.sin(ref_yaw) * (qx - fx) + math.cos(ref_yaw) * (qy - fy)
        cte = math.atan2(self.k_e * e_y, speed + self.k_soft)
        # Experimental correction: front-axle Stanley already accounts for
        # part of the required turn through its heading error.
        ff = (self.curvature_ff_gain * math.atan(WHEELBASE * kappa)
              if self.curvature_feedforward else 0.0)
        requested = heading + cte + ff
        # 지금 속도에서 실제로 낼 수 있는 최대 앞바퀴 각도로 제한 (보정 끄면 MAX_STEER)
        max_real = MAX_STEER * steer_ratio(speed)
        limited = clip(requested, -max_real, max_real)
        delta = clip(limited, self.last_delta - STEER_RATE * CONTROL_DT,
                     self.last_delta + STEER_RATE * CONTROL_DT)
        self.last_delta = delta

        # Keep the shared velocity-planning interface and interpolate in arc length.
        v_ref = self.path.interpolate(self.speeds, s)
        error = v_ref - speed
        # Derivative on measurement avoids derivative kick on reference changes.
        dt = CONTROL_DT
        raw_accel = 0.0 if self.prev_speed is None else (speed - self.prev_speed) / dt
        self.prev_speed = speed
        alpha = dt / (D_FILTER_TAU + dt)
        self.filtered_accel += alpha * (raw_accel - self.filtered_accel)
        p_term = self.kp * error
        d_term = -self.kd * self.filtered_accel

        # Preserve E3's overspeed brake priority. In particular, a positive
        # D term during deceleration must not cancel the P braking command.
        reset = error < 0.0
        if reset:
            self.integral = 0.0
            effort_raw = min(p_term, p_term + d_term)
        else:
            trial = self.integral + error * dt
            u_trial = p_term + self.ki * trial + d_term
            if self.ki > 0.0 and u_trial <= 1.0:
                self.integral = trial
            effort_raw = p_term + self.ki * self.integral + d_term
        effort = clip(effort_raw, -1.0, 1.0)
        self.longitudinal_last = (error, p_term, self.ki * self.integral,
                                  d_term, self.integral, int(reset),
                                  raw_accel, self.filtered_accel,
                                  effort_raw, effort, dt)
        throttle, brake = max(0.0, effort), max(0.0, -effort)

        # Preserve the integration logger's existing ten-field contract.
        self.last = (v_ref, s, distance, e_y, heading, kappa, ff, cte, requested, delta)
        # delta는 '실제로 꺾고 싶은 앞바퀴 각도'. steer 1.0 = max_real 이므로 그 비율로 보낸다.
        return throttle, clip(delta / max_real, -1.0, 1.0), brake


# ============================================================================
# 06 CARLA ENTRY POINT AND LOGGING (shared)
# ============================================================================

DEFAULT_PATH = Path(__file__).resolve().with_name("reference_path.csv")
_controller = None


def make_controller(filename):
    path = ReferencePath(plan_path(load_xy(filename)))
    # Override the gain without editing the file between comparison runs.
    gain = float(os.environ.get("RACING_CURVATURE_FF_GAIN", str(CURVATURE_FF_GAIN)))
    return StanleyBaseline(path, plan_velocity(path),
                           curvature_feedforward=(gain != 0.0), curvature_ff_gain=gain)


def compute_control(state):
    from gateway import ControlCommand
    global _controller
    if _controller is None:
        _controller = make_controller(DEFAULT_PATH)
    throttle,steer,brake = _controller.step(state.x_m,state.y_m,state.heading_rad,state.velocity_mps)
    return ControlCommand(throttle=throttle,steer=steer,brake=brake)


def main():
    from gateway import CarlaControlClient
    from gateway.carla_backend import CarlaConfig
    global _controller
    parser = argparse.ArgumentParser(description="Modified Stanley baseline")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--path", type=Path, default=DEFAULT_PATH)
    parser.add_argument("--log", type=Path, default=Path("stanley_v1_log.csv"))
    args = parser.parse_args()
    _controller = make_controller(args.path)
    print(f"Path: {args.path} | {_controller.path.n} points | {_controller.path.length:.1f} m")
    print(f"K={STANLEY_K}, baseline target={TARGET_SPEED}, Kp={SPEED_KP}")
    print(f"Curvature FF gain={_controller.curvature_ff_gain:g} | "
          f"longitudinal Kp={_controller.kp:g}, Ki={_controller.ki:g}, Kd={_controller.kd:g}")
    print(f"Steering ratio compensation: {'ON' if STEER_COMP else 'OFF'} "
          f"(r = {STEER_RATIO_0:g} - {STEER_RATIO_SLOPE:g}*v)")
    client = CarlaControlClient(CarlaConfig(host=args.host, port=args.port))
    try:
        client.connect()
        start = time.monotonic()
        with args.log.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["wall_time_s","x_m","y_m","yaw_rad","speed_mps",
                "measured_steering_rad","target_mps","s_m","distance_m","cte_m",
                "heading_error_rad","curvature_1pm","ff_rad","cte_term_rad",
                "requested_rad","limited_rad","throttle","steer","brake",
                "speed_error_mps","p_term","i_term","d_term","integral_state",
                "integral_reset_flag","raw_accel_mps2","filtered_accel_mps2",
                "effort_raw","effort_clipped","control_dt_s"])
            count = 0
            while True:
                state = client.step()
                cmd = compute_control(state)
                client.send_control(cmd)
                elapsed = time.monotonic()-start
                writer.writerow([elapsed,state.x_m,state.y_m,state.heading_rad,state.velocity_mps,
                    state.steering_angle_rad,*_controller.last,cmd.throttle,cmd.steer,cmd.brake,
                    *_controller.longitudinal_last])
                if count % 60 == 0:
                    f.flush()
                    print(f"t={elapsed:.1f}s v={state.velocity_mps:.2f} "
                          f"cte={_controller.last[3]:+.3f}m steer={cmd.steer:+.2f}")
                count += 1
    except KeyboardInterrupt:
        pass
    finally:
        client.close()


if __name__ == "__main__":
    main()
