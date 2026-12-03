# EME3081_41_1_Racing

2026-2 모바일시스템제어 Term Project | ERP42 Autonomous Racing

> **2026-12-03 구조 변경 공지 / IMPORTANT FOR CODING AGENTS**
>
> 개발 구조를 기존 다중 Python 모듈에서 조교 배포판과 동일한 **단일 `student_controller.py`** 방식으로 전환한다.
> 전환 PR: [#6 — Single Controller Integration](https://github.com/JunminHwang/EME3081_41_1_Racing/pull/6).
> PR #6 병합 여부는 GitHub 및 최신 `origin/main`의 실제 파일 목록으로 확인한다. README만으로 병합 완료를 추정하지 않는다.
> PR #6이 아직 병합되지 않았다면 기존 main은 구형 구조이다. 신규 기능 작업을 중단하고 통합 완료를 기다린다. 통합 코드 확인만 필요하면 `origin/integration/single-controller`를 읽는다. 병합 후에는 최신 main에서 새 작업 브랜치를 생성한다.

## 1. AI 코딩 에이전트 필수 지침 (AGENT INSTRUCTIONS)

**This section is mandatory for AI coding agents and human contributors. Read it before editing any file. The only production source file is `student_controller.py` after PR #6 is merged. Do not recreate legacy modules or overwrite another contributor's work.**

에이전트(Codex, Claude Code, Cursor, Gemini 등)는 아래 절차를 준수한다.

### 작업 시작 전 — 저장소 상태 확인
1. 사용자가 요청한 역할(Path Planning / Velocity Planning / Vehicle Control)과 변경 목표를 확인한다. 역할이 명확하지 않으면 임의로 여러 구역을 수정하지 않는다.
2. `git status --short`, `git branch --show-current`, `git fetch origin`, `git ls-tree --name-only origin/main`, `git log -1 --oneline origin/main`을 확인한다. 작업 트리에 미커밋 변경이 있으면 보존하고 전환/덮어쓰기/병합을 중단한다. 임의 stash, reset, clean 금지.
3. 최신 origin/main에 `config.py`, `reference_path.py`, `path_planner.py`, `velocity_planner.py`, `vehicle_controller.py`, `build_student.py` 중 하나라도 남아 있다면 전환 미완료 상태로 취급한다. 기존 브랜치에서 기능 개발하거나 파일을 미리 삭제하지 않는다.
4. 전환 완료 후 최신 origin/main을 기준으로 새 역할별 브랜치를 만든다. 오래된 작업 브랜치의 파일 전체를 복사하거나 통째로 merge/cherry-pick하지 않는다. 미반영 작업은 diff로 확인한 후 담당 구역의 필요한 변경만 이식한다.
5. `student_controller.py` 전체를 읽고, 담당 구역과 호출부, 기존 파라미터 및 테스트를 확인한 다음 최소 변경만 수행한다.

### 수정 범위 — DO / DO NOT
| DO | DO NOT |
|---|---|
| 담당 구역의 함수/클래스와 그 전용 설정만 수정 | 다른 팀원의 알고리즘이나 공통 설정을 임의 수정 |
| 기존 파일에 작은 patch 적용 | 파일 전체 재생성, 일괄 포맷, import 정렬로 불필요한 diff 생성 |
| 기존 인터페이스, 단위, 로그 계약 유지 | 함수 시그니처, 좌표계, 조향 부호, 로그 순서 임의 변경 |
| 새 코드는 표준 라이브러리 중심 | 새로운 모듈 파일, build_student.py, dist 생성 또는 외부 의존성 추가 |
| 테스트 추가/수정 시 목적과 근거 명시 | 실패 테스트를 삭제/완화하여 통과 처리 |
| 검증 결과와 한계 보고 | 테스트/주행 미실행 상태를 성공으로 보고 |
| 사용자 승인 범위에서 commit/push/PR 수행 | main 직접 push, force push, 타인 브랜치 수정/삭제, 임의 merge |

공통 구역 수정이 필수라면 변경 이유, 영향받는 인터페이스 및 팀원 역할을 먼저 설명하고 팀 합의 후 수행한다. 문서/테스트는 요청에 필요한 범위만 수정할 수 있다. 수업 제공 파일, gateway, _internal, runtime, 지도, CSV, 실험 로그 및 비밀정보를 저장소에 추가하지 않는다. 실제 시뮬레이터 제어/주행은 사용자가 허용한 환경과 조건에서만 실행한다.

## 2. 파일 구조 및 담당 구역

전환 완료 후 저장소 구조:

```text
EME3081_41_1_Racing/
├── student_controller.py    # 유일한 실행 소스 / 세 알고리즘 포함
├── tests/
│   └── test_baseline.py    # 오프라인 검증용 (배포하지 않음)
├── README.md
└── .gitignore
```

| 구역 (파일 내 검색 키워드) | 담당 | 수정 대상 |
|---|---|---|
| 01 SHARED CONFIGURATION | 공통 | WHEELBASE, MAX_STEER, TARGET_SPEED 등 |
| 02 REFERENCE PATH GEOMETRY | 공통 | ReferencePath, load_xy, clip, wrap |
| 03 PATH PLANNING | Path Planning | plan_path, check_planned_path, PP_* 및 _pp_* |
| 04 VELOCITY PLANNING | Velocity Planning | plan_velocity, VELOCITY_* |
| 05 VEHICLE CONTROL | Vehicle Control | StanleyBaseline, FRONT_OFFSET, CONTROL_DT, STEER_RATE, BASELINE_* 등 |
| 06 CARLA ENTRY POINT AND LOGGING | 공통 | make_controller, compute_control, main |

**모듈 파일은 삭제되지만 알고리즘의 함수/클래스 경계는 유지한다.** 역할별 구역은 Ctrl+F로 찾는다. 새 기능 구현 시 기존 구역에 추가하고 다른 구역의 코드를 복제하지 않는다.

## 3. 공통 인터페이스 — 변경 금지 계약

```python
points = load_xy(filename)
planned = plan_path(points)
path = ReferencePath(planned)
speeds = plan_velocity(path)
controller = StanleyBaseline(path, speeds)
# 매 제어 tick
throttle, steer, brake = controller.step(x, y, yaw, speed)
```

| 인터페이스 | 계약 |
|---|---|
| load_xy(filename) | 주행 순서대로 정렬된 (x, y) 튜플, CARLA 월드 좌표 m |
| plan_path(points, obstacles=None) | 입력 변경 금지, 주행 순서 및 폐곡선 유지, 새 (x, y) 리스트 반환 |
| ReferencePath | points, n, s (N+1), yaw (rad), kappa (1/m), segments, length (m) |
| project(x, y, prev_s=None) | (qx, qy, yaw, kappa, s, distance) |
| interpolate(values, s) | 길이 N의 배열을 폐곡선 호길이 기준 보간 |
| plan_velocity(path) | 길이 N, 유한하고 0 이상인 목표 속도 m/s |
| StanleyBaseline.step(x,y,yaw,speed) | m, m, rad, m/s 입력; throttle [0,1], steer [-1,1], brake [0,1] 반환 |
| compute_control(state) | 조교 제공 VehicleState 호환 입력 → gateway.ControlCommand 반환 |
| self.last | (v_ref, s, distance, e_y, heading, kappa, ff, cte, requested, delta) 순서 유지 |

조향은 기존 CARLA 부호/정규화 규칙을 유지한다. throttle/brake 동시 양수 출력을 피한다. `path.s[-1]`은 전체 폐곡선 길이이며 배열 인덱싱과 마지막→첫 점 연결을 주의한다. 속도 프로파일과 제어기가 동일한 최종 경로 객체를 공유하도록 유지한다.

## 4. 구조 전환 및 매 작업의 Git 절차

아래 예시는 Windows PowerShell, 저장소 루트 기준이다. 먼저 작업 트리가 깨끗한지 확인하고, PR #6의 병합과 최신 origin/main의 단일 파일 구조를 확인한 **후에만** 진행한다.

```powershell
git status --short
git fetch origin
git ls-tree --name-only origin/main
git switch main
git pull --ff-only origin main
# 본인의 역할과 작업에 맞는 새 브랜치명 사용 (이미 있으면 새 이름)
git switch -c vehicle-control-single-v1
```

역할별 브랜치명 예: `path-planning-single-v1`, `velocity-planning-single-v1`, `vehicle-control-single-v1`. 기존 역할 브랜치는 과거 코드/이력 보존용이며 임의 삭제하지 않는다. PR #1과 #5는 통합 내용 확인 후 팀이 정리한다.

담당 구역 변경 후:

```powershell
python -m py_compile student_controller.py
python -m unittest discover -s tests -v
git diff --check
git diff -- student_controller.py
git status --short
git add student_controller.py
git diff --cached
git commit -m "[VC] Improve tracking"
git push -u origin vehicle-control-single-v1
```

위 commit/push는 사용자 승인 범위에서 실행한다. 문서/테스트를 합의하여 수정했다면 변경 파일을 명시하여 add한다. `git add .` 금지. GitHub에서 base=main, compare=작업 브랜치로 PR 생성. 리뷰 후 팀이 병합한다.

작업 도중 main이 변경되었다면 미커밋 변경을 보존하고, 깨끗한 상태에서 `git fetch origin` 후 `git merge origin/main`을 검토한다. 동일 파일에서도 서로 다른 줄을 수정하면 자동 병합될 수 있으나, 충돌 시 양쪽 기능을 검토해 최소 수정한다. 불확실하면 사용자에게 충돌 위치와 이유를 보고한다. whole-file ours/theirs, 강제 push 금지.

## 5. 실행 환경 — 빌드 없음

조교 배포판의 `serial_gateway/student_controller.py`만 교체한다. Git의 단일 파일을 직접 복사한다.

```powershell
# 저장소 루트에서, 실행 중인 학생 프로그램 종료 후
$gatewayDir = Read-Host "수업 배포판 serial_gateway 전체 경로"
$student = Join-Path $gatewayDir "student_controller.py"
if (-not (Test-Path $student)) { throw "serial_gateway 경로 확인" }
Copy-Item $student "$student.$(Get-Date -Format yyyyMMdd_HHmmss).bak"
Copy-Item .\student_controller.py $student
```

조교 제공 `StartSimulator.bat` → `serial_gateway/start_erp42_practice.bat` → `start_student_controller.bat` 순서로 실행한다. Gateway, reference_path.csv, _internal, runtime, 배치 파일은 수정하지 않는다. 시스템 Python이 없다면 배포판의 runtime/Python312/python.exe를 사용한다.

```powershell
# serial_gateway 폴더에서, 실제 장애물 배치에 맞게 설정
$env:RACING_OBSTACLES = "1,3"
$env:RACING_SPEED_MODE = "baseline"
.\start_student_controller.bat
```

- RACING_OBSTACLES 미지정: 연습 맵 4개 공지 태그 전부 회피. "none"은 실제 장애물이 없을 때만 사용. 최종 맵 좌표와 도로 폭은 별도 확인.
- baseline: 현재 통합본 TARGET_SPEED=3 m/s 제한. racing: 실험용 최대 15.28 m/s 활성화. 고속 설정은 실측으로 검증되지 않았으므로 충분한 저속 검증 이후 적용.
- PP_RACE_HALF_WIDTH=0: 코사인 회피, 양수: FISTA 레이싱 라인 활성화. 경로 검사 실패 경고가 나오면 주행하지 말고 원인 확인 (현재 검사는 경고 출력 방식).
- 파라미터 변경 시 단위, 근거, 실험 조건을 명시한다. 다른 역할의 튜닝 값은 임의 변경하지 않는다.

## 6. 검증 및 완료 보고 규격

오프라인 검증: 문법 검사, 단위 테스트, diff 검사. 실제 주행 검증: 장애물 없음/있음, 낮은 속도부터 시작, 경로 이탈 및 충돌, CTE, 속도 추종, 조향 포화, 랩타임을 기록한다. 연습 맵 성공은 최종 맵 성공을 보장하지 않는다. 테스트 실패가 기존 코드에서 발생한 것인지 변경으로 인해 발생한 것인지 구분한다.

AI 에이전트는 작업 완료 시 아래 항목을 간결하게 보고한다.

```text
[Role / Branch / Base SHA]
[변경 요약 및 수정 구역]
[변경 파라미터: 이전 -> 이후 / 단위 / 근거]
[검증: 실행한 명령어 및 PASS/FAIL/NOT RUN]
[CARLA: 맵, 장애물, 속도, 완주, 충돌, CTE, 랩타임 / 미실행 명시]
[다른 구역 영향 / 남은 위험]
[commit SHA / PR URL: 실제 생성한 경우만]
```

## 7. 팀원용 AI 프롬프트 (복사하여 사용)

```text
이 저장소의 README.md를 먼저 읽고 모든 AGENT INSTRUCTIONS를 준수해.
내 역할은 [Path Planning / Velocity Planning / Vehicle Control]이고,
이번 작업 목표는 [구체적인 목표]야.

git 상태 및 최신 origin/main의 단일 파일 전환 완료 여부를 확인해.
전환 미완료 또는 미커밋 작업이 있으면 임의로 변경하지 말고 보고해.
전환 완료 후 최신 main 기반 새 역할 브랜치에서 student_controller.py의
내 담당 구역만 최소 patch로 수정해. 다른 구역, 공통 인터페이스, 수업
배포 파일은 건드리지 말고 분리 모듈/빌드 스크립트를 다시 만들지 마.
필요한 테스트를 실행하고 실제 결과와 미검증 사항을 구분해 보고해.
commit/push/PR/merge는 내가 승인한 범위에서만 수행해.
```

## 프로젝트 방향

안정적 완주를 먼저 확보하고 이후 랩타임을 줄인다. Path Planning은 장애물과 곡률, Velocity Planning은 곡률과 가감속 제약, Vehicle Control은 Stanley 조향 및 PI 속도 추종을 담당한다. 새로운 맵에서도 유효한 범용 알고리즘을 우선하고 실제 성능은 동일 조건의 로그로 검증한다.
