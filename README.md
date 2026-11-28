# EME3081_41_1_Racing

2026-2 모바일시스템제어 Term Project | ERP42 Autonomous Racing

## 1. 프로젝트 목표 및 개발 방향

**복잡한 제어기를 만드는 것보다, 새로운 맵에서도 장애물을 피하고 안정적으로 완주할 수 있는 범용적인 자율주행 시스템을 만드는 것이 목표입니다.** 안정적인 완주를 먼저 확보하고, 이후 주행 시간을 줄입니다.

- **Path Planning:** 기본 경로를 바탕으로 주행 가능한 경로를 생성합니다. 장애물과 도로 경계를 고려하고 급격한 곡률 변화를 줄입니다.
- **Velocity Planning:** 생성된 경로에서 직선은 빠르게, 커브는 안전하게 주행할 수 있도록 목표 속도를 계산합니다. 커브 진입 전 감속도 고려합니다.
- **Vehicle Control:** Modified Stanley로 조향하고 P 제어로 가속·제동하여 계획된 경로와 속도를 추종합니다. 복잡한 제어기는 기본 시스템 검증 이후 필요한 경우에만 검토합니다.

세 사람이 동시에 개발할 수 있도록 각 모듈의 입력과 출력은 미리 정해 두었습니다. 다른 팀원의 코드가 완성되지 않아도 초기 임시 함수로 주행 테스트를 진행할 수 있습니다.

```mermaid
flowchart TD
    A["기본 경로 CSV"] --> B["Path Planning<br/>주행 및 장애물 회피 경로"]
    B --> C["ReferencePath<br/>누적 거리 / 방향 / 곡률 계산"]
    C --> D["Velocity Planning<br/>지점별 목표 속도"]
    C --> E["Vehicle Control<br/>Modified Stanley + P 제어"]
    D --> E
    F["CARLA 차량 상태"] --> E
    E --> G["Throttle / Steer / Brake"]
    G --> H["ERP42"]
    H --> F
```

### 개발 순서

| 단계 | 목표 |
|---|---|
| 1. Baseline | 기본 경로, 일정 저속 3 m/s에서 충돌 없이 완주 |
| 2. Path Planning | 장애물 회피 및 부드러운 경로 생성 |
| 3. Velocity Planning | 곡률·가감속 한계에 따른 속도 프로파일 |
| 4. Integration | 세 모듈 통합 후 장애물 조합 및 다양한 경로 시험 |
| 5. Tuning | 공통 로그로 추종 오차, 완주 여부, 충돌, 주행 시간 비교 |

현재 상태: 초기 제어기와 공통 인터페이스가 작성되어 있습니다. 두 Planning 모듈은 임시 구현이며, 실제 CARLA 완주와 최종 맵 성능은 아직 검증되지 않았습니다.

## 2. 역할과 파일 구조

| 역할 | 작업 브랜치 | 주로 수정할 파일 |
|---|---|---|
| Path Planning | `path-planning` | `path_planner.py` |
| Velocity Planning | `velocity-planning` | `velocity_planner.py` |
| Vehicle Control | `vehicle-control` | `vehicle_controller.py` |
| 공통 통합 | `main` | 공통 파일, 리뷰를 거쳐 반영 |

```text
EME3081_41_1_Racing/
├── path_planner.py        # 경로 생성
├── velocity_planner.py    # 목표 속도 생성
├── vehicle_controller.py  # 조향, 가속, 제동 계산
├── reference_path.py      # 공통: 경로 전처리, 투영, 보간
├── config.py              # 공통: 튜닝 변수 및 차량 상수
├── student_controller.py  # 공통: 모듈 연결, CARLA 통신, 로깅
├── build_student.py       # 공통: 단일 실행 파일 생성
├── tests/
│   └── test_baseline.py   # 기초 테스트
├── .gitignore
└── README.md
```

**협업 원칙:** 각자 담당 파일을 우선 수정하고, `reference_path.py`, `config.py`, `student_controller.py`, `build_student.py` 및 공통 인터페이스 변경은 팀원과 먼저 합의합니다. 각자 담당 기능에 대한 테스트를 추가할 수 있습니다.

### 개발 코드와 실제 실행 파일의 차이

개발 중에는 여러 Python 파일로 나누어 관리하지만, 실제 CARLA 실행 시에는 `build_student.py`로 합친 **dist/student_controller.py**만 로컬 배포판에 복사합니다. 생성된 파일을 직접 수정하지 말고 원본 모듈을 수정한 뒤 다시 빌드합니다.

수업에서 제공된 Gateway, 실행 도구, 지도, CSV는 각자의 로컬 배포판에 그대로 둡니다. 이 저장소는 자체 개발 소스만 관리합니다. 단일 파일 빌드 방식과 최종 제출 형식 및 추가 라이브러리 허용 범위는 수업 규정을 확인합니다.

## 3. 최초 1회: 개발 환경 설정

아래 명령어는 Windows PowerShell 또는 VS Code 터미널 기준입니다. Git과 Python이 설치되어 있어야 하며, 각자 수업 CARLA 배포판이 준비되어 있어야 합니다. GitHub 저장소 소유자의 Collaborator 초대를 수락해야 push할 수 있습니다.

### Step 1. Clone

프로젝트를 저장할 폴더에서 실행합니다.

```powershell
git clone https://github.com/JunminHwang/EME3081_41_1_Racing.git
cd EME3081_41_1_Racing
git status
git branch -a
python --version
```

### Step 2. 담당 브랜치 선택

아래 세 명령 중 **자신의 역할에 해당하는 것 하나만** 실행합니다.

| 역할 | 명령어 |
|---|---|
| Path Planning | `git switch path-planning` |
| Velocity Planning | `git switch velocity-planning` |
| Vehicle Control | `git switch vehicle-control` |

브랜치는 이미 원격 저장소에 생성되어 있습니다. Clone 직후 `git switch`가 원격 브랜치를 추적하도록 로컬 브랜치를 만들 수 있습니다. 찾을 수 없으면 `git fetch origin` 후 다시 실행합니다.

```powershell
git branch --show-current
git status
```

처음 commit할 때 이름/이메일 설정이 필요하면 아래 예시의 값을 자신의 GitHub 계정에 맞게 바꿉니다. 공개 저장소라면 GitHub에서 제공하는 noreply 이메일을 사용할 수 있습니다.

```powershell
git config user.name "YOUR_NAME"
git config user.email "YOUR_EMAIL"
```

### Step 3. 초기 코드 확인

```powershell
python -m unittest discover -s tests -v
python build_student.py
```

테스트 실패나 빌드 오류가 있으면 해결한 뒤 진행합니다. 위 테스트는 기초적인 수학 및 코드 동작 검사용이며 실제 CARLA 주행 성공을 보장하지 않습니다.

## 4. 각 역할별 개발 방법

### A. Path Planning

- 작업 브랜치: `path-planning`
- 수정 대상: `path_planner.py`
- 핵심 함수: `plan_path(points)`

현재 코드:

```python
def plan_path(points):
    return list(points)
```

입력은 주행 순서대로 정렬된 기본 경로의 (x, y) 좌표입니다. 단위는 m, 기준은 CARLA 월드 좌표입니다. 입력 튜플은 변경하지 말고 새 경로를 반환합니다.

개발할 부분은 함수 내부입니다. 기본 경로를 읽는 작업은 통합 코드에서 이미 수행합니다. 별도의 CSV 로더나 차량 제어기는 만들 필요가 없습니다.

```python
def plan_path(points):
    planned = list(points)
    # TODO: 장애물 회피 경로 생성
    # TODO: 경로 평활화 및 주행 가능 여부 확인
    return planned
```

위 예시는 알고리즘을 아직 구현하지 않은 뼈대입니다.

확인할 사항:

- 주행 방향과 월드 좌표계를 유지하고 폐곡선이 연결되는지 확인합니다.
- 연속 중복점, 갑작스러운 방향 반전, 과도한 곡률을 피합니다.
- 차량 폭과 추종 오차를 포함한 장애물 및 도로 경계 여유를 검증합니다.
- 연습 맵의 특정 좌표에만 의존하는 코드는 지양합니다.
- 현재 함수에는 장애물 입력 인자가 없습니다. 회피 알고리즘에 장애물 정보가 필요하면 수업에서 허용한 정보만 사용하고 팀 합의로 인터페이스를 확장합니다. 현재 구조는 시작 시 한 번 경로를 생성하며 동적 재계획은 구현하지 않았습니다.

### B. Velocity Planning

- 작업 브랜치: `velocity-planning`
- 수정 대상: `velocity_planner.py`
- 핵심 함수: `plan_velocity(path)`

현재 코드:

```python
from config import TARGET_SPEED

def plan_velocity(path):
    return [TARGET_SPEED] * path.n
```

입력은 Path Planning 결과를 전처리한 `ReferencePath` 객체입니다. 필요한 곡률과 거리는 이미 계산되어 있으므로 다시 CSV를 읽거나 자체 곡률 계산기를 만들 필요가 없습니다.

| 속성 | 내용 |
|---|---|
| `path.n` | 경로 점 개수 N |
| `path.points[i]` | i번째 경로 좌표 (x, y), m |
| `path.s[i]` | i번째 점까지 누적 거리, m |
| `path.yaw[i]` | 경로 접선 방향, rad |
| `path.kappa[i]` | 부호 있는 곡률, 1/m |
| `path.segments[i][2]` | 다음 점까지 거리, m |
| `path.length` | 폐곡선 전체 길이, m |

주의: `path.s`는 N+1개 원소로 마지막 값은 전체 길이입니다. 각 경로 점과 대응하는 누적 거리는 `path.s[:-1]`입니다. 마지막 점에서 첫 점으로 돌아가는 구간도 고려해야 합니다.

개발할 부분:

```python
def plan_velocity(path):
    speeds = [TARGET_SPEED] * path.n
    # TODO: 곡률 기반 속도 상한 설정
    # TODO: 가속/감속 한계를 반영한 프로파일
    return speeds
```

출력은 경로 점 순서와 정확히 대응하는 길이 N의 목표 속도 배열입니다. 모든 값은 유한하고 0 이상이어야 하며 단위는 m/s입니다. 경로가 수정되면 동일한 새 경로를 바탕으로 프로파일을 다시 생성합니다.

권장 개발 순서: 일정 속도 → 곡률에 따른 속도 상한 → Forward/Backward Pass로 가감속 제약 반영. 곡률이 큰 곳뿐 아니라 커브에 진입하기 전에도 감속하도록 설계합니다.

### C. Vehicle Control

- 작업 브랜치: `vehicle-control`
- 수정 대상: `vehicle_controller.py`
- 핵심 클래스 및 함수: `StanleyBaseline.__init__()`, `StanleyBaseline.step()`

초기 구현은 차량 원점 기준 Modified Stanley와 P 속도 제어입니다.

```python
class StanleyBaseline:
    def __init__(self, path, speeds):
        # 경로와 목표 속도 프로파일 저장
        ...

    def step(self, x, y, yaw, speed):
        # 최근접 경로 위치, 방향/횡방향 오차 계산
        # Stanley 조향각 및 P 속도 제어 계산
        return throttle, steer, brake
```

위 코드는 인터페이스 설명용이며, 실제 파일에 이미 구현된 코드를 대체할 필요는 없습니다.

입력 `x, y`는 m, `yaw`는 rad, `speed`는 m/s입니다. 목표 속도는 현재 경로상 위치 s에 대응하는 값을 보간하여 사용합니다.

| 출력 | 범위 |
|---|---|
| throttle | 0 ~ 1 |
| steer | -1 ~ 1 (정규화 입력, 각도 아님) |
| brake | 0 ~ 1 |

개발할 부분: 좌표계와 조향 부호 검증, 저속 완주, Stanley 게인 튜닝, 조향 포화 및 진동 분석, 속도 추종 검증. Path Planning 및 Velocity Planning 코드를 직접 수정하지 않아도 입력 계약을 유지하면 변경 결과가 반영됩니다.

로그 연동을 위해 `self.last`의 현재 항목 순서도 유지합니다. 로그 형식을 바꾸려면 통합 파일의 CSV 헤더와 인덱스를 함께 수정해야 합니다.

### 공통 인터페이스

```python
points = load_xy(filename)
planned = plan_path(points)
path = ReferencePath(planned)
speeds = plan_velocity(path)
controller = StanleyBaseline(path, speeds)
```

이 과정은 현재 `student_controller.py`의 `make_controller()`에서 실행합니다. 같은 경로 객체를 속도 계획과 차량 제어가 공유하므로 수동으로 중간 CSV를 주고받을 필요는 없습니다.

빌드 도구는 소스 모듈들을 정해진 순서대로 합칩니다. 로컬 모듈 import는 파일 최상단의 `from 모듈명 import 이름` 형태를 사용하고, 서로 같은 전역 함수/변수 이름을 만들거나 import 별칭에 의존하지 않도록 합니다. 새 모듈 추가 시 빌드 목록을 합의하여 수정합니다. 외부 라이브러리가 필요하면 허용 여부와 실행 환경을 먼저 확인합니다.

## 5. 매일 작업할 때: 수정 → 테스트 → Commit → Push

아래는 Vehicle Control 기준 예시입니다. 다른 두 팀원은 브랜치명과 수정 파일명을 자기 역할에 맞게 바꿉니다.

### Step 1. 다른 팀원이 반영한 최신 코드 가져오기

작업 시작 전 현재 파일에 미커밋 변경이 없는지 확인합니다. 변경 사항이 있으면 먼저 자신의 브랜치에 commit하거나 별도로 보관합니다.

```powershell
git switch vehicle-control
git status
git pull --ff-only origin vehicle-control
git fetch origin
git merge origin/main
```

여기서 `git merge origin/main`은 최신 통합 코드를 **내 작업 브랜치에** 가져오는 것입니다. `main`을 직접 수정하는 명령이 아닙니다.

### Step 2. 담당 파일 수정

VS Code에서 담당 Python 파일을 수정합니다. 통합 인터페이스나 공통 설정을 바꿔야 할 경우 팀원에게 먼저 공유합니다.

### Step 3. 단위 테스트 및 빌드

Git 저장소 루트에서 실행합니다.

```powershell
python -m unittest discover -s tests -v
python build_student.py
```

기능 변경에 맞는 테스트를 추가합니다. 기존 Baseline 테스트가 초기 임시 Planning의 동작을 전제로 하는 부분은 새 알고리즘에 맞게 검토하되 테스트를 단순히 삭제하여 통과시키지 않습니다.

### Step 4. 실제 CARLA에서 실행

빌드 후 `dist/student_controller.py`를 수업 배포판의 `serial_gateway/student_controller.py`로 복사합니다. 기존 학생 코드와 이전 로그는 먼저 별도 보관합니다.

PowerShell 예시 (Git 저장소 루트에서 실행):

```powershell
$gatewayDir = Read-Host "serial_gateway 폴더의 전체 경로"
$student = Join-Path $gatewayDir "student_controller.py"
if (-not (Test-Path $student)) { throw "serial_gateway 경로를 확인하세요." }
Copy-Item $student "$student.$(Get-Date -Format yyyyMMdd_HHmmss).bak"
Copy-Item .\dist\student_controller.py $student
```

시뮬레이터를 종료한 상태에서 배포 파일을 교체합니다. 다음 순서로 각각 실행합니다.

1. 배포판 루트에서 `StartSimulator.bat` 실행.
2. `serial_gateway` 폴더에서 `start_erp42_practice.bat` 실행.
3. 차량 스폰이 완료되면 새 PowerShell에서 같은 `serial_gateway` 폴더로 이동하여 `start_student_controller.bat` 실행.

```powershell
.\start_student_controller.bat
```

별도의 로컬 XY 경로를 시험하거나 로그 이름을 지정하려면 배치 파일 대신, `serial_gateway`에서 배포된 Python으로 실행합니다.

```powershell
..\runtime\Python312\python.exe student_controller.py --path reference_path.csv --log test_run.csv
```

기본 로그는 `stanley_v1_log.csv`입니다. 동일한 파일명으로 재실행하면 덮어씁니다. 테스트 종료는 Ctrl+C로 진행합니다. 차량을 재스폰하거나 경로를 변경했다면 제어 프로그램을 재실행합니다.

처음에는 장애물 없는 환경과 낮은 목표 속도에서 확인합니다. 경로 이탈이나 조향 이상이 발생하면 즉시 종료하고 원인을 분석합니다.

### Step 5. 변경 내용 확인 및 Commit

다시 Git 저장소 루트로 돌아와 실행합니다. `git add .` 대신 변경할 파일을 직접 지정하는 것을 권장합니다.

```powershell
git status
git diff
git add vehicle_controller.py
git diff --staged
git commit -m "Improve Stanley tracking stability"
```

| 역할 | add 명령어 예시 | Commit 메시지 예시 |
|---|---|---|
| Path Planning | `git add path_planner.py` | Improve obstacle avoidance path |
| Velocity Planning | `git add velocity_planner.py` | Add curvature-based speed profile |
| Vehicle Control | `git add vehicle_controller.py` | Improve Stanley tracking stability |

함께 수정하기로 합의한 테스트·공통 파일이 있다면 명시적으로 추가합니다. 수업 파일, 로컬 CSV, 로그 또는 개인정보가 포함되지 않았는지 staged diff를 확인합니다.

### Step 6. 원격 저장소에 Push

```powershell
git push origin vehicle-control
```

다른 역할은 각각 `git push origin path-planning`, `git push origin velocity-planning`을 사용합니다.

Commit은 로컬에 저장하는 것이고, Push는 GitHub에 올리는 것입니다. 이 시점에는 아직 `main`에 반영되지 않습니다.

## 6. GitHub에서 병합하기 (Pull Request)

```mermaid
flowchart LR
    A["내 작업 브랜치"] --> B["Commit / Push"]
    B --> C["Pull Request"]
    C --> D["팀원 리뷰 / 테스트"]
    D --> E["main 병합"]
    E --> F["각자 최신 main 동기화"]
```

### Step 1. Pull Request 생성

1. [GitHub 저장소](https://github.com/JunminHwang/EME3081_41_1_Racing)로 이동합니다.
2. **Pull requests → New pull request**를 클릭합니다. 방금 push했다면 Compare & pull request 버튼을 사용할 수도 있습니다.
3. **base: main**, **compare: 본인의 작업 브랜치**를 선택합니다. 방향이 반대가 아닌지 확인합니다.
4. Files changed에서 의도한 파일만 변경되었는지 확인하고 제목과 설명을 작성합니다.
5. Create pull request를 누릅니다.

PR 설명 예시:

```text
Title: [Vehicle Control] Improve Stanley tracking stability

- 변경 내용: 횡방향 오차 보정 개선
- 수정 파일: vehicle_controller.py
- 테스트: 단위 테스트 결과 / CARLA 실행 결과
- 파라미터: STANLEY_K, TARGET_SPEED, SPEED_KP
- 미검증 사항: 고속 및 장애물 환경
```

실제로 수행한 테스트만 통과했다고 기록합니다. 미실행 테스트는 명시합니다.

### Step 2. 팀원 리뷰 및 병합

- 팀원 한 명 이상이 변경 내용을 확인합니다. 공통 인터페이스가 바뀌는 PR이면 세 명이 먼저 합의합니다.
- 단위 테스트·빌드 및 필요한 CARLA 테스트를 수행합니다. 문제가 있으면 담당 브랜치에서 수정하고 다시 push하면 같은 PR에 자동 반영됩니다.
- GitHub PR 화면에서 **Create a merge commit** 방식으로 병합합니다(병합 권한이 있는 팀원이 수행). 작업 브랜치를 계속 사용할 것이므로 Delete branch를 누르지 않습니다.
- 병합 완료 후 나머지 두 팀원에게 변경 사항을 공유합니다.

`main`에는 검증된 통합 코드만 두는 것을 원칙으로 합니다. 기능을 모두 완성할 때까지 기다리지 말고 작동하는 작은 단위로 PR을 생성합니다.

### Step 3. 병합된 최신 코드 동기화

PR이 병합되면 **세 팀원 모두** 자신의 로컬 환경에서 최신 코드를 가져옵니다. 예시는 Vehicle Control 브랜치입니다.

```powershell
git status
git switch main
git pull --ff-only origin main
git switch vehicle-control
git merge main
git push origin vehicle-control
```

미커밋 변경이 없는 상태에서 진행합니다. 이후 다시 담당 파일을 수정합니다. 다른 팀원은 자기 브랜치명으로 바꿉니다.

## 7. Merge Conflict가 발생하면

보통 같은 파일의 같은 부분을 두 사람이 수정했을 때 발생합니다. 충돌이 났다고 무조건 상대 코드를 덮어쓰거나 강제 push하지 않습니다.

작업 브랜치에서 최신 main을 합치다가 충돌이 발생한 경우:

```powershell
git status
```

1. VS Code에서 충돌 파일을 열고 Current / Incoming 변경 내용을 비교합니다.
2. 양쪽 기능을 유지할 수 있도록 팀원과 합의하여 직접 수정합니다.
3. 충돌 표시(`<<<<<<<`, `=======`, `>>>>>>>`)가 모두 제거되었는지 확인합니다.
4. 해결한 파일을 add하고 merge commit을 완료한 뒤 테스트합니다.

```powershell
git add <해결한_파일명>
git commit -m "Resolve merge conflict with main"
python -m unittest discover -s tests -v
python build_student.py
git push origin vehicle-control
```

`<해결한_파일명>` 부분은 실제 파일명으로 대체합니다. 충돌 해결 방향이 확실하지 않으면 진행 중인 merge를 `git merge --abort`로 중단하고 팀원에게 문의합니다. `git push --force`는 사용하지 않습니다.

## 8. 튜닝 및 실험 기록

초기에는 전체 제어 시스템의 주요 튜닝 변수 3개만 사용합니다.

```python
# config.py
STANLEY_K = 1.65   # 횡방향 오차 복귀 강도
TARGET_SPEED = 3.0 # 초기 일정 목표 속도 (m/s)
SPEED_KP = 0.8     # 속도 오차 보정 강도
```

나머지는 우선 차량 물리 상수 또는 고정 설정으로 유지합니다. Velocity Planning 완성 후 SPEED_KP를 확정값으로 고정하고, 필요하면 허용 횡가속도 등 속도 계획의 핵심 파라미터를 세 번째 튜닝 변수로 채택합니다. Path Planning의 내부 알고리즘 설정은 별도로 합의합니다.

한 번에 하나의 튜닝 변수만 변경하고, 동일 조건에서 비교합니다.

| 확인 항목 | 의미 |
|---|---|
| 완주 여부 / 충돌 및 경로 이탈 | 안정성 |
| CTE RMSE / 최대 CTE | 경로 추종 정확도 |
| 속도 오차 / 조향 변화 | 제어 성능 |
| Lap time | 주행 효율 |

각 실험의 commit SHA, 브랜치, 맵/장애물 조건, 파라미터, 실행 결과, 로그 파일명을 기록합니다. 로그 시간 열은 현재 wall-clock 기준이므로 공식 Lap time과 구분합니다. CSV 로그는 로컬에 보관하고 공유가 허용된 경우에만 별도 전달합니다.

## 9. 저장소 관리 규칙

- `main`에 직접 push하지 않고 담당 브랜치와 PR을 사용합니다.
- 현재 저장소는 공개 상태입니다. 수업 제출 전 Private 전환을 권장하며, 수업 제공 파일 및 외부 소스, 개인정보를 올리지 않습니다.
- `gateway/`, `_internal/`, `runtime/`, 지도·경로 CSV, 로그, 생성된 `dist/`는 GitHub에 업로드하지 않습니다.
- 수업 제공 코드 및 실행 환경은 임의로 수정하지 않습니다.
- 실제 테스트를 수행하지 않았다면 성공했다고 기록하지 않습니다.
- 다른 사람의 브랜치를 허락 없이 수정하거나 삭제하지 않습니다.

## 10. 자주 사용하는 명령어

| 명령어 | 기능 |
|---|---|
| `git status` | 현재 변경 사항 확인 |
| `git branch --show-current` | 현재 작업 브랜치 확인 |
| `git fetch origin` | GitHub의 최신 변경 정보 가져오기 |
| `git merge origin/main` | 최신 통합 코드를 현재 브랜치에 병합 |
| `git diff` | 수정한 코드 확인 |
| `git add 파일명` | 커밋할 파일 선택 |
| `git commit -m "메시지"` | 변경 이력 로컬 저장 |
| `git push origin 브랜치명` | 해당 브랜치 변경을 GitHub에 업로드 |
| `python build_student.py` | CARLA 실행용 단일 파일 생성 |

## Algorithm reference

S. Thrun et al., "Stanley: The Robot That Won the DARPA Grand Challenge," Journal of Field Robotics, 2006. 현재 구현은 차량 원점 기반 오차 및 곡률 feedforward를 포함한 변형 제어기이며 원 논문의 제어기를 그대로 재현한 것은 아닙니다.
