# EME3081_41_1_Racing

2026-2 모바일시스템제어 Term Project | ERP42 Autonomous Racing

## 개발 목표
새로운 맵에서 안정적으로 완주하고 장애물 회피와 주행 시간을 개선한다. 조교 제공 배포판의 `serial_gateway/student_controller.py`만 교체한다. 별도의 빌드 단계는 없다.

## 코드와 역할
세 사람 모두 **student_controller.py 한 파일만** 수정하되 담당 구역을 지킨다. 함수 및 클래스 인터페이스는 팀 합의 없이 바꾸지 않는다.

| 구역 | 담당 | 주요 함수/클래스 |
|---|---|---|
| 01 SHARED CONFIGURATION | 공통 | 차량 상수와 baseline 속도 |
| 02 REFERENCE PATH GEOMETRY | 공통 | ReferencePath, load_xy, clip, wrap |
| 03 PATH PLANNING | path-planning | plan_path, PP_* |
| 04 VELOCITY PLANNING | velocity-planning | plan_velocity, VELOCITY_* |
| 05 VEHICLE CONTROL | vehicle-control | StanleyBaseline, 제어 게인 |
| 06 CARLA ENTRY POINT AND LOGGING | 공통 | make_controller, compute_control, main |

```
reference_path.csv -> plan_path -> ReferencePath
    -> plan_velocity -> StanleyBaseline.step -> ControlCommand
```

공통 import 및 공통 구역 변경은 팀원에게 먼저 공유한다. 다른 구역을 일괄 포맷하거나 덮어쓰지 않는다. 각자 담당 파라미터도 해당 구역에서 관리한다. 새 외부 패키지는 추가하지 않는다.

## 최초 설정 / 구조 변경 직후
```powershell
git clone https://github.com/JunminHwang/EME3081_41_1_Racing.git
cd EME3081_41_1_Racing
git fetch origin
git switch main
git pull --ff-only origin main
```

기존 로컬 브랜치와 미커밋 코드는 먼저 보존한다. 구조 전환 후에는 최신 main에서 새 작업 브랜치를 만드는 것을 권장한다. 기존 브랜치의 모듈 코드를 무작정 merge하지 않는다.
예: `git switch -c vehicle-control/single-v1` 대신 기존 원격 브랜치 이름과 충돌하지 않는 `git switch -c vehicle-control-single-v1`.

## 작업 순서 (매 작업마다)
```powershell
git switch main
git pull --ff-only origin main
git switch -c vehicle-control-single-v2
# student_controller.py의 본인 구역만 편집
python -m py_compile student_controller.py
python -m unittest discover -s tests -v
git diff -- student_controller.py
git add student_controller.py
git commit -m "[VC] Improve tracking"
git push -u origin vehicle-control-single-v2
```

브랜치명과 커밋 메시지는 역할과 작업에 맞게 정한다. GitHub에서 base=main으로 PR을 생성하고 팀 리뷰 및 주행 검증 후 merge commit으로 병합한다. 다음 작업은 최신 main에서 새 브랜치를 만든다. 작업 중 main이 갱신되었다면 본인 브랜치에서 `git fetch origin` 및 `git merge origin/main` 후 충돌을 직접 검토하고 다시 테스트한다. main 직접 push 또는 force push 금지. 단일 파일이어도 같은 줄을 수정하면 충돌할 수 있다.

## CARLA 실행 (빌드 불필요)
Git 저장소 루트에서 PowerShell:
```powershell
$gatewayDir = Read-Host "수업 배포판 serial_gateway 전체 경로"
$student = Join-Path $gatewayDir "student_controller.py"
if (-not (Test-Path $student)) { throw "serial_gateway 경로 확인" }
Copy-Item $student "$student.$(Get-Date -Format yyyyMMdd_HHmmss).bak"
Copy-Item .\student_controller.py $student
```
실행 중인 학생 프로그램을 종료한 후 교체한다. 조교 배포판의 StartSimulator.bat → serial_gateway/start_erp42_practice.bat → start_student_controller.bat 순서로 실행한다. gateway, _internal, reference_path.csv는 수정하지 않는다.

```powershell
# serial_gateway에서 (실제 배치된 장애물에 맞춰 설정)
$env:RACING_OBSTACLES = "1,3"
$env:RACING_SPEED_MODE = "baseline"
.\start_student_controller.bat
```
장애물 미지정 시 연습 맵 4개 태그를 모두 피한다. "none"은 장애물이 실제로 없을 때만 사용한다. 최종 맵 장애물 좌표 및 도로 폭은 별도 확인이 필요하다.
baseline은 3 m/s 제한; racing은 속도 담당자가 제시한 실험 파라미터(최대 15.28 m/s)를 활성화한다. 충분한 저속 검증 후에만 racing을 사용한다. FISTA 경로 최적화는 기본 활성화; PP_RACE_HALF_WIDTH=0이면 코사인 회피 모드. 경로 검사 경고가 뜨면 주행하지 말고 확인한다. 현재 검사 자체는 경고만 출력한다.

시스템 Python이 없으면 수업 배포판의 runtime/Python312/python.exe를 사용한다. Git에는 자체 코드와 테스트만 올리고 조교 제공 파일, 지도, CSV, 로그는 올리지 않는다.

## 검증
오프라인 테스트는 기하학, 장애물 태그 파싱, 경로 및 속도 배열, Stanley 제어, CSV 통합을 점검한다. 테스트가 통과하더라도 실제 CARLA 및 최종 맵 주행을 보장하지 않는다. 주행 전 경로 안전성, CTE, 속도 추종, 충돌, 랩타임을 기록한다.
