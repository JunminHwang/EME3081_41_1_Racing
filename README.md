# EME3081_41_1_Racing

2026-2 Mobile System Control Term Project – Autonomous Racing

## 상태
Modified Stanley + P speed control의 저속 baseline. 경로/속도 계획은 임시 함수입니다. 실제 시뮬레이터 주행 및 최종 맵 검증 전입니다. 장애물 없는 연습 환경에서 먼저 시험하세요.

## 역할 및 브랜치

| Branch | 수정 대상 |
|---|---|
| main | 통합 코드 (PR로 반영) |
| path-planning | path_planner.py |
| velocity-planning | velocity_planner.py |
| vehicle-control | vehicle_controller.py |

공통 파일: reference_path.py, config.py, student_controller.py, build_student.py, tests/.
인터페이스나 공통 파일 변경은 팀원 합의 후 진행합니다.

## 데이터 계약
1. `plan_path(points)`: 입력은 순서가 있는 (x,y) 튜플, 출력은 주행 순서대로 정렬한 폐곡선 좌표 (m). 마지막에 첫 점을 중복할 필요 없음. 충분한 경계/장애물 여유는 계획 담당자가 검증.
2. `ReferencePath`: 경로의 points, yaw (rad), kappa (1/m), segments; s는 n+1개, 마지막은 전체 길이. s[:-1]은 n개 vertex 위치. 모든 좌표와 yaw는 동일한 월드 기준.
3. `plan_velocity(path)`: 동일 path의 n개 vertex마다 유한하고 음이 아닌 목표 속도 (m/s) 반환. 경로 변경 시 재계산.
4. `StanleyBaseline(path, speeds).step(x,y,yaw,speed)`: 상태에서 (throttle,steer,brake) 반환. 범위는 각각 [0,1], [-1,1], [0,1]. 속도는 경로상 s에서 보간.
5. `student_controller.py`: 모듈 초기화, 실행, 로깅. 현재는 실행 전에 정적 경로/속도 프로파일을 생성하며 동적 장애물 재계획은 미구현.

## 실행 (Windows PowerShell)

각자 수업 배포판을 별도로 설치하고 원본은 유지하세요. 이 저장소에는 수업 제공 파일, 지도, 로그, 외부 소스가 포함되지 않습니다.

```powershell
git clone https://github.com/JunminHwang/EME3081_41_1_Racing.git
cd EME3081_41_1_Racing
python -m unittest discover -s tests -v
python build_student.py
```

생성된 `dist/student_controller.py`만 로컬 배포판의 학생 코드 위치에 복사합니다(기존 파일 백업). 기존 경로 CSV와 실행 도구는 그대로 사용합니다. 필요한 경우 실행 시 `--path`로 다른 로컬 XY CSV를 지정합니다. 차량을 재스폰하거나 경로를 변경하면 제어 프로그램을 다시 실행하세요.
빌드 도구는 로컬 모듈들을 순서대로 합칩니다. 모듈 간 import는 top-level from-import를 사용하고 전역 이름 충돌을 피하세요. 최종 제출 형식은 수업 안내를 확인합니다.

## 튜닝

config.py의 세 값만 초기 튜닝:
- STANLEY_K = 1.65
- TARGET_SPEED = 3.0 m/s
- SPEED_KP = 0.8

기타 상수는 차량 및 알고리즘의 고정 설정입니다. 실제 조향 응답, 맵, 동역학 검증이 필요합니다. 제한 속도, 제동 프로파일, 장애물 회피는 향후 개발합니다.

## 협업

```powershell
git switch main
git pull
git switch vehicle-control
git merge main
# 담당 파일 수정 후
git add vehicle_controller.py
git commit -m "Improve tracking"
git push origin vehicle-control
```

GitHub에서 담당 브랜치 → main Pull Request를 열고, 코드 리뷰와 통합 테스트 후 병합합니다. 다른 역할도 동일하게 진행합니다. 커밋에 수업 제공 자료, 경로 데이터, 로그 또는 개인 정보를 넣지 마세요.

## Algorithm reference

S. Thrun et al., "Stanley: The Robot That Won the DARPA Grand Challenge," Journal of Field Robotics, 2006. This implementation is an actor-origin modified variant with curvature feedforward, not a reproduction of the original controller.
