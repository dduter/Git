# 인수인계 — yongsoo

## 작업 상태

- 기준 환경은 Ubuntu 24.04, RTX 4070 SUPER 12 GB, Isaac Sim 5.1, ROS 2 Jazzy입니다.
- Cam1 영상은 `/facility/scanner/image`로 전송하고, 새 `nuclear_vision` 노드가 CPU에서 `best.pt`로 판정해 `/facility/scanner/verdict`로 반환합니다. 검출이 없으면 시설 센서와 드럼 정보로 분기합니다.
- Cam1과 작업장 깊이 카메라는 공정 이벤트에 맞춰 일반 렌더 틱에서 프레임을 읽습니다. ARM #1은 드럼 상면을 검사한 뒤 픽업하고, ARM #3은 뚜껑 위치와 틈새를 검사한 뒤 체결합니다.
- ARM #2 이송 중 J6 각도 경계에서 생기던 큰 회전을 수정했습니다. 열린 V-밴드 레버는 빈 오버팩 공급 때부터 장착됩니다.
- `--manager-dispatch`에서 관제는 Forklift B 배차 요청을 받아 명령을 발행합니다. 밀봉 오버팩은 대기 중인 일반 팔레트보다 우선합니다.
- 오버팩 임무에서 지게차는 남측 출고 도크로 후진 접근하며 격리 차폐문에만 개방을 요청합니다. Nova Carter는 `--no-patrol`에서 ROS 2 Nav2로 운행할 수 있습니다.

## 검증과 남은 사항

- 관련 CPU 테스트 138개 통과. ROS 2 패키지 4개 빌드 확인.
- Isaac Sim에서 Cam1 실제 ROS 2 판정 4건, ARM #1 깊이 검사 후 픽업 2건, ARM #2 드럼 적입을 확인했습니다. ARM #3 단독 실행에서 안착 틈새 1.0 mm와 레버 잠금을 확인했습니다.
- 이전 GUI 세션에서는 Cam1 미검출 8건이 센서값으로 분기됐습니다. Nav2 순찰은 B·A 지점 도착과 에어록 통과까지 확인했습니다.
- 최종 지게차 경로 재현에서 청정문 개방률 0을 유지하며 남측 도크까지 도달했습니다. 출고 팔레트 포켓 정렬이 반복되어 실제 픽업과 Q1 적치는 확인하지 못했습니다. 포크 끝과 팔레트 포켓의 실제 위치·각도부터 대조하세요.
- 전체 GUI 구성의 FPS 및 픽업부터 반출까지 연속 공정 검증은 남아 있습니다.

## 실행

- 통합 실행 절차는 `isaacsim/scene/facility/README.md`, 비전 노드 설치는 `src/nuclear_vision/README.md`를 참고하세요.
- GPU 실행 전에 `pc-mon`과 로컬 AI 프로세스를 확인합니다. Isaac Sim은 ROS 경로 환경 변수를 해제한 뒤 `isaac-safe`와 `ROS_DOMAIN_ID=59`를 사용합니다.
- `isaacsim/__init__.py`와 `isaacsim/scene/__init__.py`는 생성하지 않습니다.
