# nova_carter (ROS 2)

Nova Carter 순찰 로봇만 쓰는 ROS 2 패키지입니다. Isaac Sim 쪽은 [isaacsim/nova_carter](../../../isaacsim/nova_carter/README.md), 순찰 주행 · 점검 노드는 [nuclear_fleet_nav](../nuclear_fleet_nav/README.md) 입니다.

| 패키지 | 내용 |
| --- | --- |
| [nuclear_patrol_kg](nuclear_patrol_kg/README.md) | 순찰 지식그래프: 팔레트 점검 기록 재생 · 드럼 위치 판정 근거 · 이력 비교 · 관제 Q&A. 드럼 DB 대시보드 (`nuclear_dashboard`) 가 씀 |

출처: 팀 저장소 `origin/yongsoo` 커밋 `f8daafc` 의 `src/nova_carter/nuclear_patrol_kg` 를 2026-12-17 에 옮김 (MIT).

- main 의 `nuclear_fleet_nav` 점검 로그에는 `manifest_snapshot` (점검 시작 때의 배치표) 이 아직 없습니다 (yongsoo 브랜치의 순찰 패키지에서 추가된 것). 그래서 `test_replay.py::test_session_keeps_registered_layout_across_manager_update` 하나가 실패하고, 재생할 때는 `--zones` · `--specs` 를 지정합니다.
- 순찰 중 실시간 판단 (`reasoner`, `kg:=true`) 은 yongsoo 브랜치의 `patrol.launch.py` 인자라 main 에서는 아직 띄우지 않습니다.
