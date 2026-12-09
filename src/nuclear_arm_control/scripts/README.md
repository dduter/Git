# Day 1-2 Isaac Sim PoC Scripts

공용 GPU 노트북(또는 데스크탑)에서 아래 순서대로 실행해 핵심 물리·성능을 먼저 확인합니다.

## 1. PoC 1 — KUKA KR210 + 180kg 200L 드럼 → 속 빈 320L 오버팩 삽입 검증
```bash
cd ~/rokey_project_b1_pjt3
isaac_python src/nuclear_arm_control/scripts/poc1_kuka_overpack.py
```
- 확인 포인트:
  1. 터미널에 `KUKA KR210`의 관절(DOF) 목록이 정상 출력되는지 확인
  2. `180kg` 200L 드럼이 `320L` 오버팩(12면 벽체 Collider) 안으로 튕김 없이 안착하는지 확인

## 2. PoC 2 — 2-라인(Clean / Quarantine) 차폐 저장동 + 로봇 4대 동시 구동 FPS 확인
```bash
cd ~/rokey_project_b1_pjt3
isaac_python src/nuclear_sim_bridge/scripts/poc2_facility_2lane_scene.py
```
- 확인 포인트:
  1. `KUKA #1·#2`, `Forklift B`, `Nova Carter` 4대가 동시에 떴을 때 **20~30 FPS 이상** 유지되는지 확인
  2. `scene/env_facility_2lane_poc.usd` 파일이 정상 생성되는지 확인

## 3. PoC 3 — KUKA KR210 #2 상단 림 클램프 + 320L 오버팩 무충격 안착(`0.05 m/s`) + 뚜껑 밀봉
```bash
cd ~/rokey_project_b1_pjt3
isaac_python src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py
# 최대 하중 180kg 검증 시:
isaac_python src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py --mass 180
```
- 확인 포인트:
  1. `KUKA KR210` 관절/링크명 및 플랜지 축이 자동 감지되어 `logs/system_debug.log`에 기록되는지 확인
  2. `150~180kg` 200L 드럼을 상단 림 클램프(`FixedJoint`)로 들어 올려 `320L` 오버팩(좌우 여유 `40mm`) 바닥에 **`0.05 m/s` 저속 안착(낙하 `0 mm`) → `5 kg` 뚜껑 밀봉**까지 완료되는지 확인
  3. 최종 `drum_Z`, `drum_radial_err`, `lid_Z` 출력 및 `logs/collision_error.jsonl` 충돌 건수(목표: 0건) 확인
