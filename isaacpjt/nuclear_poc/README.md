# Day 1-2 Isaac Sim PoC Scripts

공용 GPU 노트북(또는 데스크탑)에서 아래 순서대로 실행해 핵심 물리·성능을 먼저 확인합니다.

## 1. PoC 1 — KUKA KR210 + 180kg 200L 드럼 → 속 빈 320L 오버팩 삽입 검증
```bash
cd ~/rokey_project_b1_pjt3
isaac_python isaacpjt/nuclear_poc/poc1_kuka_overpack.py
```
- 확인 포인트:
  1. 터미널에 `KUKA KR210`의 관절(DOF) 목록이 정상 출력되는지 확인
  2. `180kg` 200L 드럼이 `320L` 오버팩(12면 벽체 Collider) 안으로 튕김 없이 안착하는지 확인

## 2. PoC 2 — 2-라인(Clean / Quarantine) 차폐 저장동 + 로봇 4대 동시 구동 FPS 확인
```bash
cd ~/rokey_project_b1_pjt3
isaac_python isaacpjt/nuclear_poc/poc2_facility_2lane_scene.py
```
- 확인 포인트:
  1. `KUKA #1·#2`, `Forklift B`, `Nova Carter` 4대가 동시에 떴을 때 **20~30 FPS 이상** 유지되는지 확인
  2. `scene/env_facility_2lane_poc.usd` 파일이 정상 생성되는지 확인
