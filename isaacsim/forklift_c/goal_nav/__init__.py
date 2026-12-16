"""Forklift C 목적지 명령 주행 (goal_nav.sh).

목적지 이름 (config/goal_nav.yaml 의 destinations) 이나 자세를 명령으로 받으면, 지금 자세에서 그곳까지 Hybrid A*
(scene/forklift_nav 의 격자 · 계획기) 로 경로를 만들고 조향 제어기 (forklift_b/path_tracking) + 속도 PID 로 따라갑니다.
project 의 지게차 코드 (forklift_b/forklift_rig.py · forklift_safety.py, conveyor_diverter/forklift_cell*.py) 는 쓰지 않습니다.

Isaac Sim 없이 import 됩니다 (numpy · scipy · PyYAML). Isaac Sim 쪽은 run_isaac.py 가 SimulationApp 을 띄운 뒤 import 합니다.
"""
