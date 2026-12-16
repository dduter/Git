"""Forklift B 단독 주행 (forklift.sh): 반입 라인 맵 위에서 AMR 지도로 Hybrid A* 경로를 만들고 Stanley 또는 LQI + 속도 PID 로 따라감.

Isaac Sim 없이 import 됩니다 (numpy · scipy · PyYAML). Isaac Sim 쪽은 run_isaac.py 가 SimulationApp 을 띄운 뒤 import 합니다.
"""
