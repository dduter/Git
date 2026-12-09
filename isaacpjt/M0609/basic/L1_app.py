from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

from isaacsim.core.version import get_version

print("Isaac Sim 버전:", get_version()[0])

while simulation_app.is_running():
    simulation_app.update()

simulation_app.close()
