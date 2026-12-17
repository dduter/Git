from pathlib import Path
import sys

project_src = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(project_src / "nuclear_fleet_nav")]
