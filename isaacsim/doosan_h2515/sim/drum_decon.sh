#!/usr/bin/env bash
# Doosan H2515 washing a 200 L drum that is not turned (contamination maps, spray, radiation monitor).
#   bash isaacsim/doosan_h2515/sim/drum_decon.sh                          GUI, ceiling booth cell, one wash cycle
#   bash isaacsim/doosan_h2515/sim/drum_decon.sh --headless --validate    checks + full cycle + report
#   bash isaacsim/doosan_h2515/sim/drum_decon.sh --pedestal [...]         the earlier pedestal cell
#   bash isaacsim/doosan_h2515/sim/drum_decon.sh --import                 URDF -> usd/h2515/
#   bash isaacsim/doosan_h2515/sim/drum_decon.sh --workspace [...]        offline workspace study / plan (no simulator)
# A --config given after these picks another cell file.
set -euo pipefail
H2515_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
SCENE_DIR="$(cd -- "$H2515_DIR/../scene" && pwd)"
if [[ -f "$SCENE_DIR/config/isaac.env" ]]; then
    source "$SCENE_DIR/config/isaac.env"
fi
H2515_ISAAC="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
H2515_RUNNER="${ISAAC_SIM_PYTHON:-$H2515_ISAAC/python.sh}"
H2515_VENV="${ISAAC_SIM_VENV:-.venv}"
if [[ "$H2515_VENV" != /* ]]; then H2515_VENV="$SCENE_DIR/$H2515_VENV"; fi
# The scene venv is optional here: these scripts only need the packages bundled with Isaac Sim.
if [[ -x "$H2515_VENV/bin/python" ]]; then export PYTHONEXE="$H2515_VENV/bin/python"; fi
if [[ ! -x "$H2515_RUNNER" ]]; then
    echo "Isaac Sim Python을 찾을 수 없습니다: $H2515_RUNNER" >&2
    echo "isaacsim/scene/config/isaac.env 또는 ISAAC_SIM_ROOT / ISAAC_SIM_PYTHON 을 확인하세요." >&2
    exit 2
fi
# A sourced ROS 2 environment would put its own Python packages in front of Isaac Sim's.
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
# No cd: relative paths in the arguments (--config, --report, --out) stay relative to where it was called.
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
H2515_CONFIG="$H2515_DIR/drum_wash/config/drum_decon_ceiling.yaml"
case "${1:-}" in
    --import) shift; exec "$H2515_RUNNER" "$H2515_DIR/drum_wash/import_h2515.py" "$@" ;;
    --workspace)
        shift
        # Lula without the simulator: its prebundled wheel on the path of Isaac Sim's Python.
        export PYTHONPATH="$H2515_ISAAC/exts/isaacsim.robot_motion.lula/pip_prebundle"
        exec "$H2515_RUNNER" "$H2515_DIR/drum_wash/wash_workspace.py" "$@" ;;
    --pedestal) shift; H2515_CONFIG="$H2515_DIR/drum_wash/config/drum_decon_pedestal.yaml" ;;
esac
exec "$H2515_RUNNER" "$SCENE_DIR/drum_decon/sim_runner.py" --config "$H2515_CONFIG" "$@"
