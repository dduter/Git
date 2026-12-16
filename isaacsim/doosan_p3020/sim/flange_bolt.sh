#!/usr/bin/env bash
# Flange-bolted 320 L overpack + Doosan P3020 bolt runner: import the robot, check the camera, drive the bolts.
#   bash isaacsim/doosan_p3020/sim/flange_bolt.sh --import              URDF -> usd/p3020_bolt_runner/
#   bash isaacsim/doosan_p3020/sim/flange_bolt.sh --camera              wrist D455 over a bolt
#   bash isaacsim/doosan_p3020/sim/flange_bolt.sh --headless --loosen   tighten the eight bolts and take them out
#   bash isaacsim/doosan_p3020/sim/flange_bolt.sh --screw --headless    the same bolts on screw joints, CPU PhysX (intake line)
set -euo pipefail
P3020_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
SCENE_DIR="$(cd -- "$P3020_DIR/../scene" && pwd)"
if [[ -f "$SCENE_DIR/config/isaac.env" ]]; then
    source "$SCENE_DIR/config/isaac.env"
fi
P3020_RUNNER="${ISAAC_SIM_PYTHON:-${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh}"
P3020_VENV="${ISAAC_SIM_VENV:-.venv}"
if [[ "$P3020_VENV" != /* ]]; then P3020_VENV="$SCENE_DIR/$P3020_VENV"; fi
# The scene venv is optional here: these scripts only need the packages bundled with Isaac Sim.
if [[ -x "$P3020_VENV/bin/python" ]]; then export PYTHONEXE="$P3020_VENV/bin/python"; fi
if [[ ! -x "$P3020_RUNNER" ]]; then
    echo "Isaac Sim Python을 찾을 수 없습니다: $P3020_RUNNER" >&2
    echo "isaacsim/scene/config/isaac.env 또는 ISAAC_SIM_ROOT / ISAAC_SIM_PYTHON 을 확인하세요." >&2
    exit 2
fi
# A sourced ROS 2 environment would put its own Python packages in front of Isaac Sim's.
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
# No cd: relative paths in the arguments (--report, --image, --out) stay relative to where it was called.
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
case "${1:-}" in
    --import) shift; exec "$P3020_RUNNER" "$P3020_DIR/bolt_runner/import_p3020_bolt_runner.py" "$@" ;;
    --camera) shift; exec "$P3020_RUNNER" "$P3020_DIR/sim/p3020_d455_check.py" "$@" ;;
    --screw)  shift; exec "$P3020_RUNNER" "$P3020_DIR/sim/screw_bolt_check.py" "$@" ;;
    *)        exec "$P3020_RUNNER" "$P3020_DIR/sim/flange_bolt_check.py" "$@" ;;
esac
