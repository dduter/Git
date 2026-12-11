#!/usr/bin/env bash
set -euo pipefail
RADIATION_PACKAGE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$RADIATION_PACKAGE/config/isaac.env" ]]; then
    source "$RADIATION_PACKAGE/config/isaac.env"
fi
RADIATION_RUNNER="${ISAAC_SIM_PYTHON:-${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh}"
RADIATION_VENV="${ISAAC_SIM_VENV:-.venv}"
if [[ "$RADIATION_VENV" != /* ]]; then
    RADIATION_VENV="$RADIATION_PACKAGE/$RADIATION_VENV"
fi
# The demo only needs packages bundled with Isaac Sim (numpy, PyYAML, Pillow).
# A project venv is optional: use it when present, otherwise run Isaac's own Python.
if [[ -x "$RADIATION_VENV/bin/python" ]]; then
    export PYTHONEXE="$RADIATION_VENV/bin/python"
fi
if [[ ! -x "$RADIATION_RUNNER" ]]; then
    echo "Isaac Sim Python을 찾을 수 없습니다: $RADIATION_RUNNER" >&2
    echo "config/isaac.env 또는 ISAAC_SIM_ROOT / ISAAC_SIM_PYTHON 을 확인하세요." >&2
    exit 2
fi
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
cd "$RADIATION_PACKAGE"
exec "$RADIATION_RUNNER" "$RADIATION_PACKAGE/scripts/radiation_demo.py" "$@"
