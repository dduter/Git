#!/usr/bin/env bash
# Anomaly-detection models (models/): overlay venv on the Isaac Python, then run a script or module.
#   isaacsim/scene/intake_inspection/models.sh --setup
#       create .venv-models here and install requirements-models.txt
#   isaacsim/scene/intake_inspection/models.sh -m intake_inspection.models.load
#       download the weights into models/weights and smoke-test all three models
# Runs from isaacsim/scene, so modules are named intake_inspection.<...> like the rest of scene/.
set -euo pipefail
FEATURE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE="$(cd -- "$FEATURE/.." && pwd)"
source "$PACKAGE/config/isaac.env"
ISAAC_RUNNER="${ISAAC_SIM_PYTHON:-$ISAAC_SIM_ROOT/python.sh}"
MODELS_VENV="${ISAAC_MODELS_VENV:-$FEATURE/.venv-models}"
[[ "$MODELS_VENV" == /* ]] || MODELS_VENV="$FEATURE/$MODELS_VENV"
if [[ ! -x "$ISAAC_RUNNER" ]]; then
    echo "Isaac Python wrapper not executable: $ISAAC_RUNNER" >&2
    exit 2
fi
cd "$PACKAGE"
export PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
if [[ ! -e "$MODELS_VENV" ]]; then
    env -u PYTHONEXE "$ISAAC_RUNNER" -m venv --without-pip "$MODELS_VENV"
fi
export PYTHONEXE="$MODELS_VENV/bin/python"
"$ISAAC_RUNNER" -c 'import sys,pathlib,sysconfig; p=pathlib.Path(sys.argv[1]).resolve(); assert pathlib.Path(sys.prefix).resolve()==p and sys.prefix!=sys.base_prefix; assert pathlib.Path(sysconfig.get_path("purelib")).resolve().is_relative_to(p)' "$MODELS_VENV"
FINGERPRINT="$(sha256sum "$FEATURE/requirements-models.txt" "$FEATURE/constraints-training.txt" | sha256sum | cut -d ' ' -f 1)"
if [[ ! -f "$MODELS_VENV/.models-ready" ]] || [[ "$(cat "$MODELS_VENV/.models-ready")" != "$FINGERPRINT" ]]; then
    # constraints-training.txt pins the Isaac CUDA stack, so pip can never replace the bundled torch.
    "$ISAAC_RUNNER" -m pip --isolated install --require-virtualenv --no-user \
        -c "$FEATURE/constraints-training.txt" -r "$FEATURE/requirements-models.txt"
    "$ISAAC_RUNNER" -c 'import torch,numpy,timm,cv2,scipy,zxingcpp; assert torch.cuda.is_available(); assert torch.__version__=="2.7.0+cu128" and numpy.__version__=="1.26.0"; print("Models overlay ready: torch",torch.__version__,"timm",timm.__version__,"+ zxing-cpp")'
    printf '%s\n' "$FINGERPRINT" > "$MODELS_VENV/.models-ready"
fi
if [[ "${1:-}" == "--setup" ]]; then
    exit 0
fi
exec "$ISAAC_RUNNER" "$@"
