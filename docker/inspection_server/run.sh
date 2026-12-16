#!/usr/bin/env bash
# 반입 검사 서버를 도커로 띄웁니다 (Isaac Sim 안에서 검사하는 --control local 실행에서만 씀. --control ros 는 서버 없이
# docker/run.sh 의 카메라 노드가 판정). 띄운 뒤 반입 라인은 INTAKE_INSPECTION_SERVER=external 로 이 서버를 씁니다:
#   bash docker/inspection_server/run.sh                          # 설정의 모델 (config/inspection.yaml 의 damage.models), 포트 47613
#   bash docker/inspection_server/run.sh --models anomalydino   # 나머지 인자는 inspection_server 에 그대로 (--models, --no-label, --no-maps)
#   INTAKE_INSPECTION_SERVER=external bash isaacsim/scene/conveyor_diverter/intake_line.sh
#
# 붙이는 것
#   가중치   isaacsim/scene/intake_inspection/models/weights -> 이미지 안 같은 자리 (읽기 전용. 기준 · 백본은 미리 만들어 둠:
#            intake_line.sh --calibrate-only 를 모델용 venv 로 한 번. 기준 폴더는 weights/inspection)
#   산출물   isaacsim/scene/artifacts -> 같은 절대 경로 (요청이 영상 · DB 를 파일 경로로 보내고, 서버가 그 옆에 판정 그림을 씀)
# 환경 변수: DRUM_VISION_IMAGE (이미지), INTAKE_INSPECTION_PORT (포트, 기본 47613),
#            INTAKE_CAMERA_RESOLUTION · INTAKE_SENSOR_NOISE (기본은 intake_line.sh 와 같은 cam1=1280x800 · off. 기준을 모을 때와 같아야 함)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"               # 저장소 루트 (docker/inspection_server 의 위)
IMAGE="${DRUM_VISION_IMAGE:-drum-vision-inspection:latest}"
PORT="${INTAKE_INSPECTION_PORT:-47613}"
WEIGHTS="$REPO/isaacsim/scene/intake_inspection/models/weights"
ARTIFACTS="$REPO/isaacsim/scene/artifacts"
command -v docker >/dev/null || { echo "docker 가 없습니다" >&2; exit 1; }
[[ -d "$WEIGHTS" ]] || { echo "가중치 폴더가 없습니다: $WEIGHTS (intake_line.sh --calibrate-only 로 먼저 만드세요)" >&2; exit 1; }
mkdir -p "$ARTIFACTS"
exec docker run --rm -it \
    --name "drum-vision-inspection-$PORT" \
    --gpus all \
    --network host \
    --user "$(id -u):$(id -g)" \
    -e "INTAKE_INSPECTION_PORT=$PORT" \
    -e "INTAKE_CAMERA_RESOLUTION=${INTAKE_CAMERA_RESOLUTION:-cam1=1280x800}" \
    -e "INTAKE_SENSOR_NOISE=${INTAKE_SENSOR_NOISE:-off}" \
    -e HOME=/tmp \
    -v "$WEIGHTS:/app/isaacsim/scene/intake_inspection/models/weights:ro" \
    -v "$ARTIFACTS:$ARTIFACTS" \
    "$IMAGE" --host 127.0.0.1 --port "$PORT" "$@"
