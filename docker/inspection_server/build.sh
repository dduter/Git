#!/usr/bin/env bash
# 반입 검사 서버 이미지를 만듭니다 (빌드 맥락 = 저장소 루트, BuildKit 필요: Docker 23 이상은 기본).
#   bash docker/inspection_server/build.sh            # 이미지 drum-vision-inspection:latest
#   DRUM_VISION_IMAGE=이름:태그 bash docker/inspection_server/build.sh
# config/inspection.yaml · gate_camera.yaml 등 설정을 바꾸면 이미지를 다시 만듭니다 (설정은 이미지 안에 복사됨).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"               # 저장소 루트 (docker/inspection_server 의 위)
IMAGE="${DRUM_VISION_IMAGE:-drum-vision-inspection:latest}"
EXTRA=("$@")
command -v docker >/dev/null || { echo "docker 가 없습니다 (설치는 직접: https://docs.docker.com/engine/install/)" >&2; exit 1; }
DOCKER_BUILDKIT=1 docker build \
    -f "$HERE/Dockerfile" \
    -t "$IMAGE" \
    ${EXTRA[@]+"${EXTRA[@]}"} \
    "$REPO"
echo "이미지: $IMAGE  (실행: bash docker/inspection_server/run.sh)"
