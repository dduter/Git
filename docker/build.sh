#!/usr/bin/env bash
# 게이트 검사 카메라 노드 이미지를 docker/Dockerfile 로 만듭니다. 이 저장소만 있으면 어느 PC 에서든 됩니다 (빌드 맥락 = 저장소 루트).
# torch (CUDA 12.8) 를 받으므로 처음에는 오래 걸리고 이미지가 큽니다 (수 GB). 인터넷이 필요합니다.
#   bash docker/build.sh                         # 이미지 nuclear-intake-cameras:latest
#   bash docker/build.sh --no-cache              # 나머지 인자는 docker build 에 그대로
#   NUCLEAR_INTAKE_IMAGE=이름:태그 bash docker/build.sh
# 노드 코드 (ros2_ws/src/nuclear_intake, drum_vision 등) 를 바꾸면 다시 만듭니다 (코드는 이미지 안에 복사됨).
# 기준 폴더 (models/weights) 는 이미지에 넣지 않습니다: run.sh 가 실행할 때 붙입니다.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"                  # 저장소 루트 (docker 의 위)
IMAGE="${NUCLEAR_INTAKE_IMAGE:-nuclear-intake-cameras:latest}"
die() { echo "build.sh: $*" >&2; exit 1; }

command -v docker >/dev/null || die "docker 가 없습니다 (설치: https://docs.docker.com/engine/install/)"
docker info >/dev/null 2>&1 || die "docker 데몬에 붙지 못했습니다 (데몬이 떠 있는지, 이 사용자가 docker 그룹인지 확인: sudo usermod -aG docker \$USER 뒤 다시 로그인)"
for need in docker/Dockerfile docker/entrypoint.sh ros2_ws/src/nuclear_interfaces ros2_ws/src/nuclear_intake \
            ros2_ws/src/nuclear_intake_monitor_bridge ros2_ws/src/drum_vision isaacsim/scene/assets/drum_overpack_band/textures; do
    [[ -e "$REPO/$need" ]] || die "저장소에 $need 가 없습니다 ($REPO)"
done
echo "이미지를 만듭니다: $IMAGE (빌드 맥락 $REPO)"
DOCKER_BUILDKIT=1 docker build \
    -f "$HERE/Dockerfile" \
    -t "$IMAGE" \
    "$@" \
    "$REPO"
echo "이미지: $IMAGE"
echo "실행: bash docker/run.sh   (기준 폴더 isaacsim/scene/intake_inspection/models/weights 가 있어야 함)"
