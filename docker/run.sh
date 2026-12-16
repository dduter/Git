#!/usr/bin/env bash
# 게이트 검사 카메라 노드 (cam1 · entrance) 컨테이너를 띄웁니다: ros2 launch nuclear_intake gate_cameras.launch.py.
# Isaac Sim (intake_line.sh --control ros) 이 보내는 영상 토픽을 받아 모델로 판정하고 /intake/<카메라>/verdict 로 냅니다.
# 이미지는 먼저 bash docker/build.sh 로 만듭니다.
#   bash docker/run.sh                           # 도메인 129 (intake_line.sh 기본과 같음), 포그라운드 (Ctrl+C 로 멈춤)
#   bash docker/run.sh -d                        # 백그라운드 (멈추기: docker stop nuclear-intake-cameras-129, 기록: docker logs -f ...)
#   ROS_DOMAIN_ID=130 bash docker/run.sh
#   bash docker/run.sh -- ros2 topic list        # -- 뒤의 명령을 launch 대신 실행 (예: bash, ros2 topic hz /intake/cam1/rgb)
# 나머지 ROS 2 노드는 따로: ros2 launch nuclear_manager bringup.launch.py gate_cameras:=false
#
# 붙이는 것
#   기준 폴더   isaacsim/scene/intake_inspection/models/weights (백본 캐시 hub + 기준 inspection) -> /weights (읽기 전용).
#               Isaac Sim PC 에서 intake_line.sh --calibrate-only 로 만든 것을 이 PC 의 같은 자리에 옮겨 둡니다.
#               다른 자리면 INTAKE_WEIGHTS_DIR=<폴더> 로 줍니다.
# 환경 변수: NUCLEAR_INTAKE_IMAGE (이미지), ROS_DOMAIN_ID (기본 129), RMW_IMPLEMENTATION (기본 rmw_fastrtps_cpp, Isaac Sim 과 같게),
#            INTAKE_WEIGHTS_DIR (기준 폴더), INTAKE_GPUS (기본 all, none 이면 GPU 없이: 판정이 아주 느림),
#            FASTDDS_BUILTIN_TRANSPORTS (기본 UDPv4: 컨테이너와 호스트 사이에 공유 메모리를 쓰지 않음)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"                  # 저장소 루트 (docker 의 위)
IMAGE="${NUCLEAR_INTAKE_IMAGE:-nuclear-intake-cameras:latest}"
WEIGHTS="${INTAKE_WEIGHTS_DIR:-$REPO/isaacsim/scene/intake_inspection/models/weights}"
DOMAIN="${ROS_DOMAIN_ID:-129}"
GPUS="${INTAKE_GPUS:-all}"
NAME="nuclear-intake-cameras-$DOMAIN"
die() { echo "run.sh: $*" >&2; exit 1; }

DETACH=0
CMD=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        -d|--detach) DETACH=1 ;;
        --) shift; CMD=("$@"); break ;;
        -h|--help) sed -n '2,19p' "$0"; exit 0 ;;
        *) die "모르는 옵션 $1 (--help)" ;;
    esac
    shift
done
command -v docker >/dev/null || die "docker 가 없습니다"
docker image inspect "$IMAGE" >/dev/null 2>&1 || die "이미지 $IMAGE 가 없습니다. 먼저: bash docker/build.sh"
[[ -f "$WEIGHTS/inspection/calibration.json" ]] \
    || die "기준이 없습니다: $WEIGHTS/inspection/calibration.json (Isaac Sim PC 의 models/weights 를 옮겨 오거나 INTAKE_WEIGHTS_DIR 로)"
[[ -d "$WEIGHTS/hub" ]] || echo "run.sh: 경고: 백본 캐시 $WEIGHTS/hub 가 없습니다 (컨테이너는 내려받지 않으므로 판정기를 못 불러옴)" >&2
[[ "$DOMAIN" =~ ^(0|[1-9][0-9]{0,2})$ ]] && (( DOMAIN <= 232 )) || die "ROS_DOMAIN_ID 는 0 ~ 232 입니다: $DOMAIN"
if docker ps -a --format '{{.Names}}' | grep -qx "$NAME"; then
    die "컨테이너 $NAME 가 이미 있습니다 (멈추기: docker stop $NAME; 남아 있으면 docker rm $NAME)"
fi
GPU_ARGS=()
if [[ "$GPUS" != "none" ]]; then
    docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q nvidia \
        || echo "run.sh: 경고: docker 에 nvidia 런타임이 보이지 않습니다 (nvidia-container-toolkit 설치 필요). GPU 없이는 INTAKE_GPUS=none" >&2
    GPU_ARGS=(--gpus "$GPUS")
fi
MODE=(-d)
if [[ $DETACH -eq 0 ]]; then
    MODE=()
    [[ -t 0 && -t 1 ]] && MODE=(-it)
fi
echo "컨테이너 $NAME: 이미지 $IMAGE, 도메인 $DOMAIN, 기준 $WEIGHTS, GPU $GPUS"
exec docker run --rm ${MODE[@]+"${MODE[@]}"} \
    --name "$NAME" \
    ${GPU_ARGS[@]+"${GPU_ARGS[@]}"} \
    --network host \
    --ipc host \
    --user "$(id -u):$(id -g)" \
    -e "ROS_DOMAIN_ID=$DOMAIN" \
    -e "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" \
    -e "FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}" \
    -v "$WEIGHTS:/weights:ro" \
    "$IMAGE" ${CMD[@]+"${CMD[@]}"}
