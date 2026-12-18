#!/usr/bin/env bash
# 반입 라인 실행: 검사 서버를 모델용 venv 에서 띄우고, 검사 모니터(브라우저 화면)를 띄운 뒤, Isaac Sim 으로 재생용 USD 를 엽니다.
# (--control ros 처럼 cams 를 ROS 2 에 맡기면 검사 서버는 띄우지 않습니다: 판정은 ROS 2 카메라 노드가 영상 토픽을 받아 함)
#
# 라인 구성 (옵션 없이 실행했을 때)
#   맵                43.2 x 28 m (facility/config/facility_zones.yaml): 순찰 개편 (저장 구역 · 순찰 에어록) + 북쪽 4 m 확장 (본선 y 24.00).
#                     라인 · 카메라 · 재포장 셀은 이 파일의 자리를 읽습니다. 시설 USD 는 처음 실행 (또는 시설 설정을 바꾼 뒤) 에 다시 내보냅니다
#   본선 · 검사       Cam1 (옆면) + 입구 D455 (윗면) 로 외형 · 겉면 오염 (AnomalyDINO), Cam1 라벨 장면으로 종류 · 일련번호 (OpenCV 판독기)
#   본선 끝 ARM #1    FANUC M-900iB/700E + 갈고리 그리퍼가 픽업 지점의 드럼을 등급별 팔레트 (Load A 저준위 · Load B 중준위) 에 쌓습니다
#   재포장            우회 터널 드럼을 굽이 · 핫셀 받침까지 보내 ARM #2 가 플랜지 오버팩에 넣고 덮개를 덮습니다 (config/repack.yaml)
#   덮개 · 볼트 체결  ARM #3 (Doosan P3020 + 볼트 러너) 가 덮개 볼트를 조입니다. CPU PhysX 나사 관절 (config/seal.yaml)
#   팔레트 교체       팔레트 4 자리가 차면 Forklift C 가 저장 구역으로, ARM #1 이 보충 스택의 빈 팔레트를 적재 자리로 (config/forklift.yaml,
#                     주행은 forklift_c/goal_nav: Hybrid A* + MPC)
#   순찰              Nova Carter 가 청정 저장 구역 -> 순찰 에어록 -> 격리 저장 구역을 돎 (nova_carter/intake_patrol.py, --patrol)
#   제염 루프         제염 드럼을 세척대로 보내 씻고 선량을 다시 재서 본선 · 우회 터널로 (config/decon.yaml, Isaac Sim 안의 제어에서만)
#   ROS 2 발행        도메인 129 로 로봇 관절 상태 · 검사 카메라 · /clock (--no-ros 로 끔). 라인 제어는 Isaac Sim 안 (--control local)
#   검사 카메라       Cam1 · 입구 800 x 500, 찍을 때만 렌더, 영상은 CPU 로 복사, 센서 잡음 끔. 창 없이 돌릴 때는 60 Hz 상한을 풂
#
# 검사 기준 (intake_inspection/config/inspection.yaml): 형상 채널 일반화 실험 (2026-12-15) 에서 채택한 기준.
#   모을 때 드럼 자리를 흔들고 (투입 위치 ±5 mm, 방향 ±3 도, 찍는 위치 ±5 mm), 형상 채널은 Cam1 고역 잔차 · 입구 깊이 회색,
#   D455 깊이 잡음 사본을 하나씩 더 넣고, 임계값은 정상과 파손 점수 사이. 검사 기준은 4 m 확장 전 맵에서 모은 것입니다.
#   기준 intake_inspection/models/weights/inspection/, 모은 영상 artifacts/intake_inspection/calibration/,
#   실행 영상 artifacts/intake_inspection/live/
#
# 재생용 USD 와 기록: facility/facility_intake_line.usd, artifacts/conveyor_diverter/
#
# 실행
#   bash isaacsim/scene/conveyor_diverter/intake_line.sh                         창을 띄웁니다. 재생을 누르면 드럼이 하나씩 들어옵니다
#   bash isaacsim/scene/conveyor_diverter/intake_line.sh --play                  열자마자 재생
#   bash isaacsim/scene/conveyor_diverter/intake_line.sh --headless --drums 20   창 없이 드럼 20 개를 돌리고 결과를 요약 (확인용)
#   bash isaacsim/scene/conveyor_diverter/intake_line.sh --rebuild               재생용 USD 를 다시 만듭니다
#   ROS 2 노드와 한 번에: ros2 launch nuclear_intake intake_all.launch.py   (라인 제어를 ROS 2 에 맡김, --control ros)
#
# 검사 구성 바꾸기
#   --model 이름        외형 모델: anomalydino (기본) | subspacead | cfm. 쉼표로 여러 개를 주면 모두 돌립니다 (--models 도 같음)
#   --no-models         모델 없이 (외형 · 오염 판정은 드럼에 정해 둔 값 사용, 검사 서버를 띄우지 않음)
#   INTAKE_INSPECTION_SERVER=external   검사 서버를 띄우지 않고 이미 떠 있는 서버(포트는 설정값 또는 --port)를 씁니다.
#                       도커 이미지로 띄운 서버: docker/inspection_server/run.sh (모델은 그 서버를 띄울 때 정함, 기준은 미리 만들어 둠)
#   --no-arm            본선 끝 로봇(ARM #1 팔레타이저)을 움직이지 않고, 픽업 지점의 드럼을 대역이 치웁니다 (기본은 로봇이 집어 팔레트에 쌓음)
#
# 모델 기준
#   --calibrate         모델 기준을 다시 만든 뒤 실행
#   --calibrate-only    기준만 다시 만들고 끝
#                       기준용 영상은 로봇 · 지게차 · 재포장 · 제염 없이 검사 구간만 있는 라인 (facility/facility_intake_line_calibration.usd)
#                       을 창 없이 돌려 흔들며 모읍니다: 드럼 120 개 약 30 분, 기록은 artifacts/conveyor_diverter/calibration/
#
# 그 밖
#   --no-monitor        검사 모니터 없이 (기본은 http://127.0.0.1:47615 에 띄우고 브라우저를 엶.
#                       --control 이 local 이 아니면 띄우지 않고 ROS 2 토픽으로만 냄: 모니터 · 브리지 노드는 따로 띄움)
#   --seed N (드럼 순서), --port N (검사 서버 포트), --monitor-port N, --no-browser (브라우저를 열지 않음),
#   --verbose (Isaac Sim 출력 전부 보기), -- 뒤의 인자는 Isaac Sim 에 그대로 넘깁니다.
#   --ui-log            라인의 알림([intake] ...)을 Isaac Sim 창 아래에도 띄웁니다 (기본은 터미널 · 기록 파일에만)
#   INTAKE_PHYSX_FABRIC=off  PhysX 결과를 예전처럼 USD 에 되씁니다. 기본(on)은 Fabric 에만 써서 메인 스레드 시간을 줄입니다
#                            (physx_output.py, README 의 "성능")
#   INTAKE_CAPTURE_VIEWS=toggle  찍을 때만 쓰는 카메라의 렌더 제품을 예전처럼 찍을 때만 켜고 끕니다. 기본(shared)은 켜고 끄지 않습니다:
#                       켜고 끌 때마다 Kit 이 뷰포트를 다시 만들어 렌더가 약 150 ms 멈추고 화면이 깜빡입니다 (facility/capture_views.py)
#   INTAKE_CAPTURE_CANVAS=off  shared 일 때 해상도마다 렌더 제품을 따로 켜 둡니다. 기본(1280x800)은 그 크기 안에 드는 카메라를
#                       렌더 제품 하나로 모아 켜 둔 뷰 수를 줄입니다 (찍는 동안 조리개를 키우고 가운데를 잘라 냄, capture_views.py)
#   INTAKE_POOL_STATIC=on  미리 만들어 바닥 아래에 숨긴 드럼의 강체를 꺼낼 때까지 꺼 둡니다 (기본 off: 켜 두면 꺼낸 드럼 수만큼
#                       약 70 ms 물리 튐이 늘었음, 2026-12-16 19:24 실행)
#   INTAKE_PERF_TRACE=<시작 초>:<길이 초>  그 구간 Kit 프로파일러 기록을 남깁니다 (창을 닫을 때 기록 폴더의 kit_trace.json,
#                       INTAKE_PERF_PHASE=line 이면 그 일이 시작된 때부터 셈. 렌더 스레드 · 메인 스레드가 시간을 쓰는 곳을 볼 때)
#   INTAKE_PATROL_LIDAR=physx  순찰 Carter 앞 2D 라이다를 PhysX 광선으로 (기본 rtx). 이 Carter 는 라이다 자리가 충돌체 안이라
#                       광선이 모두 0.05 m 에서 맞아 순찰이 안 됩니다 (2026-12-16 확인, nova_carter/intake_patrol.py)
#   INTAKE_PATROL_TRIM=off  순찰 Carter 를 덜어내지 않음 (기본 on: base_link 아래 센서 · 관절 TF 를 /nova_carter/tf_static 로
#                       60 틱마다, QoS 파이썬 노드 뗌, 쓰지 않는 IMU prim 비활성. 세션 레이어, nova_carter/ros_graph_trim.py)
#   INTAKE_REPACK · INTAKE_SEAL · INTAKE_FORKLIFT · INTAKE_DECON=off   그 기능을 뺀 라인 (확인용. 바꿨으면 --rebuild)
#   --patrol 값 (INTAKE_PATROL)  순찰 Nova Carter: on (Isaac Sim 안의 내장 순찰) | ros (Nav2 + 순찰 노드가 몰음: intake.launch.py 가
#                       함께 띄움, 순찰만이면 ROS_DOMAIN_ID=129 ros2 launch nuclear_fleet_nav patrol.launch.py auto_start:=true)
#                       | off (Carter 를 뺌, --rebuild). 기본은 --control 이 ros 면 ros, 아니면 on
#
# ROS 2 (conveyor_diverter/ros_bridge.py, config/ros_bridge.yaml)
#   --ros / --no-ros    로봇 관절 상태(/<로봇 이름>/joint_states), 검사 카메라(<namespace>/rgb, depth, camera_info), /clock 을 보냄 (기본 켬).
#                       카메라는 검사가 장면을 찍을 때마다 그 사진 한 장을 보냅니다 (--no-models 면 카메라는 보내지 않음)
#   --ros-robots 목록   보낼 로봇: 쉼표로 (예: ARM1_Fanuc700E,ARM2_Fanuc700E) | all | none
#   --ros-cameras 목록  보낼 카메라: 쉼표로 (예: cam1,entrance) | all | none
#   --ros-domain N      ROS_DOMAIN_ID (기본 129)
#   --control 값        라인 제어를 ROS 2 노드(ros2_ws/src/nuclear_intake)에 맡김 (conveyor_diverter/ros_control.py, config/ros_control.yaml):
#                       local (기본, Isaac Sim 안의 제어기) | ros (전부) | 쉼표로 고른 부분 (line 필수):
#                         line (투입 · 빔 -> 벨트 · 분기 암 · 경로)  cams (cam1 · entrance · Cam2 판정: 영상을 ROS 2 토픽으로 보내고
#                           카메라 노드가 모델을 직접 돌림. 이 스크립트는 검사 서버를 띄우지 않음. 카메라 노드는 GPU 가 있는 PC 의
#                           도커에서: bash docker/run.sh, 기준 폴더 models/weights 를 그 PC 에)
#                         arm1 (ARM #1 작업 명령, 팔레트 교체 포함)  repack (터널 · 오버팩 레인 · ARM #2 · 덮개)
#                         bolts (ARM #3 볼트 체결: ros2_ws/src/doosan_p3020/nuclear_bolt_fastening)
#                         forklift (Forklift C 주행 계산: 임무 · Hybrid A* · MPC · 양보를 forklift_node.py 가. Isaac Sim 은 관절 · 팔레트만)
#                       ros 면 순찰도 ROS 2 (Nav2) 로 몹니다 (--patrol 을 직접 주면 그 값).
#                       ROS 2 쪽은 따로 띄웁니다: ros2 launch nuclear_manager bringup.launch.py (ROS_DOMAIN_ID 를 같게).
#                       검사 모니터에는 ROS 2 로만 붙습니다 (Isaac Sim -> /intake/sim/monitor -> monitor_bridge 노드 -> 모니터).
#                       모니터는 이 스크립트가 띄우지 않고 ROS 2 쪽 launch (웹 브리지, monitor_web) 가 띄웁니다
#
# 처음 실행하면 필요한 것을 차례로 만듭니다: 시설 USD, 재생용 USD, 모델용 venv (intake_inspection/models.sh), 모델 기준 (없을 때만).
# 먼저 있어야 하는 것: NVIDIA 에셋 (~/isaacsim/python.sh isaacsim/scene/facility/cache_facility_assets.py,
# Forklift C 는 python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py 로 받아 둠.
# 없으면 USD 를 만들 때 NVIDIA 에셋 서버에서 참조하므로 인터넷이 필요합니다).
# 카메라 위치 · 드럼 방향 · 센서 잡음 설정을 바꿨으면 --calibrate-only 로 기준을 다시 만듭니다. 기록은 scene/artifacts/ 아래에 남습니다.
set -euo pipefail
FEATURE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SCENE_DIR="$(cd -- "$FEATURE_DIR/.." && pwd)"
INSPECTION_DIR="$SCENE_DIR/intake_inspection"
if [[ -f "$SCENE_DIR/config/isaac.env" ]]; then
    source "$SCENE_DIR/config/isaac.env"
fi
ISAAC_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
ISAAC_PYTHON="${ISAAC_SIM_PYTHON:-$ISAAC_ROOT/python.sh}"
ISAAC_APP="$ISAAC_ROOT/isaac-sim.sh"
MODELS_SH="$INSPECTION_DIR/models.sh"
MONITOR_SERVER="$SCENE_DIR/monitoring/monitor_server.py"
FACILITY_USD="$SCENE_DIR/facility/facility.usd"
WEIGHTS_DIR="$INSPECTION_DIR/models/weights/inspection"              # 모델 기준 (intake_inspection/inspection.py 의 WEIGHTS_DIR)
CALIBRATION_DIR="$SCENE_DIR/artifacts/intake_inspection/calibration"  # 기준용 영상 (inspection.py 의 CALIBRATION_DIR)
LINE_USD="$SCENE_DIR/facility/facility_intake_line.usd"
LOG_DIR="$SCENE_DIR/artifacts/conveyor_diverter"
# 기준용 영상을 모으는 라인: 검사 구간 (투입 · 본선 · 검사 카메라 · 분기) 은 같고 로봇 · 지게차 · 재포장 · 제염은 없음
CAL_LINE_USD="$SCENE_DIR/facility/facility_intake_line_calibration.usd"
CAL_LOG_DIR="$LOG_DIR/calibration"

# 검사 카메라 (intake_inspection/gate_camera.py · sensor_noise.py · live_inspection.py). 모델 기준도 이 값으로 모은 것이라,
# 바꿨으면 --rebuild --calibrate-only 로 기준을 다시 만듭니다.
export INTAKE_CAMERA_RESOLUTION="${INTAKE_CAMERA_RESOLUTION:-cam1=800x500}"    # Cam1 800 x 500 (가로 화각은 설정 그대로, 입구는 gate_camera.yaml)
# Cam1 렌더만 1280 x 800: 라벨은 이 해상도로 읽고 외형은 위 해상도로 줄여 판정 (800 x 500 렌더로는 바코드를 자주 못 읽음).
# off 이면 위 해상도로 렌더합니다.
INTAKE_CAMERA_RENDER="${INTAKE_CAMERA_RENDER:-cam1=1280x800}"
[[ "$INTAKE_CAMERA_RENDER" == off ]] && INTAKE_CAMERA_RENDER=""
export INTAKE_CAMERA_RENDER
export INTAKE_SENSOR_NOISE="${INTAKE_SENSOR_NOISE:-off}"        # 저장 · 판정하는 영상에 센서 잡음을 넣지 않음
# 찍을 때만 쓰는 카메라 (facility/capture_views.py). shared: 렌더 제품을 재생 중에 켜고 끄지 않습니다 (켜고 끌 때마다 Kit 이 뷰포트를
# 다시 만들어 모든 뷰 배치 · RTX 라이다를 다시 잡느라 렌더가 약 150 ms 멈추고 화면 밝기가 한꺼번에 바뀜). 검사 카메라 두 대는 계속
# 렌더하고 (GATING off, 영상은 GPU 에 두고 찍을 때만 CPU 로), 재포장 · ARM #3 · Cam2 · 적재 모니터 · 순찰 돛대 카메라는 해상도가 같은 것끼리
# 켜 둔 렌더 제품 하나의 카메라를 찍을 때만 바꿉니다. toggle: 예전 (카메라마다 렌더 제품, 찍을 때만 켬)
export INTAKE_CAPTURE_VIEWS="${INTAKE_CAPTURE_VIEWS:-shared}"
case "$INTAKE_CAPTURE_VIEWS" in
    shared) _gating=off; _device=cuda ;;
    toggle) _gating=on; _device=cpu ;;
    *) echo "오류: INTAKE_CAPTURE_VIEWS 는 shared 또는 toggle 입니다: $INTAKE_CAPTURE_VIEWS" >&2; exit 2 ;;
esac
# shared 일 때 1280 x 800 안에 드는 카메라 (재포장 1280x720 · ARM #3 · 순찰 돛대 1280x800 · Cam2 512x512 · 적재 모니터 800x600) 는
# 렌더 제품 하나를 함께 씀 (off: 해상도마다)
export INTAKE_CAPTURE_CANVAS="${INTAKE_CAPTURE_CANVAS:-1280x800}"
export INTAKE_CAMERA_GATING="${INTAKE_CAMERA_GATING:-$_gating}"  # on: 드럼이 촬영 위치 0.10 m 앞에 오면 켜고 다 찍으면 끔
export INTAKE_CAMERA_DEVICE="${INTAKE_CAMERA_DEVICE:-$_device}"  # cpu: 렌더한 프레임마다 영상을 CPU 로 복사 (GATING on 은 cpu 만)
export INTAKE_CAPTURE_TIMING="${INTAKE_CAPTURE_TIMING:-render}" # 렌더된 영상의 드럼 위치로 찍을 때를 정함

# 라인 기능 (build_intake_line.py 의 --repack · --seal · --decon · --forklift). 모두 기본으로 켭니다.
# 재포장: 우회 터널 드럼을 굽이 · 핫셀 받침까지 보냅니다 (config/repack.yaml)
BUILD_ARGS=()
case "${INTAKE_REPACK:-on}" in
    1|on|true|yes) BUILD_ARGS+=(--repack) ;;
    0|off|false|no|"") ;;
    *) echo "오류: INTAKE_REPACK 는 on 또는 off 입니다: $INTAKE_REPACK" >&2; exit 2 ;;
esac
# 덮개 · 볼트 체결: 플랜지 오버팩 · 덮개 · ARM #3, CPU PhysX 나사 관절 (config/seal.yaml)
case "${INTAKE_SEAL:-on}" in
    1|on|true|yes)
        [[ " ${BUILD_ARGS[*]} " == *" --repack "* ]] || { echo "오류: INTAKE_SEAL=on 은 INTAKE_REPACK=on 과 함께 씁니다" >&2; exit 2; }
        BUILD_ARGS+=(--seal) ;;
    0|off|false|no|"") ;;
    *) echo "오류: INTAKE_SEAL 는 on 또는 off 입니다: $INTAKE_SEAL" >&2; exit 2 ;;
esac
# 제염 루프: 제염 드럼을 세척대로 보내 씻고 선량을 다시 재서 본선 · 우회 터널로 (config/decon.yaml, decon_loop*.py, decon_runtime.py)
case "${INTAKE_DECON:-on}" in
    1|on|true|yes)
        [[ " ${BUILD_ARGS[*]} " == *" --repack "* ]] || { echo "오류: INTAKE_DECON=on 은 INTAKE_REPACK=on 과 함께 씁니다" >&2; exit 2; }
        BUILD_ARGS+=(--decon) ;;
    0|off|false|no|"") ;;
    *) echo "오류: INTAKE_DECON 는 on 또는 off 입니다: $INTAKE_DECON" >&2; exit 2 ;;
esac
# 팔레트 교체: Forklift C 가 꽉 찬 팔레트를 저장 구역으로, ARM #1 이 빈 팔레트를 보충 스택에서 적재 자리로
# (config/forklift.yaml, forklift_cell*.py)
case "${INTAKE_FORKLIFT:-on}" in
    1|on|true|yes) BUILD_ARGS+=(--forklift) ;;
    0|off|false|no|"") ;;
    *) echo "오류: INTAKE_FORKLIFT 는 on 또는 off 입니다: $INTAKE_FORKLIFT" >&2; exit 2 ;;
esac
SHOW='^\[intake\]|^\[검사 서버\]|^\[monitor\]|INTAKE_LINE_DONE|Traceback|스테이지를 열지 못했습니다|ROS2 Bridge startup failed'

say() { printf '\n== %s\n' "$*"; }
die() { printf '오류: %s\n' "$*" >&2; exit 2; }
port_busy() { (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null; }

MODELS=""            # 비어 있으면 intake_inspection/config/inspection.yaml 의 damage.models
USE_MODELS=1
CALIBRATE=0
CALIBRATE_ONLY=0
ARM=""            # 1 = 팔레타이저 켬, 0 = 끔, 비우면 diverter.yaml 의 palletizer.enabled
HEADLESS=0
PLAY=0
DRUMS=0
SEED=""
PORT=""
REBUILD=0
VERBOSE=0
UI_LOG=0
USE_MONITOR=1
OPEN_BROWSER=1
MONITOR_PORT=""
ROS="${INTAKE_ROS:-on}"                     # ROS 2 발행
CUTAWAY_ROOF=1                              # 기본으로 천장·조명등 외형 숨김 (--show-roof 로 켬)
ROS_ROBOTS="${INTAKE_ROS_ROBOTS:-all}"
ROS_CAMERAS="${INTAKE_ROS_CAMERAS:-all}"
ROS_DOMAIN="${INTAKE_ROS_DOMAIN_ID:-129}"
CONTROL="${INTAKE_CONTROL:-local}"          # 라인 제어
PATROL="${INTAKE_PATROL:-}"                 # 순찰 Nova Carter: on (내장 순찰) | ros | off (비우면 --control 에 따라)
CONTROL_GIVEN=0                             # --control 로 직접 골랐는지
PATROL_GIVEN=0; [[ -z "$PATROL" ]] || PATROL_GIVEN=1
EXTRA=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-models) USE_MODELS=0 ;;
        --model|--models) MODELS="${2:?$1 뒤에 모델 이름이 필요합니다 (anomalydino | subspacead | cfm)}"; shift ;;
        --arm) ARM=1 ;;
        --no-arm) ARM=0 ;;
        --calibrate) CALIBRATE=1 ;;
        --calibrate-only) CALIBRATE=1; CALIBRATE_ONLY=1 ;;
        --headless) HEADLESS=1 ;;
        --play) PLAY=1 ;;
        --drums) DRUMS="${2:?--drums 뒤에 개수가 필요합니다}"; shift ;;
        --seed) SEED="${2:?--seed 뒤에 숫자가 필요합니다}"; shift ;;
        --port) PORT="${2:?--port 뒤에 숫자가 필요합니다}"; shift ;;
        --rebuild) REBUILD=1 ;;
        --cutaway-roof) CUTAWAY_ROOF=1 ;;
        --show-roof) CUTAWAY_ROOF=0 ;;
        --no-monitor) USE_MONITOR=0 ;;
        --monitor-port) MONITOR_PORT="${2:?--monitor-port 뒤에 숫자가 필요합니다}"; shift ;;
        --no-browser) OPEN_BROWSER=0 ;;
        --verbose) VERBOSE=1 ;;
        --ui-log) UI_LOG=1 ;;
        --ros) ROS=on ;;
        --no-ros) ROS=off ;;
        --ros-robots) ROS_ROBOTS="${2:?--ros-robots 뒤에 로봇 이름(쉼표로) 이 필요합니다}"; ROS=on; shift ;;
        --ros-cameras) ROS_CAMERAS="${2:?--ros-cameras 뒤에 카메라 이름(쉼표로) 이 필요합니다}"; ROS=on; shift ;;
        --ros-domain) ROS_DOMAIN="${2:?--ros-domain 뒤에 숫자가 필요합니다}"; shift ;;
        --control) CONTROL="${2:?--control 뒤에 local 또는 ros 가 필요합니다}"; CONTROL_GIVEN=1; shift ;;
        --patrol) PATROL="${2:?--patrol 뒤에 on, ros 또는 off 가 필요합니다}"; PATROL_GIVEN=1; shift ;;
        --no-patrol) PATROL=off; PATROL_GIVEN=1 ;;
        -h|--help) sed -n '2,/^set -euo pipefail/p' "${BASH_SOURCE[0]}" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
        --) shift; EXTRA=("$@"); break ;;
        *) die "모르는 옵션 $1 (--help 로 사용법을 볼 수 있습니다)" ;;
    esac
    shift
done
[[ "$DRUMS" =~ ^[0-9]+$ ]] || die "--drums 는 숫자입니다: $DRUMS"
if [[ -z "$PATROL" ]]; then                 # 순찰을 고르지 않았으면 라인 제어를 따라감 (ros, all, on = 전부 ROS 2)
    case "$CONTROL" in
        ros|all|on) PATROL=ros ;;
        *) PATROL=on ;;
    esac
fi
case "$ROS" in
    1|on|true|yes) ROS=1 ;;
    0|off|false|no|"") ROS=0 ;;
    *) die "INTAKE_ROS 는 on 또는 off 입니다: $ROS" ;;
esac
if [[ $CUTAWAY_ROOF -eq 1 ]]; then
    BUILD_ARGS+=(--cutaway-roof)
fi
case "$PATROL" in
    1|on|true|yes|local) PATROL=local; BUILD_ARGS+=(--patrol) ;;
    ros) PATROL=ros; BUILD_ARGS+=(--patrol) ;;
    0|off|false|no|"") PATROL=off ;;
    *) die "--patrol (INTAKE_PATROL) 은 on, ros, off 중 하나입니다: $PATROL" ;;
esac
[[ "$CONTROL" =~ ^[a-z0-9,]+$ ]] || die "--control (INTAKE_CONTROL) 은 local, ros 또는 쉼표로 고른 부분(line,cams,arm1,repack,bolts,forklift)입니다: $CONTROL"
if [[ "$CONTROL" != "local" && $ROS -eq 0 ]]; then
    [[ $CONTROL_GIVEN -eq 0 ]] || die "--control $CONTROL 은 ROS 2 가 필요합니다 (--ros 를 함께 주거나 --control local)"
    CONTROL=local                           # --no-ros: 라인 제어도 Isaac Sim 안에서
    [[ $PATROL_GIVEN -eq 1 || "$PATROL" != "ros" ]] || PATROL=local     # 라인 제어를 따라 고른 ros 순찰도 Isaac Sim 안으로
fi
ROS_CAMS=0                                  # 검사 판정을 ROS 2 카메라 노드가 함 (--control 에 cams): 검사 서버를 띄우지 않음
case ",$CONTROL," in
    ,ros,|,all,|,on,|*,cams,*) ROS_CAMS=1 ;;
esac
if [[ $ROS -eq 1 ]]; then
    [[ "$ROS_DOMAIN" =~ ^(0|[1-9][0-9]{0,2})$ ]] && (( ROS_DOMAIN <= 232 )) \
        || die "--ros-domain (INTAKE_ROS_DOMAIN_ID) 은 0 ~ 232 의 숫자입니다: $ROS_DOMAIN"
    [[ "$ROS_ROBOTS" =~ ^[A-Za-z0-9_,]+$ ]] || die "--ros-robots 는 쉼표로 고른 로봇 이름 또는 all, none 입니다: $ROS_ROBOTS"
    [[ "$ROS_CAMERAS" =~ ^[A-Za-z0-9_,]+$ ]] || die "--ros-cameras 는 쉼표로 고른 카메라 이름 또는 all, none 입니다: $ROS_CAMERAS"
fi
[[ -x "$ISAAC_PYTHON" && -x "$ISAAC_APP" ]] || die "Isaac Sim 을 찾을 수 없습니다: $ISAAC_ROOT (isaacsim/scene/config/isaac.env 또는 ISAAC_SIM_ROOT 를 확인하세요)"
[[ "$SCENE_DIR" != *" "* ]] || die "경로에 빈칸이 있으면 Isaac Sim 에 스크립트를 넘길 수 없습니다: $SCENE_DIR"
if [[ $HEADLESS -eq 1 && $DRUMS -eq 0 && $CALIBRATE_ONLY -eq 0 ]]; then
    die "--headless 는 --drums N 과 함께 씁니다 (창이 없으면 닫을 방법이 없습니다)"
fi
if [[ $HEADLESS -eq 0 && $CALIBRATE_ONLY -eq 0 && -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
    die "화면(DISPLAY)이 없습니다. 창 없이 확인하려면 --headless --drums N 을 쓰세요."
fi

# ROS 2 환경을 source 한 셸이면 그쪽 파이썬 패키지가 Isaac Sim 것보다 앞에 놓입니다.
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
export INTAKE_PHYSX_FABRIC="${INTAKE_PHYSX_FABRIC:-on}"     # PhysX 결과를 Fabric 에만 (off: USD 에 되씀)
export INTAKE_POOL_STATIC="${INTAKE_POOL_STATIC:-off}"      # on: 미리 만든 드럼은 꺼낼 때까지 강체를 끔 (물리 튐이 늘어 기본 off)
export INTAKE_PATROL_LIDAR="${INTAKE_PATROL_LIDAR:-rtx}"    # 순찰 Carter 앞 2D 라이다: rtx | physx (physx 는 몸체 안이라 안 됨)
case "$INTAKE_PATROL_LIDAR" in physx|rtx) ;; *) die "INTAKE_PATROL_LIDAR 는 physx 또는 rtx 입니다: $INTAKE_PATROL_LIDAR" ;; esac
export INTAKE_PATROL_TRIM="${INTAKE_PATROL_TRIM:-on}"     # 순찰 Carter TF · IMU 덜어내기: on | off
case "$INTAKE_PATROL_TRIM" in on|off) ;; *) die "INTAKE_PATROL_TRIM 은 on 또는 off 입니다: $INTAKE_PATROL_TRIM" ;; esac
[[ -n "$PORT" ]] && export INTAKE_INSPECTION_PORT="$PORT"
[[ -n "$MONITOR_PORT" ]] && export INTAKE_MONITOR_HTTP_PORT="$MONITOR_PORT"
mkdir -p "$LOG_DIR"

# 창 없이 돌릴 때(기준용 영상 모으기, --headless) 메인 루프의 60 Hz 상한을 풀지 (기본 on).
# 시뮬레이션 시간은 프레임마다 1/60 초씩 가므로 결과는 같고 실제로 걸리는 시간만 줄어듭니다. 창을 띄울 때는 늘 60 Hz 입니다.
NO_WINDOW_ARGS=(--no-window)
case "${INTAKE_HEADLESS_UNCAPPED:-on}" in
    1|on|true|yes) NO_WINDOW_ARGS+=(--/app/runLoops/main/rateLimitEnabled=false) ;;
    0|off|false|no|"") ;;
    *) die "INTAKE_HEADLESS_UNCAPPED 는 on 또는 off 입니다: $INTAKE_HEADLESS_UNCAPPED" ;;
esac

# Isaac Sim 전체 앱을 띄웁니다. 출력은 기록 파일에 모두 남기고 화면에는 반입 라인의 줄만 보여 줍니다.
ISAAC_ENV=()        # 이번 Isaac Sim 실행에만 더하는 환경 변수 (4) 의 ROS 2 발행)
run_isaac() {       # run_isaac <기록 파일> <kit 인자...>
    local log="$1"; shift
    local status=0
    if [[ $VERBOSE -eq 1 ]]; then
        env "${ISAAC_ENV[@]}" "$ISAAC_APP" --/app/scripting/ignoreWarningDialog=true "$@" 2>&1 | tee "$log" || status=${PIPESTATUS[0]}
    else
        env "${ISAAC_ENV[@]}" "$ISAAC_APP" --/app/scripting/ignoreWarningDialog=true "$@" 2>&1 | tee "$log" \
            | { grep --line-buffered -aE "$SHOW" || true; } || status=${PIPESTATUS[0]}
    fi
    return "$status"
}

# ---------------------------------------------------------------- 1) 시설 USD, 재생용 USD
FACILITY_STALE=0     # 시설 빌더나 시설 설정이 내보낸 USD 보다 새것이면 (pull 뒤 등) 다시 내보냅니다
if [[ -f "$FACILITY_USD" ]]; then
    for source in "$SCENE_DIR/facility/facility_builder.py" "$SCENE_DIR/facility/layout_spec.py" \
                  "$SCENE_DIR/facility/mockup_pallet_factory.py" "$SCENE_DIR/facility/sim_runner.py" \
                  "$SCENE_DIR/facility/config/facility_zones.yaml" "$FEATURE_DIR/intake_line.sh"; do
        [[ "$source" -nt "$FACILITY_USD" ]] && FACILITY_STALE=1
    done
fi
if [[ ! -f "$FACILITY_USD" || $FACILITY_STALE -eq 1 ]]; then
    say "시설 USD 를 내보냅니다 (facility/facility.usd, 1 분쯤)"
    "$ISAAC_PYTHON" "$SCENE_DIR/facility/sim_runner.py" --no-ros2 --only scene --headless --duration-sec 1 \
        --no-radiation-field \
        --export-usd "$FACILITY_USD" > "$LOG_DIR/facility_export.log" 2>&1 \
        || die "시설 USD 를 내보내지 못했습니다. 기록: $LOG_DIR/facility_export.log"
fi
build_line() {      # build_line <재생용 USD> <기록 폴더> [build_intake_line.py 인자...]: 없거나 낡았으면 (또는 --rebuild) 다시 만듭니다
    local usd="$1" log_dir="$2"; shift 2
    local stale=$REBUILD source
    local record="$log_dir/build_intake_line.args"     # 지난번에 만든 인자: INTAKE_SEAL=off 처럼 기능을 바꾸면 다시 만듭니다
    mkdir -p "$log_dir"
    local recorded="$* vehicle=${INTAKE_FORKLIFT_VEHICLE:-config}"   # 지게차 차종을 바꾸면 (USD 의 구동 · 자리가 다름) 다시 만듦
    if [[ ! -f "$usd" || ! -f "$record" || "$(cat "$record")" != "$recorded" ]]; then
        stale=1
    else
        for source in "$FACILITY_USD" "$FEATURE_DIR/build_intake_line.py" "$FEATURE_DIR/diverter.py" "$FEATURE_DIR/diverter_usd.py" \
                      "$FEATURE_DIR/config/diverter.yaml" "$FEATURE_DIR/palletizer.py" "$FEATURE_DIR/palletizer_usd.py" "$INSPECTION_DIR/gate_camera.py" "$INSPECTION_DIR/gate_camera_usd.py" \
                      "$FEATURE_DIR/bypass_tunnel.py" "$FEATURE_DIR/bypass_tunnel_usd.py" "$FEATURE_DIR/config/repack.yaml" \
                      "$FEATURE_DIR/overpack_cell.py" "$FEATURE_DIR/overpack_cell_usd.py" "$FEATURE_DIR/drum_locator.py" "$FEATURE_DIR/drum_locator_usd.py" \
                      "$FEATURE_DIR/overpack_kind.py" "$FEATURE_DIR/lid_seal.py" "$FEATURE_DIR/lid_seal_usd.py" "$FEATURE_DIR/config/seal.yaml" \
                      "$SCENE_DIR/assets/overpack_320l_flange/flange_closure.json" "$SCENE_DIR/flange_closure/screw_joint.py" \
                      "$SCENE_DIR/../doosan_p3020/bolt_runner/p3020_bolt_runner.py" "$FEATURE_DIR/repack_camera.py" "$FEATURE_DIR/repack_camera_usd.py" "$FEATURE_DIR/config/repack_camera.yaml" \
                      "$FEATURE_DIR/forklift_cell.py" "$FEATURE_DIR/forklift_cell_usd.py" "$FEATURE_DIR/config/forklift.yaml" \
                      "$SCENE_DIR/../forklift_b/forklift_rig.py" \
                      "$FEATURE_DIR/decon_loop.py" "$FEATURE_DIR/decon_loop_usd.py" "$FEATURE_DIR/config/decon.yaml" \
                      "$SCENE_DIR/../forklift_c/goal_nav/forklift_c_model.py" "$SCENE_DIR/../forklift_c/goal_nav/isaac_plant.py" \
                      "$SCENE_DIR/../forklift_c/goal_nav/config/goal_nav.yaml" "$SCENE_DIR/../nova_carter/intake_patrol.py" \
                      "$SCENE_DIR/../nova_carter/carter_usd_setup.py" "$SCENE_DIR/../nova_carter/inspection_camera_usd.py" \
                      "$SCENE_DIR/../fanuc_m900ib700e/facility_arm_controller.py" \
                      "$INSPECTION_DIR/config/gate_camera.yaml" "$SCENE_DIR/facility/config/facility_zones.yaml"; do
            [[ "$source" -nt "$usd" ]] && stale=1
        done
    fi
    if [[ $stale -eq 1 ]]; then
        say "재생용 USD 를 만듭니다 (facility/$(basename "$usd"))"
        "$ISAAC_PYTHON" "$FEATURE_DIR/build_intake_line.py" --out-usd "$usd" "$@" > "$log_dir/build_intake_line.log" 2>&1 \
            || die "재생용 USD 를 만들지 못했습니다. 기록: $log_dir/build_intake_line.log"
        printf '%s\n' "$recorded" > "$record"
    fi
}
[[ $CALIBRATE_ONLY -eq 1 ]] || build_line "$LINE_USD" "$LOG_DIR" "${BUILD_ARGS[@]}"

# ---------------------------------------------------------------- 2) 모델: venv, 기준
SERVER_PID=""
MONITOR_PID=""
stop_group() {      # stop_group <pid>: setsid 로 띄운 프로세스와 그 자식을 끝냅니다
    local pid="$1"
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
        kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    fi
}
cleanup() {
    stop_group "$MONITOR_PID"
    stop_group "$SERVER_PID"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

if [[ $USE_MODELS -eq 1 && $ROS_CAMS -eq 1 && $CALIBRATE -eq 0 && $CALIBRATE_ONLY -eq 0 ]]; then
    # ROS 2 제어 (cams): 영상은 ROS 2 토픽으로 보내고 판정은 카메라 노드가 모델을 직접 돌려서 합니다. 이 PC 에서는 검사 서버 ·
    # 모델용 venv 를 쓰지 않고 기준 폴더도 보지 않습니다 (기준은 카메라 노드를 띄우는 PC 에 둠).
    say "검사: ROS 2 카메라 노드가 판정합니다 (검사 서버를 띄우지 않음). 영상은 /intake/cam1 · /intake/entrance 의 rgb · depth 토픽으로 갑니다.
   카메라 노드 (모델 · GPU) 는 ROS PC 의 도커에서 -> bash docker/run.sh
   (기준 폴더 isaacsim/scene/intake_inspection/models/weights 를 그 PC 에 두고, 나머지 노드는 intake.launch.py gate_cameras:=false)"
    export INTAKE_LINE_INSPECTION=live
elif [[ $USE_MODELS -eq 1 && "${INTAKE_INSPECTION_SERVER:-}" == "external" ]]; then
    # 이미 떠 있는 검사 서버 (예: docker/inspection_server/run.sh). 모델용 venv · 기준 만들기 · 서버 띄우기를 하지 않습니다.
    [[ $CALIBRATE -eq 1 || $CALIBRATE_ONLY -eq 1 ]] && die "--calibrate 는 INTAKE_INSPECTION_SERVER=external 과 함께 쓸 수 없습니다 (기준은 모델용 venv 로 만듭니다)"
    SERVER_PORT="$(cd "$SCENE_DIR" && "$ISAAC_PYTHON" -c 'from intake_inspection import inspection; print(inspection.load_plan().port)')"
    port_busy "$SERVER_PORT" \
        || die "포트 $SERVER_PORT 에 검사 서버가 없습니다. 먼저 띄우세요: bash docker/inspection_server/run.sh (포트를 바꿨으면 --port 도 같게)"
    say "이미 떠 있는 검사 서버를 씁니다: 127.0.0.1:$SERVER_PORT (INTAKE_INSPECTION_SERVER=external, 모델은 그 서버의 설정)"
    export INTAKE_LINE_INSPECTION=live
elif [[ $USE_MODELS -eq 1 ]]; then
    say "모델용 venv 를 확인합니다 (intake_inspection/.venv-models)"
    "$MODELS_SH" --setup
    if [[ -z "$MODELS" ]]; then
        MODELS="$(cd "$SCENE_DIR" && "$ISAAC_PYTHON" -c 'from intake_inspection import inspection; print(",".join(inspection.load_plan().models))')"
    fi
    # 기준이 없는 모델 (형상 채널의 기준이 없으면 그 모델도 다시 만듭니다)
    MISSING="$(cd "$SCENE_DIR" && "$ISAAC_PYTHON" - "$WEIGHTS_DIR/calibration.json" "$MODELS" <<'PY'
import json, sys
from intake_inspection import inspection
path, wanted = sys.argv[1], [m for m in sys.argv[2].split(",") if m]
try:
    have = json.load(open(path, encoding="utf-8"))
except (OSError, ValueError):
    have = {}
print(",".join(inspection.missing_references(inspection.load_plan(models=wanted), have)))
PY
)" || die "모델 이름을 확인하세요: $MODELS (anomalydino | subspacead | cfm)"
    if [[ $CALIBRATE -eq 1 || ( -n "$MISSING" && ! -f "$CALIBRATION_DIR/captures.jsonl" ) ]]; then
        build_line "$CAL_LINE_USD" "$CAL_LOG_DIR"
        say "모델 기준용 영상을 모읍니다: 창 없이 기준용 라인을 돌립니다 (30 분쯤, 기록 $CAL_LOG_DIR/calibration_isaac.log)"
        rm -f "$CAL_LOG_DIR/calibration_summary.json"
        INTAKE_ROS=off INTAKE_LINE_ARM=0 INTAKE_LINE_INSPECTION=collect INTAKE_LINE_OUT="$CALIBRATION_DIR" run_isaac "$CAL_LOG_DIR/calibration_isaac.log" "${NO_WINDOW_ARGS[@]}" \
            --exec "$FEATURE_DIR/open_intake_line.py $CAL_LINE_USD --collect --summary $CAL_LOG_DIR/calibration_summary.json" \
            || die "영상을 모으지 못했습니다. 기록: $CAL_LOG_DIR/calibration_isaac.log"
        MISSING="$MODELS"
    fi
    if [[ -n "$MISSING" ]]; then
        say "모델 기준을 만듭니다: $MISSING"
        mkdir -p "$CAL_LOG_DIR"
        "$MODELS_SH" -m intake_inspection.inspection_fit --models "$MISSING" 2>&1 | tee "$CAL_LOG_DIR/inspection_fit.log" \
            | { grep --line-buffered -avE "UnixFileLock|_context|^\s*$" || true; }
        [[ ${PIPESTATUS[0]} -eq 0 ]] || die "모델 기준을 만들지 못했습니다. 기록: $CAL_LOG_DIR/inspection_fit.log"
    fi
    [[ $CALIBRATE_ONLY -eq 1 ]] && exit 0
fi
if [[ $USE_MODELS -eq 1 && $ROS_CAMS -eq 1 && ( $CALIBRATE -eq 1 || $CALIBRATE_ONLY -eq 1 ) ]]; then
    say "검사: 기준을 새로 만들었습니다. 판정은 ROS 2 카메라 노드가 하므로 검사 서버는 띄우지 않습니다.
   카메라 노드를 띄우는 PC 로 기준 폴더를 옮기세요: isaacsim/scene/intake_inspection/models/weights"
    export INTAKE_LINE_INSPECTION=live
elif [[ $USE_MODELS -eq 1 && $ROS_CAMS -eq 0 && "${INTAKE_INSPECTION_SERVER:-}" != "external" ]]; then
    say "검사 서버를 띄웁니다: 외형 $MODELS + 라벨 판독(OpenCV) (기록 $LOG_DIR/inspection_server.log)"
    SERVER_PORT="$(cd "$SCENE_DIR" && "$ISAAC_PYTHON" -c 'from intake_inspection import inspection; print(inspection.load_plan().port)')"
    if port_busy "$SERVER_PORT"; then
        die "포트 $SERVER_PORT 를 이미 쓰고 있습니다 (전에 띄운 검사 서버가 남아 있을 수 있습니다). --port 로 다른 포트를 주세요."
    fi
    : > "$LOG_DIR/inspection_server.log"
    setsid "$MODELS_SH" -m intake_inspection.inspection_server --models "$MODELS" --port "$SERVER_PORT" \
        > >(tee -a "$LOG_DIR/inspection_server.log" | { grep --line-buffered -aE '^\[검사 서버\] (오류|연결)|^경고|Error|Traceback' || true; }) 2>&1 &
    SERVER_PID=$!
    for _ in $(seq 1 600); do
        grep -aq "INSPECTION_SERVER_READY" "$LOG_DIR/inspection_server.log" && break
        kill -0 "$SERVER_PID" 2>/dev/null || { tail -n 15 "$LOG_DIR/inspection_server.log" >&2; die "검사 서버가 시작하지 못했습니다. 기준이 낡았으면 --calibrate 로 다시 만드세요."; }
        sleep 0.5
    done
    grep -aq "INSPECTION_SERVER_READY" "$LOG_DIR/inspection_server.log" || die "검사 서버가 5 분 안에 준비되지 않았습니다. 기록: $LOG_DIR/inspection_server.log"
    grep -a "INSPECTION_SERVER_READY" "$LOG_DIR/inspection_server.log"
    export INTAKE_LINE_INSPECTION=live
elif [[ $USE_MODELS -eq 0 ]]; then
    [[ $CALIBRATE_ONLY -eq 1 ]] && die "--calibrate-only 는 --no-models 와 함께 쓸 수 없습니다"
    export INTAKE_LINE_INSPECTION=off
fi

# ---------------------------------------------------------------- 3) 검사 모니터 (브라우저 화면)
# 시뮬레이터가 보내는 촬영 영상 · 판정을 받아 브라우저로 보여 줍니다 (monitoring/README.md). 모델 없이 돌려도 경로 · 정답은 보입니다.
# ROS 2 제어 (--control ros 등)에서는 Isaac Sim 이 모니터에 직접 붙지 않고 ROS 2 토픽(/intake/sim/monitor)으로만 냅니다.
# 검사 모니터 브리지 노드(ros2_ws/src/nuclear_intake_monitor_bridge, intake.launch.py 가 띄움)가 받아 모니터로 넘기고, 모니터도 그 launch 가 띄웁니다.
if [[ $USE_MONITOR -eq 1 && "$CONTROL" != "local" ]]; then
    say "검사 모니터: ROS 2 제어라 여기서 띄우지 않습니다. Isaac Sim 은 /intake/sim/monitor 토픽으로 내고 monitor_bridge 노드가 모니터로 넘깁니다.
   모니터 화면은 ROS 2 쪽 launch 가 띄웁니다 (ros2 launch nuclear_manager bringup.launch.py, 화면 http://127.0.0.1:47615).
   monitor_web:=false 로 띄웠으면 따로 -> python3 isaacsim/scene/monitoring/monitor_server.py"
    export INTAKE_MONITOR=on
elif [[ $USE_MONITOR -eq 1 ]]; then
    MONITOR_PYTHON="${INTAKE_MONITOR_PYTHON:-python3}"
    if ! (cd "$SCENE_DIR" && "$MONITOR_PYTHON" -c 'import numpy, PIL, yaml' 2>/dev/null); then
        MONITOR_PYTHON="$ISAAC_PYTHON"          # 시스템 python3 에 numpy · PIL · PyYAML 이 없으면 Isaac Sim 의 파이썬으로
    fi
    read -r MONITOR_HTTP MONITOR_FEED < <(cd "$SCENE_DIR" && "$MONITOR_PYTHON" -c \
        'from monitoring import feed; s = feed.load_settings(); print(s.http_port, s.feed_port)' 2>/dev/null) \
        || die "모니터 설정을 읽지 못했습니다: monitoring/config/monitoring.yaml (--no-monitor 로 끄고 돌릴 수 있습니다)"
    MONITOR_URL="http://127.0.0.1:$MONITOR_HTTP"
    if port_busy "$MONITOR_HTTP"; then
        # 전에 띄워 둔 모니터가 있으면 그대로 씁니다 (실행이 바뀌면 화면이 새 실행으로 바뀝니다)
        if port_busy "$MONITOR_FEED" && "$MONITOR_PYTHON" -c 'import sys, urllib.request
sys.exit(urllib.request.urlopen(sys.argv[1], timeout=2).read() != b"ok")' "$MONITOR_URL/healthz" 2>/dev/null; then
            say "이미 떠 있는 검사 모니터를 씁니다: $MONITOR_URL"
            OPEN_BROWSER=0
        else
            die "포트 $MONITOR_HTTP 를 다른 프로그램이 쓰고 있습니다. --monitor-port 로 다른 포트를 주거나 --no-monitor 로 끄세요."
        fi
    else
        port_busy "$MONITOR_FEED" \
            && die "모니터가 시뮬레이터를 기다릴 포트 $MONITOR_FEED 를 이미 쓰고 있습니다. INTAKE_MONITOR_FEED_PORT 로 바꾸거나 --no-monitor 로 끄세요."
        say "검사 모니터를 띄웁니다: $MONITOR_URL (기록 $LOG_DIR/monitor_server.log)"
        : > "$LOG_DIR/monitor_server.log"
        setsid "$MONITOR_PYTHON" "$MONITOR_SERVER" --port "$MONITOR_HTTP" --feed-port "$MONITOR_FEED" \
            > >(tee -a "$LOG_DIR/monitor_server.log" | { grep --line-buffered -aE '^\[모니터\] (시뮬레이터|.*못했습니다)|Traceback|Error' || true; }) 2>&1 &
        MONITOR_PID=$!
        for _ in $(seq 1 60); do
            grep -aq "INTAKE_MONITOR_READY" "$LOG_DIR/monitor_server.log" && break
            kill -0 "$MONITOR_PID" 2>/dev/null || { tail -n 15 "$LOG_DIR/monitor_server.log" >&2; die "검사 모니터가 시작하지 못했습니다 (--no-monitor 로 끄고 돌릴 수 있습니다)"; }
            sleep 0.25
        done
        grep -aq "INTAKE_MONITOR_READY" "$LOG_DIR/monitor_server.log" || die "검사 모니터가 15 초 안에 준비되지 않았습니다. 기록: $LOG_DIR/monitor_server.log"
    fi
    if [[ $OPEN_BROWSER -eq 1 && $HEADLESS -eq 0 ]] && command -v xdg-open >/dev/null; then
        setsid -f xdg-open "$MONITOR_URL" >/dev/null 2>&1 || true     # 브라우저는 이 스크립트가 끝나도 남도록 떼어 냅니다
    fi
    export INTAKE_MONITOR=on INTAKE_MONITOR_FEED_PORT="$MONITOR_FEED"
else
    export INTAKE_MONITOR=off
fi

# ---------------------------------------------------------------- 4) Isaac Sim
[[ -n "$SEED" ]] && export INTAKE_LINE_SEED="$SEED"
[[ -n "$ARM" ]] && export INTAKE_LINE_ARM="$ARM"
if [[ $UI_LOG -eq 1 ]]; then export INTAKE_UI_LOG=on; else export INTAKE_UI_LOG="${INTAKE_UI_LOG:-off}"; fi
EXEC="$FEATURE_DIR/open_intake_line.py $LINE_USD"
KIT_ARGS=()
if [[ $DRUMS -gt 0 ]]; then
    rm -f "$LOG_DIR/intake_line_run.json"
    EXEC="$EXEC --drums $DRUMS --summary $LOG_DIR/intake_line_run.json"
elif [[ $PLAY -eq 1 ]]; then
    EXEC="$EXEC --play"
fi
[[ $HEADLESS -eq 1 ]] && KIT_ARGS+=("${NO_WINDOW_ARGS[@]}")
if [[ -n "${INTAKE_PERF_TRACE:-}" ]]; then     # perf_probe 가 그 구간에만 carb.profiler 를 켬, 창을 닫을 때 파일로
    rm -f "$LOG_DIR/kit_trace.json"
    KIT_ARGS+=(--/app/profilerBackend=cpu --/plugins/carb.profiler-cpu.plugin/saveProfile=1
               "--/plugins/carb.profiler-cpu.plugin/filePath=$LOG_DIR/kit_trace.json")
    say "Kit 프로파일러: INTAKE_PERF_TRACE=$INTAKE_PERF_TRACE 구간을 $LOG_DIR/kit_trace.json 에 남깁니다 (창을 닫을 때 씀)"
fi
if [[ $DRUMS -gt 0 ]]; then
    say "Isaac Sim 을 띄워 드럼 $DRUMS 개를 돌립니다 (기록 $LOG_DIR/isaac_sim.log)"
else
    say "Isaac Sim 을 띄웁니다. 창이 뜨면 재생(Play)을 누르세요. 창을 닫으면 검사 서버 · 모니터도 함께 끝납니다 (기록 $LOG_DIR/isaac_sim.log)"
fi
# ROS 2 발행 (기본 켬, --no-ros 로 끔): Isaac Sim 에 든 jazzy 라이브러리로 브리지를 띄웁니다 (이 실행에만).
# 시스템 ROS(/opt/ros)의 라이브러리는 LD_LIBRARY_PATH 에서 뺍니다: 시스템 rclpy 는 파이썬 3.12 라 Isaac Sim(3.11)과 맞지 않고,
# 위에서 AMENT_PREFIX_PATH 를 지워 시스템 rmw 를 찾지 못합니다. RMW 는 셸의 값 (없으면 Jazzy 기본인 Fast DDS).
if [[ $ROS -eq 1 ]]; then
    ROS_LIB="$ISAAC_ROOT/exts/isaacsim.ros2.bridge/jazzy/lib"
    [[ -d "$ROS_LIB" ]] || die "Isaac Sim 의 ROS 2 jazzy 라이브러리가 없습니다: $ROS_LIB (--no-ros 로 끄고 돌릴 수 있습니다)"
    LD_KEEP=""
    IFS=':' read -r -a LD_PARTS <<< "${LD_LIBRARY_PATH:-}"
    for part in "${LD_PARTS[@]}"; do
        if [[ -n "$part" && "$part" != /opt/ros/* && "$part" != "$ROS_LIB" ]]; then
            LD_KEEP="${LD_KEEP:+$LD_KEEP:}$part"
        fi
    done
    ISAAC_ENV=(LD_LIBRARY_PATH="$ROS_LIB${LD_KEEP:+:$LD_KEEP}" ROS_DISTRO=jazzy
               RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" ROS_DOMAIN_ID="$ROS_DOMAIN"
               INTAKE_ROS=on INTAKE_ROS_ROBOTS="$ROS_ROBOTS" INTAKE_ROS_CAMERAS="$ROS_CAMERAS" INTAKE_CONTROL="$CONTROL"
               INTAKE_PATROL="$PATROL")
    say "ROS 2 발행 (도메인 $ROS_DOMAIN): 로봇 $ROS_ROBOTS, 카메라 $ROS_CAMERAS (검사가 찍은 사진 한 장씩), /clock"
    if [[ "$CONTROL" != "local" ]]; then
        say "ROS 2 제어 ($CONTROL): 다른 셸에서 ROS 2 노드를 띄우세요 -> ROS_DOMAIN_ID=$ROS_DOMAIN ros2 launch nuclear_intake intake.launch.py"
    fi
    if [[ "$PATROL" == "ros" ]]; then
        if [[ "$CONTROL" != "local" ]]; then
            say "순찰 (Nav2): intake.launch.py 가 함께 띄웁니다 (patrol:=true, 기본). 순찰만 따로면 -> ROS_DOMAIN_ID=$ROS_DOMAIN ros2 launch nuclear_fleet_nav patrol.launch.py auto_start:=true"
        else
            say "순찰 (Nav2): 다른 셸에서 -> ROS_DOMAIN_ID=$ROS_DOMAIN ros2 launch nuclear_fleet_nav patrol.launch.py auto_start:=true"
        fi
    fi
else
    [[ "$PATROL" == "ros" ]] && die "--patrol ros 는 ROS 2 발행과 함께 씁니다 (--no-ros 를 빼세요)"
    ISAAC_ENV=(INTAKE_ROS=off INTAKE_CONTROL=local INTAKE_PATROL="$PATROL")
fi
STATUS=0
run_isaac "$LOG_DIR/isaac_sim.log" "${KIT_ARGS[@]}" --exec "$EXEC" "${EXTRA[@]}" || STATUS=$?
if [[ $DRUMS -gt 0 ]]; then
    "$ISAAC_PYTHON" "$FEATURE_DIR/intake_line_report.py" "$LOG_DIR/intake_line_run.json" || STATUS=$?
fi
exit "$STATUS"
