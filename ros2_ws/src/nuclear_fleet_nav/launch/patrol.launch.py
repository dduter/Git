"""순찰로봇 ROS 2 3노드(/patrol/{manager, navigator, inspector}) + Nav2 스택 실행 (`project` 브랜치 `intake.launch.py` 대응)."""

from pathlib import Path
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_workspace_root() -> Path:
    candidates = [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]
    for candidate in candidates:                    # 저장소 루트 (isaacsim/ 와 ros2_ws/ 가 함께 있는 곳)
        if (candidate / "isaacsim").is_dir() and (candidate / "ros2_ws").is_dir():
            return candidate
    for candidate in candidates:
        if (candidate / "src" / "nuclear_fleet_nav").is_dir() or (candidate / ".git").exists():
            return candidate
    return Path.cwd()


def _resolve_pkg_dir() -> Path:
    try:
        share_dir = Path(get_package_share_directory("nuclear_fleet_nav"))
        if (share_dir / "config" / "facility_zones.yaml").is_file():
            return share_dir
    except Exception:
        pass
    return Path(__file__).resolve().parents[1]


def _deep_merge(base: dict, override: dict) -> dict:
    merged = dict(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(merged.get(k), dict):
            merged[k] = _deep_merge(merged[k], v)
        else:
            merged[k] = v
    return merged


def resolve_nav2_params_file(pkg_dir: Path, use_sim_time_on: bool, requested_params: str) -> str:
    """실물(use_sim_time:=false)은 엄격 기본값을 유지하고, 시뮬레이션일 때만 저프레임 완화값을 병합합니다."""
    default_params = str(pkg_dir / "config" / "nav2_patrol.yaml")
    override_path = pkg_dir / "config" / "nav2_patrol_sim_override.yaml"
    chosen = requested_params.strip() or default_params
    if not use_sim_time_on or chosen != default_params or not override_path.is_file():
        return chosen
    base_data = yaml.safe_load(Path(default_params).read_text(encoding="utf-8")) or {}
    sim_data = yaml.safe_load(override_path.read_text(encoding="utf-8")) or {}
    merged = _deep_merge(base_data, sim_data)
    with tempfile.NamedTemporaryFile(
        mode="w", prefix="nav2_patrol_sim_", suffix=".yaml", delete=False, encoding="utf-8"
    ) as tf:
        yaml.safe_dump(merged, tf, sort_keys=False)
        return tf.name


def _build_actions(context):
    pkg_dir = _resolve_pkg_dir()
    patrol_yaml = str(pkg_dir / "config" / "patrol.yaml")

    demo_on = LaunchConfiguration("demo").perform(context).strip().lower() in ("true", "1", "yes", "on")
    raw_zones = LaunchConfiguration("facility_zones_file").perform(context).strip()
    raw_map = LaunchConfiguration("map").perform(context).strip()

    if demo_on and raw_zones == "facility_zones.yaml":
        zones_file = "facility_zones_patrol_demo.yaml"
    else:
        zones_file = raw_zones or "facility_zones.yaml"

    default_std_map = str(pkg_dir / "maps" / "facility.yaml")
    if demo_on and (not raw_map or raw_map == default_std_map):
        map_yaml = str(pkg_dir / "maps" / "facility_patrol_demo.yaml")
    else:
        map_yaml = raw_map or default_std_map

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_nav2 = LaunchConfiguration("nav2").perform(context).strip().lower() in ("true", "1", "yes", "on")
    auto_start = LaunchConfiguration("auto_start")
    require_facility_estop = LaunchConfiguration("require_facility_estop").perform(context).strip().lower() in (
        "true", "1", "yes", "on"
    )
    continuous_patrol = LaunchConfiguration("continuous_patrol")
    continuous_interval_sec = LaunchConfiguration("continuous_interval_sec")
    default_laps = LaunchConfiguration("default_laps")
    bay_dwell_sec = LaunchConfiguration("bay_dwell_sec")
    nav_timeout_sec = LaunchConfiguration("nav_timeout_sec")
    config_dir = LaunchConfiguration("config_dir")
    log_dir = LaunchConfiguration("log_dir")
    label_reader_dir = LaunchConfiguration("label_reader_dir")
    sim_on = use_sim_time.perform(context).strip().lower() in ("true", "1", "yes", "on")
    nav2_params = resolve_nav2_params_file(
        pkg_dir,
        use_sim_time_on=sim_on,
        requested_params=LaunchConfiguration("params_file").perform(context),
    )
    rviz_config = LaunchConfiguration("rviz_config")

    actions = []
    if use_nav2:
        nav2_bringup_dir = get_package_share_directory("nav2_bringup")
        nav2_include = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(nav2_bringup_dir) / "launch" / "bringup_launch.py")),
            launch_arguments={
                "namespace": "nova_carter",
                "use_namespace": "true",
                "slam": "False",
                "map": map_yaml,
                "use_sim_time": "true" if sim_on else "false",
                "params_file": nav2_params,
                "autostart": "True",
                "use_composition": "True" if sim_on else "False",
            }.items(),
        )
        # 시뮬레이션 풀스택 동시 기동 시 FastDDS 서비스 응답 유실(map_server/change_state) 방지
        actions.append(TimerAction(period=3.0, actions=[nav2_include]) if sim_on else nav2_include)

    def patrol_node(executable: str, name: str, extra_params: dict, condition=None) -> Node:
        return Node(
            package="nuclear_fleet_nav",
            executable=executable,
            name=name,
            namespace="patrol",
            output="screen",
            parameters=[patrol_yaml, {"use_sim_time": sim_on, **extra_params}],
            condition=condition,
        )

    actions.extend(
        [
            patrol_node(
                "manager",
                "manager",
                {
                    "log_dir": log_dir,
                    "auto_start": auto_start,
                    "require_facility_estop": require_facility_estop,
                    "continuous_patrol": continuous_patrol,
                    "continuous_interval_sec": continuous_interval_sec,
                    "default_laps": default_laps,
                },
            ),
            patrol_node(
                "navigator",
                "navigator",
                {
                    "config_dir": config_dir,
                    "facility_zones_file": zones_file,
                    "log_dir": log_dir,
                    "default_laps": default_laps,
                    "bay_dwell_sec": bay_dwell_sec,
                    "nav_timeout_sec": nav_timeout_sec,
                },
            ),
            patrol_node(
                "inspector",
                "inspector",
                {
                    "config_dir": config_dir,
                    "facility_zones_file": zones_file,
                    "log_dir": log_dir,
                    "label_reader_dir": label_reader_dir,
                },
                condition=IfCondition(LaunchConfiguration("inspector")),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="patrol_rviz2",
                condition=IfCondition(LaunchConfiguration("use_rviz")),
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": sim_on}],
                remappings=[
                    ("/tf", "/nova_carter/tf"),
                    ("/tf_static", "/nova_carter/tf_static"),
                ],
                output="screen",
            ),
        ]
    )
    return actions


def generate_launch_description() -> LaunchDescription:
    ws_root = _find_workspace_root()
    pkg_dir = _resolve_pkg_dir()
    return LaunchDescription(
        [
            DeclareLaunchArgument("demo", default_value="false", description="true 면 1열 순찰 시연 배치·지도를 자동 선택"),
            DeclareLaunchArgument("nav2", default_value="true", description="Nav2 스택을 함께 띄움"),
            DeclareLaunchArgument("inspector", default_value="true", description="/patrol/inspector 판정 노드를 함께 띄움"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument("auto_start", default_value="false", description="뜨자마자 순찰 시작"),
            DeclareLaunchArgument(
                "require_facility_estop",
                default_value="false",
                description="true 면 중앙 매니저의 시설 비상정지 값을 받기 전까지 출발 금지 (통합 운용)",
            ),
            DeclareLaunchArgument("continuous_patrol", default_value="false"),
            DeclareLaunchArgument("continuous_interval_sec", default_value="600.0"),
            DeclareLaunchArgument("default_laps", default_value="1"),
            DeclareLaunchArgument("bay_dwell_sec", default_value="0.0"),
            DeclareLaunchArgument("nav_timeout_sec", default_value="120.0"),
            DeclareLaunchArgument("config_dir", default_value=str(pkg_dir / "config")),
            DeclareLaunchArgument("facility_zones_file", default_value="facility_zones.yaml"),
            DeclareLaunchArgument("log_dir", default_value=str(ws_root / "logs")),
            DeclareLaunchArgument(
                "label_reader_dir",
                default_value=str(ws_root / "isaacsim" / "scene" / "assets" / "drum_overpack_band"),
            ),
            DeclareLaunchArgument("map", default_value=str(pkg_dir / "maps" / "facility.yaml")),
            DeclareLaunchArgument("params_file", default_value=str(pkg_dir / "config" / "nav2_patrol.yaml")),
            DeclareLaunchArgument("rviz_config", default_value=str(pkg_dir / "config" / "patrol_rviz.rviz")),
            OpaqueFunction(function=_build_actions),
        ]
    )
