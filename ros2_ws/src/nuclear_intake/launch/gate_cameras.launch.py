"""게이트 검사 카메라 노드 cam1 · entrance 만 /intake 네임스페이스에 띄웁니다 (판정기 = 외형 모델 + 라벨 판독, GPU).

Isaac Sim 이 영상을 토픽 (/intake/cam1 · /intake/entrance 의 rgb · depth) 으로 보내면 이 노드들이 모델을 직접 돌려 판정합니다.
torch · timm · OpenCV 가 있어야 하므로 보통 도커 이미지로 띄웁니다 (docker/run.sh 가 이 launch 를 씀).
나머지 노드는 다른 곳에서 intake.launch.py gate_cameras:=false 로 띄웁니다. intake.launch.py 도 gate_cameras:=true 면 이것을 씁니다.

    ROS_DOMAIN_ID=129 ros2 launch nuclear_intake gate_cameras.launch.py weights_dir:=/weights

weights_dir: 기준 폴더 (models/weights: 백본 캐시 hub 와 기준 inspection). 비우면 INTAKE_WEIGHTS_DIR, 그것도 없으면 저장소 안
(isaacsim/scene/intake_inspection/models/weights). label_textures: 라벨 기준 그림 폴더 (비우면 INTAKE_LABEL_TEXTURES, 저장소 안).
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WEIGHTS_ENV = "INTAKE_WEIGHTS_DIR"
TEXTURES_ENV = "INTAKE_LABEL_TEXTURES"


def _nodes(context):
    params = str(Path(get_package_share_directory("nuclear_intake")) / "config" / "intake.yaml")
    overrides = {}
    weights = LaunchConfiguration("weights_dir").perform(context).strip() or os.environ.get(WEIGHTS_ENV, "")
    textures = LaunchConfiguration("label_textures").perform(context).strip() or os.environ.get(TEXTURES_ENV, "")
    if weights:
        overrides["weights_dir"] = weights
    if textures:
        overrides["label_textures"] = textures
    return [Node(package="nuclear_intake", executable="camera", name=name, namespace="intake", output="screen",
                 parameters=[params, overrides]) for name in ("cam1", "entrance")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("weights_dir", default_value="",
                              description=f"기준 폴더 models/weights (비우면 {WEIGHTS_ENV} 또는 저장소 안)"),
        DeclareLaunchArgument("label_textures", default_value="",
                              description=f"라벨 기준 그림 폴더 (비우면 {TEXTURES_ENV} 또는 저장소 안)"),
        OpaqueFunction(function=_nodes),
    ])
