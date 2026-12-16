from setuptools import find_packages, setup

package_name = "drum_vision"

# ament_python 패키지 (colcon 이 ROS 2 노드용으로 설치) 이면서 pip install -e 로도 설치할 수 있는 순수 파이썬 라이브러리입니다.
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={"drum_vision.anomaly": ["licenses/*"], "drum_vision.anomaly.cfm": ["LICENSE.txt"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools", "numpy"],
    extras_require={
        "camera": ["opencv-python-headless", "PyYAML"],
        "label": ["opencv-python-headless", "zxing-cpp"],
        "models": ["torch", "torchvision", "timm", "scipy", "Pillow", "opencv-python-headless"],
    },
    zip_safe=True,
    maintainer="wonjun",
    maintainer_email="noreply@rokey.local",
    description="반입 드럼 검출 라이브러리: 외형 이상 탐지(AnomalyDINO 등) · 라벨 판독 · 상단 카메라 깊이 추정 · Cam2 윗면 원 맞춤",
    license="MIT (anomaly: Apache-2.0, anomaly/cfm: 연구 · 교육용, cfm/LICENSE.txt)",
    tests_require=["pytest"],
)
