from setuptools import find_packages, setup

package_name = "robotics_vision"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sanket Sadashiv Hajare",
    maintainer_email="sankethajare90@gmail.com",
    description="ROS 2 vision publisher for simulated object detections",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "vision_publisher = robotics_vision.vision_publisher_node:main",
            "camera_tf_broadcaster = robotics_vision.camera_tf_broadcaster:main",
            "detection_transformer = robotics_vision.detection_transformer_node:main",
        ],
    },
)