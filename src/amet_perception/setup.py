from setuptools import find_packages, setup

package_name = "amet_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AMET Team",
    maintainer_email="team@example.com",
    description="Replaceable perception pipeline and safe placeholder node.",
    license="Proprietary",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "perception_node = amet_perception.perception_node:main",
            "bev_node = amet_perception.opencv.bev:main",
            "detector_node = amet_perception.detector_node:main",
            "road_sem_node = amet_perception.road_sem_node:main",
            "traffic_light_node = amet_perception.opencv.traffic_light:main",
            "traffic_light_roi_node = amet_perception.traffic_light_roi_node:main",
            "traffic_light_start_test = amet_perception.opencv.traffic_light_start_test:main",
            "camera_pose_hold = amet_perception.camera_pose_hold:main",
            "sim_truth_publisher = amet_perception.sim_truth_publisher:main",
        ],
    },
)
