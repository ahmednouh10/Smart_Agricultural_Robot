from setuptools import setup

package_name = "greenhouse_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/perception_sim.launch.py"]),
        ("share/" + package_name + "/config", ["config/perception.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ahmednouh",
    maintainer_email="ahmednouh@todo.todo",
    description="Wrist-camera perception: simulated D405, leaflet detector, petiole estimator",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "d405_sim_camera = greenhouse_perception.d405_sim_camera:main",
            "leaf_detector = greenhouse_perception.leaf_detector:main",
            "petiole_estimator = greenhouse_perception.petiole_estimator:main",
        ],
    },
)
