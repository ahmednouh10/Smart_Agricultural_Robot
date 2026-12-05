from glob import glob
from setuptools import setup

package_name = "greenhouse_a5_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ahmednouh",
    maintainer_email="ahmednouh@todo.todo",
    description="A5 Phase 3: Track A integration launch, sim stand-ins, event logger",
    license="BSD-3-Clause",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sim_hw_status = greenhouse_a5_bringup.sim_hw_status:main",
            "gt_perception_gateway = greenhouse_a5_bringup.gt_perception_gateway:main",
            "servo_proxy = greenhouse_a5_bringup.servo_proxy:main",
            "servo_init = greenhouse_a5_bringup.servo_init:main",
            "a5_event_logger = greenhouse_a5_bringup.event_logger:main",
            "sim_operator = greenhouse_a5_bringup.sim_operator:main",
            "ready_gate = greenhouse_a5_bringup.ready_gate:main",
        ],
    },
)
