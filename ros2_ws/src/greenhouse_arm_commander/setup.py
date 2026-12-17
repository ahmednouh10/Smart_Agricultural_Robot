from setuptools import setup

package_name = "greenhouse_arm_commander"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/dls_selected.json", "config/real_robot.yaml"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="ahmednouh",
    maintainer_email="ahmednouh@todo.todo",
    description="MoveArm action server (M3d-cal) and Servo gate / aligner of the A5 stage",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "move_arm_server = greenhouse_arm_commander.move_arm_server:main",
            "standoff_aligner = greenhouse_arm_commander.standoff_aligner:main",
        ],
    },
)
