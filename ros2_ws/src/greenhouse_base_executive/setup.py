from setuptools import setup

package_name = "greenhouse_base_executive"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/base_executive.launch.py"]),
        ("share/" + package_name + "/config",
         ["config/twist_mux.yaml", "config/row_drive.yaml", "config/safety_supervisor.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ahmed Nouh",
    maintainer_email="ahmednouh@todo.todo",
    description="Base executive of the A5 migration: twist_mux config, row_drive, safety_supervisor",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "row_drive = greenhouse_base_executive.row_drive:main",
            "link_keeper = greenhouse_base_executive.link_keeper:main",
            "gyro_zero = greenhouse_base_executive.gyro_zero:main",
            "safety_supervisor = greenhouse_base_executive.safety_supervisor:main",
        ],
    },
)
