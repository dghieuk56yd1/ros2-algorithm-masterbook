from glob import glob

from setuptools import find_packages, setup

package_name = "my_robot"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Your Name",
    maintainer_email="you@example.com",
    description="Lesson package: a safety gate for cmd_vel and a drive-distance action.",
    license="Apache-2.0",
    tests_require=["pytest"],
    extras_require={"test": ["pytest"]},
    # --8<-- [start:entry]
    entry_points={
        "console_scripts": [
            "heartbeat = my_robot.heartbeat:main",
            "pulse = my_robot.pulse:main",
            "safety_gate = my_robot.safety_gate:main",
            "gate_view = my_robot.gate_view:main",
            "hold = my_robot.hold:main",
            "drive_distance = my_robot.drive_distance:main",
            "stuck_detector = my_robot.stuck_detector:main",
            "turtle_hunter = my_robot.turtle_hunter:main",
        ],
    },
    # --8<-- [end:entry]
)
