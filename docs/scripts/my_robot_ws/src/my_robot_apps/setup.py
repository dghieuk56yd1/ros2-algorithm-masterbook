from glob import glob

from setuptools import find_packages, setup

package_name = "my_robot_apps"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Your Name",
    maintainer_email="you@example.com",
    description="Lesson package: programs that give my_robot a job and watch over it.",
    license="Apache-2.0",
    tests_require=["pytest"],
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "tour = my_robot_apps.tour:main",
            "patrol = my_robot_apps.patrol:main",
            "square = my_robot_apps.square:main",
            "plans = my_robot_apps.plans:main",
            "baseline = my_robot_apps.baseline:main",
            "explore = my_robot_apps.explore:main",
            "clean = my_robot_apps.clean:main",
            "preflight = my_robot_apps.preflight:main",
            "health_monitor = my_robot_apps.health_monitor:main",
        ],
    },
)
