import os
from glob import glob

from setuptools import find_packages, setup

package_name = "dashgo_control"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Course instructor",
    maintainer_email="instructor@example.com",
    description="Topic-based controllers for the Dashgo B1",
    license="BSD-3-Clause",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "go_to_goal = dashgo_control.go_to_goal:main",
            "cmd_shaper = dashgo_control.cmd_shaper:main",
            "lyapunov_controller = dashgo_control.lyapunov_controller:main",
            "mission = dashgo_control.mission:main",
            "passenger_challenge = dashgo_control.passenger_challenge:main",
            "identify_passenger = dashgo_control.identify_passenger:main",
        ],
    },
)
