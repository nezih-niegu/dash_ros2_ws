from glob import glob

from setuptools import setup

package_name = "dashgo_projects"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/worlds", glob("worlds/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Course staff",
    maintainer_email="teacher@example.com",
    description="Launch files and recorders for the Dashgo control projects.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "head_recorder = dashgo_projects.head_recorder:main",
            "nav_recorder = dashgo_projects.nav_recorder:main",
            "path_publisher = dashgo_projects.path_publisher:main",
        ],
    },
)
