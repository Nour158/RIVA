from glob import glob

from setuptools import setup

package_name = "riva_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RIVA Team A",
    maintainer_email="team@example.com",
    description="P3: heading control, differential mixing and the safety arbiter",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["motion_controller_node = riva_control.motion_controller_node:main", "safety_arbiter_node = riva_control.safety_arbiter_node:main", "manual_input_node = riva_control.manual_input_node:main", "heartbeat_node = riva_control.heartbeat_node:main"]},
)
