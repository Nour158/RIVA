from glob import glob

from setuptools import setup

package_name = "riva_simulation"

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
    description="Lightweight 3-DOF simulator and mock sensors (Gazebo fallback)",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["sim_lite_node = riva_simulation.sim_lite_node:main"]},
)
