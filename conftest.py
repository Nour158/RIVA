"""Make the ROS-independent cores importable for plain `python -m pytest` runs.

Inside a built colcon workspace the packages are on the path already; this
only helps on machines without ROS (CI, laptops, the lite simulator).
"""
import pathlib
import sys

SRC = pathlib.Path(__file__).resolve().parent / "ros2_ws" / "src"
for pkg in sorted(SRC.iterdir()):
    if (pkg / pkg.name / "__init__.py").exists() and str(pkg) not in sys.path:
        sys.path.insert(0, str(pkg))
