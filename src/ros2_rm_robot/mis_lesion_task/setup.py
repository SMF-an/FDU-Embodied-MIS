from glob import glob
import os

from setuptools import setup


package_name = "mis_lesion_task"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "web"), glob("web/*.html")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="FDU Embodied MIS",
    maintainer_email="rm@todo.todo",
    description="Lesion marking and scripted RCM dissection for the dual-arm MIS setup.",
    license="PolyForm-Noncommercial-1.0.0",
    entry_points={
        "console_scripts": [
            "lesion_calibrate = mis_lesion_task.lesion_calibrate:main",
            "lesion_autocut = mis_lesion_task.lesion_autocut:main",
            "lesion_dashboard = mis_lesion_task.lesion_dashboard:main",
        ],
    },
)
