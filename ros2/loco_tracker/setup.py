from glob import glob

from setuptools import setup

PACKAGE = "loco_tracker"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE, PACKAGE + ".core"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
        ("share/" + PACKAGE + "/launch", glob("launch/*.launch.py")),
        ("share/" + PACKAGE + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Nepike",
    maintainer_email="Nepike@users.noreply.github.com",
    description="LocoTracker: turns the Unitree G1 towards a target point (legs, optionally the waist)",
    license="Unspecified",
    entry_points={
        "console_scripts": [
            "loco_tracker = loco_tracker.node:main",
            "red_target = loco_tracker.red_target:main",
            "check_target = loco_tracker.check_target:main",
        ],
    },
)
