from setuptools import find_packages, setup

setup(
    name="hoop_tracking",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/hoop_tracking"]),
        ("share/hoop_tracking", ["package.xml"]),
        ("share/hoop_tracking/launch", ["launch/replay.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["replay = hoop_tracking.replay:main"]},
)
