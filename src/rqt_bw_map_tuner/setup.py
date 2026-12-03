from setuptools import setup

package_name = "rqt_bw_map_tuner"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name,
         ["package.xml", "plugin.xml", "README.md"]),
        ("share/" + package_name + "/launch",
         ["launch/map_tuner.launch.py"]),
        ("share/" + package_name + "/doc",
         ["doc/map_tuner_panel.png"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BW Robotics",
    maintainer_email="dev@bw.local",
    description="rqt panel for live PCD -> PGM tuning",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "map_tuner = rqt_bw_map_tuner.standalone:main",
        ],
    },
)
