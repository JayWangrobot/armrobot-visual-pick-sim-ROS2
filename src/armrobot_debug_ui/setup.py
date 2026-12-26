from setuptools import setup

package_name = "armrobot_debug_ui"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/debug_ui.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "armrobot_debug_ui = armrobot_debug_ui.armrobot_debug_ui:main",
        ],
    },
)
