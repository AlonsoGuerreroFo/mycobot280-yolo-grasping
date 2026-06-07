from setuptools import setup

package_name = "mycobot_bt"

setup(
    name=package_name,
    version="0.0.0",
    packages=[
        package_name,
        f"{package_name}.behaviors",
        f"{package_name}.trees",
    ],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/launch",
            ["launch/grasping_tree.launch.py"],
        ),
        (
            "share/" + package_name + "/urdf",
            ["urdf/astra_camera.urdf"],
        ),
        (
            "share/" + package_name + "/meshes",
            ["meshes/orbbec_astra.stl"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="alonso",
    maintainer_email="darthetter@gmail.com",
    description="Behavior tree para grasping con myCobot 280 + Orbbec Astra + YOLO.",
    license="BSD",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "grasping_tree = mycobot_bt.grasping_tree_node:main",
            "bt_debug_listener = mycobot_bt.debug_listener_node:main",
            "grasp_trainer = mycobot_bt.grasp_trainer_node:main",
            "conveyor_stop_controller = mycobot_bt.conveyor_stop_controller:main",
        ],
    },
)
