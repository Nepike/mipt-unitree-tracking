"""LocoTracker (and, for tests, the red hoodie stand-in for the CV node).

  ros2 launch loco_tracker loco_tracker.launch.py                       # cv/rector_pos from the CV node
  ros2 launch loco_tracker loco_tracker.launch.py shadow:=true red_target:=true
  ros2 launch loco_tracker loco_tracker.launch.py use_waist:=true network_interface:=eth0
  ros2 launch loco_tracker loco_tracker.launch.py namespace:=/keks_test  # /keks_test/loco/..., /keks_test/cv/...

Arguments left empty keep the value from params_file. Relative topic names resolve inside `namespace`.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDES = {           # launch argument -> (parameter, type)
    "shadow": ("shadow", bool),
    "use_waist": ("use_waist", bool),
    "network_interface": ("network_interface", str),
    "python": ("python", str),
}


def _bool(text):
    if text.lower() in ("true", "1", "yes"):
        return True
    if text.lower() in ("false", "0", "no"):
        return False
    raise ValueError("need true or false, got %r" % text)


def _nodes(context):
    get = lambda name: LaunchConfiguration(name).perform(context)      # noqa: E731
    overrides = {}
    for arg, (param, kind) in OVERRIDES.items():
        text = get(arg)
        if text != "":
            overrides[param] = _bool(text) if kind is bool else text
    target, ns = get("target_topic"), get("namespace")
    nodes = [Node(package="loco_tracker", executable="loco_tracker", name="loco_tracker", namespace=ns,
                  output="screen", parameters=[get("params_file"), overrides],
                  remappings=[("loco/target", target)])]
    if _bool(get("red_target")):
        nodes.append(Node(package="loco_tracker", executable="red_target", name="red_target", namespace=ns,
                          output="screen", parameters=[{"topic": target, "device": get("device"),
                                                       "green": _bool(get("green")),
                                                       "fourcc": get("fourcc")}]))
    return nodes


def generate_launch_description():
    config = os.path.join(get_package_share_directory("loco_tracker"), "config", "loco_tracker.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=config, description="parameters of loco_tracker"),
        DeclareLaunchArgument("namespace", default_value="", description="namespace of the nodes, e.g. /keks_test"),
        DeclareLaunchArgument("target_topic", default_value="cv/rector_pos", description="target points"),
        DeclareLaunchArgument("shadow", default_value="", description="true: send nothing to the robot"),
        DeclareLaunchArgument("use_waist", default_value="", description="true: waist allowed at start"),
        DeclareLaunchArgument("network_interface", default_value="", description="robot network interface"),
        DeclareLaunchArgument("python", default_value="", description="interpreter with unitree_sdk2py"),
        DeclareLaunchArgument("red_target", default_value="false", description="true: start the test color detector"),
        DeclareLaunchArgument("device", default_value="auto", description="red_target camera"),
        DeclareLaunchArgument("green", default_value="false", description="Track a green object"),
        DeclareLaunchArgument("fourcc", default_value="YUYV", description="Camera format, e.g. MJPG"),
        OpaqueFunction(function=_nodes),
    ])
