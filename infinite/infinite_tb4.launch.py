"""
Figure-8 test world (tools/make_infinite_world.py) + TurtleBot4, no RMF.
Same pieces as sicnav_airport_bringup/airport_tb4.launch.py minus the airport:
gz sim server (headless), /clock bridge, TurtleBot4 spawn, diffdrive bootstrap.
Started by run_airport.sh WORLD=infinite (which also opens the GUI after spawn).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    x, y, z, yaw = (LaunchConfiguration(n) for n in ("x", "y", "z", "yaw"))
    args = [DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("z", default_value="0.1"),
            DeclareLaunchArgument("yaw", default_value="-1.5708"),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("headless", default_value="1")]

    models = os.path.expanduser("~/.gazebo/models")
    gz_env = {
        "GZ_SIM_RESOURCE_PATH": os.environ.get("GZ_SIM_RESOURCE_PATH", "") + ":" + models,
        "MENGE_RESOURCE_PATH": os.path.join(HERE, "config_resource"),
    }
    server = ExecuteProcess(
        cmd=["gz", "sim", "-s", "-r", "-v", "3", os.path.join(HERE, "infinite_world.sdf"), "-z", "100"],
        additional_env=gz_env, output="screen", name="gz")

    clock_bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", name="manual_clock_bridge",
                        output="screen", arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])

    tb4 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("turtlebot4_gz_bringup"),
                                                   "launch", "turtlebot4_spawn.launch.py")),
        launch_arguments={"model": "standard", "namespace": LaunchConfiguration("namespace"), "x": x, "y": y, "z": z, "yaw": yaw,
                          "rviz": "false", "nav2": "false", "slam": "false", "localization": "false",
                          "use_sim_time": "true"}.items())

    bootstrap = ExecuteProcess(
        cmd=["/bin/bash", os.path.join(get_package_share_directory("sicnav_airport_bringup"),
                                       "scripts", "controller_bootstrap.sh")],
        output="screen")

    return LaunchDescription(args + [server, clock_bridge,
                                     TimerAction(period=6.0, actions=[tb4]),
                                     TimerAction(period=10.0, actions=[bootstrap])])
