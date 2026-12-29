"""
UR5e sorting cell simulation.

  ros2 launch sorting_cell_gazebo sorting_cell_sim.launch.py                    # two-finger gripper (default)
  ros2 launch sorting_cell_gazebo sorting_cell_sim.launch.py gripper:=suction   # detachable-joint "suction" gripper
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

COLORS = ["red", "green", "blue"]


def launch_setup(context, *args, **kwargs):
    gripper = LaunchConfiguration("gripper").perform(context)

    gazebo_pkg = get_package_share_directory("sorting_cell_gazebo")
    ur_sim_pkg = get_package_share_directory("ur_simulation_gz")
    ur_moveit_pkg = get_package_share_directory("ur_moveit_config")

    world_file = os.path.join(gazebo_pkg, "worlds", "sorting_cell.sdf")

    sim_args = {
        "ur_type": "ur5e",
        "safety_limits": "true",
        "world_file": world_file,
        "launch_rviz": "false",
    }
    nodes = []
    bridge_args = [
        "/overhead_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
        "/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    ]

    if gripper == "fingers":
        sim_args["description_file"] = os.path.join(
            gazebo_pkg, "urdf", "ur_sorting_cell_fingers.urdf.xacro")
        sim_args["controllers_file"] = os.path.join(
            gazebo_pkg, "config", "sorting_cell_controllers.yaml")
        # the UR launch does not know about our gripper controller, so spawn it ourselves
        nodes.append(Node(
            package="controller_manager",
            executable="spawner",
            arguments=["gripper_controller", "--controller-manager", "/controller_manager",
                       "--controller-manager-timeout", "120"],
            output="screen",
        ))
    elif gripper == "suction":
        sim_args["description_file"] = os.path.join(
            gazebo_pkg, "urdf", "ur_sorting_cell.urdf.xacro")
        for c in COLORS:
            bridge_args += [
                f"/gripper/attach/cube_{c}@std_msgs/msg/Empty]gz.msgs.Empty",
                f"/gripper/detach/cube_{c}@std_msgs/msg/Empty]gz.msgs.Empty",
                f"/gripper/state/cube_{c}@std_msgs/msg/String[gz.msgs.StringMsg",
            ]
    else:
        raise RuntimeError(f"gripper must be 'fingers' or 'suction', got '{gripper}'")

    # 1) UR5e + Gazebo + ros2_control, inside OUR world
    nodes.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ur_sim_pkg, "launch", "ur_sim_control.launch.py")),
        launch_arguments=sim_args.items(),
    ))
    # 2) MoveIt + RViz
    nodes.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ur_moveit_pkg, "launch", "ur_moveit.launch.py")),
        launch_arguments={
            "ur_type": "ur5e",
            "use_sim_time": "true",
            "launch_rviz": "true",
            "launch_servo": "false",
        }.items(),
    ))
    # 3) Gazebo <-> ROS bridge ( [ = Gazebo->ROS,  ] = ROS->Gazebo )
    nodes.append(Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        arguments=bridge_args, output="screen",
    ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "gripper", default_value="fingers", choices=["fingers", "suction"],
            description="Which gripper to simulate"),
        OpaqueFunction(function=launch_setup),
    ])
