import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robots  # noqa: E402


# Replans saved detour edges (edges_file, written from the sweep results) with several OMPL planners and time limits and prints the joint path lengths.
def generate_launch_description():
    args = [
        DeclareLaunchArgument("robot", default_value="a0509", description="Robot name from robots.py."),
        DeclareLaunchArgument("mesh_path", description="Object mesh the detour edges were planned around."),
        DeclareLaunchArgument("edges_file", description="JSON with the edges: object, start, goal, reference_length."),
        DeclareLaunchArgument("params_file", default_value="", description="Settings YAML of the sweep (for the joint margin)."),
        DeclareLaunchArgument("comparison_output", default_value="/tmp/detour_planner_comparison.json"),
        DeclareLaunchArgument("comparison_long_time", default_value="5.0"),
        DeclareLaunchArgument("comparison_max_edges", default_value="1000"),
        DeclareLaunchArgument("diagnose_edges", default_value="false", description="true: only check what blocks the straight move of each edge, no planning."),
    ]

    object_pose_config = PathJoinSubstitution([FindPackageShare("object_placement_planning"), "config", "object_pose.yaml"])

    def make_node(context):
        robot = robots.GetRobot(LaunchConfiguration("robot").perform(context))
        params_file = os.path.expanduser(LaunchConfiguration("params_file").perform(context))
        moveit_config = robots.ShrinkJointRanges(robots.GetMoveItConfig(robot), robots.GetJointMargin(params_file))
        node_params = {
            "mesh_path": LaunchConfiguration("mesh_path").perform(context),
            "mesh_scale": 0.01,
            "edges_file": LaunchConfiguration("edges_file").perform(context),
            "comparison_output": LaunchConfiguration("comparison_output").perform(context),
            "comparison_long_time": float(LaunchConfiguration("comparison_long_time").perform(context)),
            "comparison_max_edges": int(LaunchConfiguration("comparison_max_edges").perform(context)),
            "diagnose_edges": LaunchConfiguration("diagnose_edges").perform(context).lower() == "true",
        }
        return [Node(
            package="object_placement_planning",
            executable="detour_planner_comparison",
            name="detour_planner_comparison",
            output="screen",
            parameters=[moveit_config.to_dict(), object_pose_config, robots.GetRobotParameters(robot), node_params],
        )]

    return LaunchDescription([*args, OpaqueFunction(function=make_node)])
