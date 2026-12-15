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
        DeclareLaunchArgument("plan_with_clearance_poses", default_value="false", description="true: joint moves through poses above, below, left and right of the object; save the paths."),
        DeclareLaunchArgument("clearance_tool_forward", default_value="false", description="true: the camera looks along +x at every clearance pose instead of at the object."),
        DeclareLaunchArgument("clearance_gap", default_value="0.10", description="m from the object's box to the camera at a clearance pose."),
        DeclareLaunchArgument("plan_with_middle_pose", default_value="false", description="true: joint moves through one middle pose pushed away from collisions; save the paths."),
        DeclareLaunchArgument("plan_with_chomp", default_value="false", description="true: plan each edge with CHOMP only and save the paths."),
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
            "plan_with_clearance_poses": LaunchConfiguration("plan_with_clearance_poses").perform(context).lower() == "true",
            "clearance_tool_forward": LaunchConfiguration("clearance_tool_forward").perform(context).lower() == "true",
            "clearance_gap": float(LaunchConfiguration("clearance_gap").perform(context)),
            "plan_with_middle_pose": LaunchConfiguration("plan_with_middle_pose").perform(context).lower() == "true",
            "plan_with_chomp": LaunchConfiguration("plan_with_chomp").perform(context).lower() == "true",
            # Starting values, not tuned; CHOMP's default clearance (0.2 m) is too wide for this cell.
            "chomp.planning_plugin": "chomp_interface/CHOMPPlanner",
            "chomp.request_adapters": "",
            "chomp.planning_time_limit": 20.0,
            "chomp.max_iterations": 500,
            "chomp.collision_clearance": 0.02,
            "chomp.enable_failure_recovery": True,
        }
        return [Node(
            package="object_placement_planning",
            executable="detour_planner_comparison",
            name="detour_planner_comparison",
            output="screen",
            parameters=[moveit_config.to_dict(), object_pose_config, robots.GetRobotParameters(robot), node_params],
        )]

    return LaunchDescription([*args, OpaqueFunction(function=make_node)])
