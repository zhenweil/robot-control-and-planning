import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robots  # noqa: E402


# Replays a saved tour (the per-start result JSON of object_gtsp_co_optimize or sgd_placement) in MoveIt to debug it visually.
# display mode needs nothing else: this launch starts robot_state_publisher and RViz (use_rviz) and the node publishes the joint states.
# execute mode needs move_group running (the same as execute_on_robot of the other launches); then set use_rviz:=false.
def generate_launch_description():
    args = [
        DeclareLaunchArgument("robot", default_value="a0509", description="Robot name from robots.py."),
        DeclareLaunchArgument("mesh_path", description="Object mesh of the run."),
        DeclareLaunchArgument("result_file", description="Result JSON with joint_solutions (tour order) and the object position x, y, z."),
        DeclareLaunchArgument("params_file", default_value="", description="Settings YAML of the run (for the joint margin)."),
        DeclareLaunchArgument("replay_mode", default_value="display", description="display: show each edge as a planned path in RViz. execute: run it through move_group."),
        DeclareLaunchArgument("replay_solver", default_value="saved", description="saved: the run's own paths. moveit: MoveIt follows each camera line from the saved pose (display mode only)."),
        DeclareLaunchArgument("replay_edges", default_value="", description="Comma-separated edge indices to replay, for example 5,24; empty: all."),
        DeclareLaunchArgument("pause_sec", default_value="1.0", description="Pause after each displayed edge."),
        DeclareLaunchArgument("loop", default_value="false", description="true: repeat until stopped."),
        DeclareLaunchArgument("show_collisions", default_value="true", description="For a detour edge, first play the straight joint move to its first collision and highlight what touches."),
        DeclareLaunchArgument("collision_hold_sec", default_value="3.0", description="How long to hold the colliding pose."),
        DeclareLaunchArgument("use_rviz", default_value="true", description="Start robot_state_publisher and RViz."),
    ]

    object_pose_config = PathJoinSubstitution([FindPackageShare("object_placement_planning"), "config", "object_pose.yaml"])
    rviz_config = PathJoinSubstitution([FindPackageShare("object_placement_planning"), "config", "viewpoint_planner.rviz"])
    use_rviz = LaunchConfiguration("use_rviz")

    def make_node(context):
        robot = robots.GetRobot(LaunchConfiguration("robot").perform(context))
        params_file = os.path.expanduser(LaunchConfiguration("params_file").perform(context))
        moveit_config = robots.ShrinkJointRanges(robots.GetMoveItConfig(robot), robots.GetJointMargin(params_file))
        node_params = {
            "mesh_path": LaunchConfiguration("mesh_path").perform(context),
            "mesh_scale": 0.01,
            "result_file": os.path.expanduser(LaunchConfiguration("result_file").perform(context)),
            "replay_mode": LaunchConfiguration("replay_mode").perform(context),
            "replay_solver": LaunchConfiguration("replay_solver").perform(context),
            "replay_edges": LaunchConfiguration("replay_edges").perform(context),
            "pause_sec": float(LaunchConfiguration("pause_sec").perform(context)),
            "loop": LaunchConfiguration("loop").perform(context).lower() == "true",
            "show_collisions": LaunchConfiguration("show_collisions").perform(context).lower() == "true",
            "collision_hold_sec": float(LaunchConfiguration("collision_hold_sec").perform(context)),
        }
        nodes = [Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="log",
            parameters=[moveit_config.robot_description],
            condition=IfCondition(use_rviz),
        )]
        if robot["base_link"]:  # a URDF without its own world link
            nodes.append(Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                output="log",
                arguments=["0", "0", "0", "0", "0", "0", "world", robot["base_link"]],
                condition=IfCondition(use_rviz),
            ))
        nodes.append(Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
            condition=IfCondition(use_rviz),
        ))
        nodes.append(Node(
            package="object_placement_planning",
            executable="tour_replay",
            name="tour_replay",
            output="screen",
            parameters=[moveit_config.to_dict(), object_pose_config, robots.GetRobotParameters(robot), node_params],
        ))
        return nodes

    return LaunchDescription([*args, OpaqueFunction(function=make_node)])
