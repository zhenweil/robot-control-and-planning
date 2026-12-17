// Runs object_gtsp_co_optimize: reads parameters, runs the descent, reports the result and saves it.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <json/json.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "object_placement_planning/joint_travel.hpp"
#include "object_placement_planning/object_gtsp_co_optimize_setup.hpp"
#include "object_placement_planning/object_gtsp_co_optimizer.hpp"
#include "object_placement_planning/object_placement.hpp"
#include "object_placement_planning/real_cost_planning.hpp"
#include "object_placement_planning/scene_geometry.hpp"
#include "object_placement_planning/viewpoint_io.hpp"
#include "object_placement_planning/viewpoint_types.hpp"

namespace
{

constexpr double degrees_per_radian = 180.0 / M_PI;

using Joints = std::vector<double>;
using MarkerArrayPublisher = rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr;

}  // namespace

class ObjectGtspCoOptimizeNode : public rclcpp::Node
{
public:
	ObjectGtspCoOptimizeNode() : Node("object_gtsp_co_optimize", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
	{
	}

	void run()
	{
		this->readParameters();
		const std::vector<Eigen::Isometry3d> viewpoints_at_nominal = LoadTourTcpPoses(this->tour_input_dir);  // abs
		std::vector<Eigen::Isometry3d> viewpoints = viewpoints_at_nominal;  // relative to the object position
		for (Eigen::Isometry3d& viewpoint : viewpoints)
			viewpoint.translation() -= this->nominal_position;
		const int num_viewpoints = static_cast<int>(viewpoints.size());

		robot_model_loader::RobotModelLoader loader(this->shared_from_this(), "robot_description");
		this->model = loader.getModel();
		this->scene = BuildLocalCollisionScene(this->shared_from_this(), this->mesh_path, this->mesh_scale, this->nominal_position, this->object_rotation);
		object_gtsp_co_optimize::AddMountingSurface(this->scene);
		object_gtsp_co_optimize::AddTurntable(this->scene, this->mesh_path, this->mesh_scale);
		const MarkerArrayPublisher marker_publisher = this->create_publisher<visualization_msgs::msg::MarkerArray>("/object_placement_markers", rclcpp::QoS(1).transient_local());
		const MarkerArrayPublisher progress_publisher = this->create_publisher<visualization_msgs::msg::MarkerArray>("/object_placement_progress_markers", rclcpp::QoS(1).transient_local());
		visualization_msgs::msg::MarkerArray surface_markers;
		surface_markers.markers.push_back(object_gtsp_co_optimize::GetMountingSurfaceMarker(this->model->getRootLinkName(), this->now()));
		marker_publisher->publish(surface_markers);

		const object_gtsp_co_optimize::Settings settings = object_gtsp_co_optimize::ReadSettings(*this);
		const object_gtsp_co_optimize::DescentLimits& limits = settings.descent_limits;
		RCLCPP_INFO(this->get_logger(), "Loaded %d tour poses; co-optimizing in box (%.2f..%.2f, %.2f..%.2f, %.2f..%.2f) m, budget %.0f s", num_viewpoints, limits.search_box_lower_bound.x(), limits.search_box_upper_bound.x(), limits.search_box_lower_bound.y(), limits.search_box_upper_bound.y(), limits.search_box_lower_bound.z(), limits.search_box_upper_bound.z(), limits.time_budget);

		const auto start_time = std::chrono::steady_clock::now();
		auto get_elapsed_seconds = [&]() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count(); };
		const object_gtsp_co_optimize::ProgressDisplay progress_display{this->mesh_path, this->mesh_scale, this->show_tool_path, progress_publisher};
		object_gtsp_co_optimize::Optimizer optimizer(this->shared_from_this(), this->model, this->scene, this->group_name, viewpoints, this->object_rotation, this->home_pose, settings, progress_display);
		object_gtsp_co_optimize::TourSolution solution = optimizer.runDescent(this->start_position);
		object_gtsp_co_optimize::TourSolution fewest_solution = optimizer.getFewestReconfigurationsSolution();
		// Restarts from random spots around the best one while time is left, as SGD's.
		const double random_restart_radius = this->getParameter<double>("co_random_restart_radius", 0.0);  // m per axis; 0 = off
		std::mt19937 restart_rng(static_cast<unsigned int>(settings.ik_settings.random_ik_seed));
		std::uniform_real_distribution<double> restart_offset(-random_restart_radius, random_restart_radius);
		while (random_restart_radius > 0.0 && rclcpp::ok())
		{
			const double time_left = settings.descent_limits.time_budget - get_elapsed_seconds();
			if (time_left < 1.0)
				break;
			// Capped to the search box, so the logged spot is where the descent really starts.
			const Eigen::Vector3d restart_spot = Eigen::Vector3d(solution.placement_ik.object_position + Eigen::Vector3d(restart_offset(restart_rng), restart_offset(restart_rng), restart_offset(restart_rng))).cwiseMax(settings.descent_limits.search_box_lower_bound).cwiseMin(settings.descent_limits.search_box_upper_bound);
			object_gtsp_co_optimize::Settings restart_settings = settings;
			restart_settings.descent_limits.time_budget = time_left;
			object_gtsp_co_optimize::Optimizer restart_optimizer(this->shared_from_this(), this->model, this->scene, this->group_name, viewpoints, this->object_rotation, this->home_pose, restart_settings, progress_display);
			const object_gtsp_co_optimize::TourSolution restarted = restart_optimizer.runDescent(restart_spot);
			if (object_gtsp_co_optimize::HasFewerReconfigurations(restart_optimizer.getFewestReconfigurationsSolution(), fewest_solution))
				fewest_solution = restart_optimizer.getFewestReconfigurationsSolution();
			const bool reaches_more = restarted.placement_ik.num_reached > solution.placement_ik.num_reached;
			const bool cheaper = restarted.placement_ik.num_reached == solution.placement_ik.num_reached && restarted.total_cost < solution.total_cost - 1e-9;
			RCLCPP_INFO(this->get_logger(), "random restart from abs (%.4f, %.4f, %.4f): reached %d vs %d, cost %.2f vs %.2f, %d vs %d reconfigurations (%.1f s)%s", restart_spot.x(), restart_spot.y(), restart_spot.z(), restarted.placement_ik.num_reached, solution.placement_ik.num_reached, restarted.total_cost, solution.total_cost, restarted.num_reconfigurations, solution.num_reconfigurations, get_elapsed_seconds(), reaches_more || cheaper ? "  <-- kept" : "");
			if (reaches_more || cheaper)
				solution = restarted;
		}
		const double search_seconds = get_elapsed_seconds();
		const bool all_reached = solution.placement_ik.num_reached == num_viewpoints;
		const Eigen::Vector3d& object_position = solution.placement_ik.object_position;

		const std::vector<Joints> tour_poses = optimizer.getPosesInTourOrder(solution.placement_ik, solution.order);
		scene_geometry::MoveObject(this->scene, scene_geometry::MakeIsometry(object_position, this->object_rotation));
		// Measured on the paths the search scored; a failed edge counts the failed cost.
		std::vector<std::array<double, 4>> edge_details;
		double planned_length = 0.0;  // rad
		double planned_time = 0.0;  // s, for reference
		if (all_reached)
		{
			edge_details = MeasureTourEdgePaths(this->model, this->group_name, "tool0", solution.edge_paths, solution.edge_used_ompl, /*count_last_joint=*/false);
			const std::vector<double> edge_times = TimeTourEdgePaths(this->model, this->group_name, solution.edge_paths);
			for (size_t edge_index = 0; edge_index < edge_details.size(); ++edge_index)
			{
				const bool is_failed = edge_details[edge_index][0] < 0.0;
				planned_length += is_failed ? settings.tour_settings.failed_edge_cost : edge_details[edge_index][0];
				planned_time += edge_times[edge_index] < 0.0 ? this->unreachable_time_penalty : edge_times[edge_index];
			}
		}
		const double smallest_margin = optimizer.computeSmallestJointMargin(tour_poses);
		const double seconds = get_elapsed_seconds();
		// Independent count, after the timed search: MoveIt Cartesian paths along each edge.
		int num_cartesian_reconfigurations = -1;
		std::vector<int> reconfiguration_edge_flags;
		if (all_reached)
		{
			reconfiguration_edge_flags = FindStraightLineReconfigurationEdges(this->model, this->scene, this->group_name, "tool0", tour_poses, settings.tour_settings.reconfiguration_check_camera_move_per_step, settings.tour_settings.reconfiguration_check_camera_turn_per_step_deg / degrees_per_radian, settings.tour_settings.path_check_max_joint_jump_deg / degrees_per_radian);
			if (reconfiguration_edge_flags.empty() || reconfiguration_edge_flags.front() >= 0)
				num_cartesian_reconfigurations = static_cast<int>(std::count(reconfiguration_edge_flags.begin(), reconfiguration_edge_flags.end(), 1));
		}
		// How far the camera strays from the straight line between consecutive viewpoints on the path that is run, measured on the planned edges.
		// A reconfiguration by camera deviation: an edge whose run path strays farther than this from the straight line between its viewpoints.
		const double deviation_threshold = this->getParameter<double>("reconfiguration_deviation_threshold_m", 0.02);
		int num_deviation_reconfigurations = -1;
		if (!edge_details.empty())
		{
			num_deviation_reconfigurations = static_cast<int>(std::count_if(edge_details.begin(), edge_details.end(), [&](const std::array<double, 4>& edge) { return edge[1] > deviation_threshold; }));
			RCLCPP_INFO(this->get_logger(), "Reconfigurations by camera deviation (more than %.0f cm off the straight line on the run path): %d", deviation_threshold * 100.0, num_deviation_reconfigurations);
		}
		if (!edge_details.empty())
		{
			double largest_position_deviation = 0.0, total_position_deviation = 0.0, largest_orientation_deviation = 0.0, total_orientation_deviation = 0.0;
			int num_measured_edges = 0, num_ompl_edges = 0;
			for (const std::array<double, 4>& edge : edge_details)
			{
				if (edge[0] < 0.0)
					continue;
				++num_measured_edges;
				num_ompl_edges += edge[3] > 0.5 ? 1 : 0;
				largest_position_deviation = std::max(largest_position_deviation, edge[1]);
				total_position_deviation += edge[1];
				largest_orientation_deviation = std::max(largest_orientation_deviation, edge[2]);
				total_orientation_deviation += edge[2];
			}
			RCLCPP_INFO(this->get_logger(), "Camera deviation from the straight line on the run path: %d of %d edges without a straight camera path; position largest %.1f cm, mean %.1f cm; orientation largest %.1f deg, mean %.1f deg", num_ompl_edges, num_measured_edges, largest_position_deviation * 100.0, num_measured_edges > 0 ? total_position_deviation / num_measured_edges * 100.0 : 0.0, largest_orientation_deviation * degrees_per_radian, num_measured_edges > 0 ? total_orientation_deviation / num_measured_edges * degrees_per_radian : 0.0);
		}
		if (!reconfiguration_edge_flags.empty() && reconfiguration_edge_flags.front() >= 0)
			for (size_t edge_index = 0; edge_index < reconfiguration_edge_flags.size() && edge_index < edge_details.size(); ++edge_index)
				if (reconfiguration_edge_flags[edge_index] == 1)
					RCLCPP_INFO(this->get_logger(), "Reconfiguration edge %zu (MoveIt): camera %.1f cm off the straight line on the run path, %.0f deg, path %.1f rad, %s", edge_index, edge_details[edge_index][1] * 100.0, edge_details[edge_index][2] * degrees_per_radian, edge_details[edge_index][0], edge_details[edge_index][3] > 0.5 ? "planned by OMPL" : "straight camera path");
		if (all_reached)
			RCLCPP_INFO(this->get_logger(), "Done. Object abs (%.4f, %.4f, %.4f) m -- reaches all %d poses, planned length %.1f deg (%d failed edges), %d reconfigurations, smallest joint margin %.2f deg beyond the hard limit; planned time %.2f s for reference (%.1f s).", object_position.x(), object_position.y(), object_position.z(), num_viewpoints, planned_length * degrees_per_radian, solution.num_failed_edges, solution.num_reconfigurations, smallest_margin * degrees_per_radian, planned_time, seconds);
		if (all_reached)
			RCLCPP_INFO(this->get_logger(), "MoveIt Cartesian check: %d reconfigurations (this node counted %d)", num_cartesian_reconfigurations, solution.num_reconfigurations);
		if (all_reached)
		{
			optimizer.logReconfigurationCauses(solution);
			optimizer.logDetourCauses(solution);
		}
		else
			RCLCPP_WARN(this->get_logger(), "Done. Object abs (%.4f, %.4f, %.4f) m -- reaches only %d/%d poses (%.1f s).", object_position.x(), object_position.y(), object_position.z(), std::max(0, solution.placement_ik.num_reached), num_viewpoints, seconds);

		Json::Value result_json;
		result_json["ok"] = all_reached;
		result_json["num_reachable"] = std::max(0, solution.placement_ik.num_reached);
		result_json["num_total"] = num_viewpoints;
		result_json["x"] = object_position.x();
		result_json["y"] = object_position.y();
		result_json["z"] = object_position.z();
		result_json["planned_travel_deg"] = all_reached ? planned_length * degrees_per_radian : -1.0;
		result_json["planned_time"] = all_reached ? planned_time : -1.0;  // s
		result_json["straight_tour_cost_deg"] = solution.tour_length * degrees_per_radian;
		result_json["failed_edges"] = solution.num_failed_edges;
		result_json["reconfigurations"] = solution.num_reconfigurations;
		result_json["cartesian_reconfigurations"] = num_cartesian_reconfigurations;
		result_json["deviation_reconfigurations"] = num_deviation_reconfigurations;
		result_json["smallest_joint_margin_deg"] = smallest_margin * degrees_per_radian;
		result_json["search_seconds"] = search_seconds;
		result_json["seconds"] = seconds;
		for (int viewpoint : solution.order)
			result_json["tour_order"].append(viewpoint);
		for (int flag : reconfiguration_edge_flags)
			result_json["edge_reconfiguration"].append(flag == 1);
		for (const std::array<double, 4>& edge : edge_details)
		{
			result_json["edge_planned_length_rad"].append(edge[0]);
			result_json["edge_camera_position_deviation_m"].append(edge[1]);
			result_json["edge_camera_orientation_deviation_deg"].append(edge[2] * degrees_per_radian);
			result_json["edge_used_ompl"].append(edge[3] > 0.5);
		}
		for (const Joints& pose : tour_poses)
		{
			Json::Value joints_json(Json::arrayValue);
			for (double value : pose)
				joints_json.append(value);
			result_json["joint_solutions"].append(joints_json);
		}
		// Per edge the waypoints that were scored; empty = failed. Replay and execution use these.
		for (const std::vector<Joints>& path : solution.edge_paths)
		{
			Json::Value path_json(Json::arrayValue);
			for (const Joints& waypoint : path)
			{
				Json::Value waypoint_json(Json::arrayValue);
				for (double value : waypoint)
					waypoint_json.append(value);
				path_json.append(waypoint_json);
			}
			result_json["edge_paths"].append(path_json);
		}
		// Second tour kept: fewest reconfigurations; the fields above are the cheapest.
		if (fewest_solution.placement_ik.num_reached == num_viewpoints)
		{
			double fewest_planned_length = 0.0;  // rad
			for (const std::array<double, 4>& edge : MeasureTourEdgePaths(this->model, this->group_name, "tool0", fewest_solution.edge_paths, fewest_solution.edge_used_ompl, /*count_last_joint=*/false))
				fewest_planned_length += edge[0] < 0.0 ? settings.tour_settings.failed_edge_cost : edge[0];
			Json::Value& fewest_json = result_json["fewest_reconfigurations"];
			fewest_json["reconfigurations"] = fewest_solution.num_reconfigurations;
			fewest_json["planned_travel_deg"] = fewest_planned_length * degrees_per_radian;
			fewest_json["failed_edges"] = fewest_solution.num_failed_edges;
			fewest_json["x"] = fewest_solution.placement_ik.object_position.x();
			fewest_json["y"] = fewest_solution.placement_ik.object_position.y();
			fewest_json["z"] = fewest_solution.placement_ik.object_position.z();
			for (int viewpoint : fewest_solution.order)
				fewest_json["tour_order"].append(viewpoint);
			for (const Joints& pose : optimizer.getPosesInTourOrder(fewest_solution.placement_ik, fewest_solution.order))
			{
				Json::Value joints_json(Json::arrayValue);
				for (double value : pose)
					joints_json.append(value);
				fewest_json["joint_solutions"].append(joints_json);
			}
			for (const std::vector<Joints>& path : fewest_solution.edge_paths)
			{
				Json::Value path_json(Json::arrayValue);
				for (const Joints& waypoint : path)
				{
					Json::Value waypoint_json(Json::arrayValue);
					for (double value : waypoint)
						waypoint_json.append(value);
					path_json.append(waypoint_json);
				}
				fewest_json["edge_paths"].append(path_json);
			}
			RCLCPP_INFO(this->get_logger(), "Fewest-reconfiguration tour: %d reconfigurations, planned length %.1f deg", fewest_solution.num_reconfigurations, fewest_planned_length * degrees_per_radian);
		}
		std::filesystem::create_directories(this->output_dir);
		std::ofstream(this->output_dir + "/object_gtsp_co_optimize_result.json") << result_json;
		// One file per start, so later checks need no rerun.
		char start_label[64];
		std::snprintf(start_label, sizeof(start_label), "%.3f_%.3f_%.3f", this->start_position.x(), this->start_position.y(), this->start_position.z());
		std::ofstream(this->output_dir + "/object_gtsp_co_optimize_result_" + start_label + ".json") << result_json;

		// Final markers, drawn as object_placement draws them.
		ObjectPlacementResult placement_result;
		placement_result.ok = all_reached;
		placement_result.x = object_position.x();
		placement_result.y = object_position.y();
		placement_result.z = object_position.z();
		placement_result.tour_order = solution.order;
		for (int viewpoint : solution.order)
			placement_result.joint_solutions.push_back(solution.placement_ik.is_reached[static_cast<size_t>(viewpoint)] ? solution.placement_ik.ik_solutions[static_cast<size_t>(viewpoint)].joints : Joints());
		visualization_msgs::msg::MarkerArray final_markers = BuildObjectPlacementMarkerArray(this->now(), this->mesh_path, this->mesh_scale, this->nominal_position, this->object_rotation, viewpoints_at_nominal, placement_result, this->show_tool_path);
		final_markers.markers.push_back(object_gtsp_co_optimize::GetMountingSurfaceMarker(this->model->getRootLinkName(), this->now()));
		marker_publisher->publish(final_markers);
		optimizer.publishProgressMarkers(solution.placement_ik, solution.order, Eigen::Vector3d::Zero());

		if (this->execute_on_robot && !all_reached)
			RCLCPP_WARN(this->get_logger(), "Not executing: the tour misses viewpoints.");
		else if (this->execute_on_robot)
			this->executeTour(solution, viewpoints, tour_poses, marker_publisher);
		while (this->keep_alive && rclcpp::ok())
		{
			std::this_thread::sleep_for(std::chrono::seconds(2));
			marker_publisher->publish(final_markers);
		}
	}

private:
	template <typename T>
	T getParameter(const std::string& name, const T& fallback)
	{
		return object_gtsp_co_optimize::GetParameter<T>(*this, name, fallback);
	}

	void readParameters()
	{
		this->group_name = this->getParameter<std::string>("group_name", "panda_arm");
		this->mesh_path = this->getParameter<std::string>("mesh_path", "");
		if (this->mesh_path.empty())
			this->mesh_path = ament_index_cpp::get_package_share_directory("object_placement_planning") + "/meshes/bunny_holding_eggs_repaired_cm_binary.stl";
		this->mesh_scale = this->getParameter<double>("mesh_scale", 0.01);
		this->show_tool_path = this->getParameter<bool>("show_tour_lines", false);
		this->tour_input_dir = this->getParameter<std::string>("tour_input_dir", "/tmp/viewpoint_planner_output");
		this->output_dir = this->getParameter<std::string>("output_dir", "/tmp/object_gtsp_co_optimize_output");
		this->home_pose = this->getParameter<std::vector<double>>("initial_joints", std::vector<double>{0.0, -0.8745, 0.0, -2.356, 0.0, 1.571, 0.785});
		this->nominal_position = ToVector3(this->getParameter<std::vector<double>>("object_translation_world", {0.5, 0.0, 0.15}), Eigen::Vector3d(0.5, 0.0, 0.15));
		this->object_rotation = RotationFromRpyDeg(this->getParameter<std::vector<double>>("object_rotation_rpy_deg", {0.0, 0.0, 0.0}));
		this->start_position = Eigen::Vector3d(this->getParameter<double>("initial_x", 0.5), this->getParameter<double>("initial_y", 0.0), this->getParameter<double>("initial_z", 0.15));
		this->unreachable_time_penalty = this->getParameter<double>("unreachable_time_penalty_sec", 50.0);
		this->keep_alive = this->getParameter<bool>("keep_alive", false);  // keep republishing markers for RViz
		this->execute_on_robot = this->getParameter<bool>("execute_on_robot", false);  // needs move_group running
		this->execution_planning_time = this->getParameter<double>("execution_planning_time", 5.0);
		this->execution_planning_attempts = static_cast<int>(this->getParameter<int64_t>("execution_planning_attempts", 5));
	}

	// Drives the robot through the tour along the paths the search scored.
	void executeTour(const object_gtsp_co_optimize::TourSolution& solution, const std::vector<Eigen::Isometry3d>& viewpoints, const std::vector<Joints>& tour_poses, const MarkerArrayPublisher& marker_publisher)
	{
		const Eigen::Vector3d& object_position = solution.placement_ik.object_position;
		if (solution.num_failed_edges > 0)
		{
			RCLCPP_ERROR(this->get_logger(), "Not executing: %d edges of the tour have no path.", solution.num_failed_edges);
			return;
		}
		std::vector<moveit_msgs::msg::RobotTrajectory> edge_messages;
		for (const std::vector<Joints>& path : solution.edge_paths)
		{
			const robot_trajectory::RobotTrajectoryPtr trajectory = MakeTimedTrajectory(this->model, this->group_name, path);
			if (!trajectory)
			{
				RCLCPP_ERROR(this->get_logger(), "Not executing: edge %zu could not be timed.", edge_messages.size());
				return;
			}
			edge_messages.emplace_back();
			trajectory->getRobotTrajectoryMsg(edge_messages.back());
		}
		RCLCPP_WARN(this->get_logger(), "execute_on_robot: driving the robot against the object at abs (%.4f, %.4f, %.4f) m -- on a real robot only correct if the object is actually fixtured there.", object_position.x(), object_position.y(), object_position.z());
		const moveit::planning_interface::MoveGroupInterfacePtr move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(this->shared_from_this(), this->group_name);
		move_group->startStateMonitor();
		move_group->setPlanningTime(this->execution_planning_time);
		move_group->setNumPlanningAttempts(this->execution_planning_attempts);
		move_group->setMaxVelocityScalingFactor(1.0);
		move_group->setMaxAccelerationScalingFactor(1.0);
		// Home, the approach and the return are not tour edges: move_group plans them.
		if (!this->moveToPose(move_group, this->home_pose) || !this->moveToPose(move_group, tour_poses.front()))
		{
			RCLCPP_ERROR(this->get_logger(), "Not executing: could not reach the first tour pose.");
			return;
		}
		for (size_t edge_index = 0; edge_index < edge_messages.size(); ++edge_index)
		{
			const Eigen::Isometry3d target = scene_geometry::Translation(object_position) * viewpoints[static_cast<size_t>(solution.order[edge_index + 1])];
			marker_publisher->publish(BuildCurrentTargetMarkerArray(this->now(), scene_geometry::ToPoseMsg(target)));
			if (move_group->execute(edge_messages[edge_index]) != moveit::core::MoveItErrorCode::SUCCESS)
			{
				RCLCPP_ERROR(this->get_logger(), "Aborting execution: edge %zu failed to execute.", edge_index);
				return;
			}
		}
		if (!this->moveToPose(move_group, this->home_pose))
			RCLCPP_ERROR(this->get_logger(), "Failed to return to home after executing tour");
	}

	bool moveToPose(const moveit::planning_interface::MoveGroupInterfacePtr& move_group, const Joints& pose)
	{
		move_group->setStartStateToCurrentState();
		move_group->setJointValueTarget(pose);
		moveit::planning_interface::MoveGroupInterface::Plan plan;
		return static_cast<bool>(move_group->plan(plan)) && move_group->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
	}

	std::string group_name;
	std::string mesh_path;
	double mesh_scale = 0.01;
	bool show_tool_path = false;
	std::string tour_input_dir;
	std::string output_dir;
	Joints home_pose;
	Eigen::Vector3d nominal_position = Eigen::Vector3d::Zero();  // abs; the viewpoint files assume the object here
	Eigen::Matrix3d object_rotation = Eigen::Matrix3d::Identity();
	Eigen::Vector3d start_position = Eigen::Vector3d::Zero();  // abs
	double unreachable_time_penalty = 50.0;  // s per failed edge
	bool keep_alive = false;
	bool execute_on_robot = false;
	double execution_planning_time = 5.0;
	int execution_planning_attempts = 5;
	moveit::core::RobotModelConstPtr model;
	planning_scene_monitor::PlanningSceneMonitorPtr scene;
};

int main(int argc, char* argv[])
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<ObjectGtspCoOptimizeNode>();
	std::thread spin([node]() { rclcpp::spin(node); });
	node->run();
	rclcpp::shutdown();
	spin.join();
	return 0;
}
