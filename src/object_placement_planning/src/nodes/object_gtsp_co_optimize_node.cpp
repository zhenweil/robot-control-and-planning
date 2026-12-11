// Runs object_gtsp_co_optimize: reads parameters, runs the descent, plans the result and saves it.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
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

// Planned length or time per edge; negative if planning failed.
using EdgePlanner = std::function<std::vector<std::array<double, 4>>(const std::vector<Joints>& tour_poses, const Joints& start_pose, double planning_time, int planning_attempts)>;  // per edge: value (length or time), camera position deviation, camera orientation deviation, OMPL used

// Final check of the tour, measured only.
struct PlannedTour
{
	double length = 0.0;  // rad
	double time = 0.0;  // s, for reference
	int num_failed_edges = 0;
	std::vector<std::array<double, 4>> edges;  // per edge: joint length (rad), camera position deviation (m), camera orientation deviation (rad), 1 if OMPL planned it
};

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
		// With several candidate tours, the last seconds are kept for planning them with OMPL and picking the shortest real path.
		const int num_candidate_tours = static_cast<int>(this->getParameter<int64_t>("co_candidate_tours", 1));  // 1 = off
		const double candidate_cost_window = this->getParameter<double>("co_candidate_cost_window", 0.10);  // share above the cheapest estimated cost
		const double final_planning_reserve = num_candidate_tours > 1 ? this->getParameter<double>("co_final_planning_reserve_sec", 25.0) : 0.0;
		const double search_budget = settings.descent_limits.time_budget - final_planning_reserve;
		object_gtsp_co_optimize::Settings search_settings = settings;
		search_settings.descent_limits.time_budget = search_budget;
		object_gtsp_co_optimize::Optimizer optimizer(this->shared_from_this(), this->model, this->scene, this->group_name, viewpoints, this->object_rotation, this->home_pose, search_settings, progress_display);
		std::vector<object_gtsp_co_optimize::TourSolution> candidate_solutions;
		// The cheapest estimated tours that reach everything, at least 5 mm apart.
		const auto add_candidate = [&](const object_gtsp_co_optimize::TourSolution& candidate)
		{
			if (num_candidate_tours <= 1 || candidate.placement_ik.num_reached != num_viewpoints)
				return;
			bool is_known_spot = false;
			for (object_gtsp_co_optimize::TourSolution& known : candidate_solutions)
			{
				if ((known.placement_ik.object_position - candidate.placement_ik.object_position).norm() >= 0.005)
					continue;
				is_known_spot = true;
				if (candidate.total_cost < known.total_cost)
					known = candidate;
			}
			if (!is_known_spot)
				candidate_solutions.push_back(candidate);
			std::sort(candidate_solutions.begin(), candidate_solutions.end(), [](const object_gtsp_co_optimize::TourSolution& a, const object_gtsp_co_optimize::TourSolution& b) { return a.total_cost < b.total_cost; });
			if (static_cast<int>(candidate_solutions.size()) > num_candidate_tours)
				candidate_solutions.resize(static_cast<size_t>(num_candidate_tours));
		};
		object_gtsp_co_optimize::TourSolution solution = optimizer.runDescent(this->start_position);
		add_candidate(solution);
		// Optional: the descent again from the best spot with fresh IK, while it improves and time is left.
		const bool restart_from_best = this->getParameter<bool>("co_restart_from_best", false);
		while (restart_from_best && rclcpp::ok())
		{
			const double time_left = search_budget - get_elapsed_seconds();
			if (time_left < 1.0)
				break;
			object_gtsp_co_optimize::Settings restart_settings = settings;
			restart_settings.descent_limits.time_budget = time_left;
			object_gtsp_co_optimize::Optimizer restart_optimizer(this->shared_from_this(), this->model, this->scene, this->group_name, viewpoints, this->object_rotation, this->home_pose, restart_settings, progress_display);
			const object_gtsp_co_optimize::TourSolution restarted = restart_optimizer.runDescent(solution.placement_ik.object_position);
			const bool reaches_more = restarted.placement_ik.num_reached > solution.placement_ik.num_reached;
			const bool cheaper = restarted.placement_ik.num_reached == solution.placement_ik.num_reached && restarted.total_cost < solution.total_cost - 1e-9;
			RCLCPP_INFO(this->get_logger(), "restart from best: reached %d vs %d, cost %.2f vs %.2f, %d vs %d reconfigurations (%.1f s)%s", restarted.placement_ik.num_reached, solution.placement_ik.num_reached, restarted.total_cost, solution.total_cost, restarted.num_reconfigurations, solution.num_reconfigurations, get_elapsed_seconds(), reaches_more || cheaper ? "  <-- kept" : "");
			add_candidate(restarted);
			if (!reaches_more && !cheaper)
				break;
			solution = restarted;
		}
		// Optional: descents from random spots near the best one while time is left, as SGD's restarts.
		const double random_restart_radius = this->getParameter<double>("co_random_restart_radius", 0.0);  // m per axis; 0 = off
		std::mt19937 restart_rng(static_cast<unsigned int>(settings.ik_settings.random_ik_seed));
		std::uniform_real_distribution<double> restart_offset(-random_restart_radius, random_restart_radius);
		while (random_restart_radius > 0.0 && rclcpp::ok())
		{
			const double time_left = search_budget - get_elapsed_seconds();
			if (time_left < 1.0)
				break;
			// Capped to the search box, so the logged spot is where the descent really starts.
			const Eigen::Vector3d restart_spot = Eigen::Vector3d(solution.placement_ik.object_position + Eigen::Vector3d(restart_offset(restart_rng), restart_offset(restart_rng), restart_offset(restart_rng))).cwiseMax(settings.descent_limits.search_box_lower_bound).cwiseMin(settings.descent_limits.search_box_upper_bound);
			object_gtsp_co_optimize::Settings restart_settings = settings;
			restart_settings.descent_limits.time_budget = time_left;
			object_gtsp_co_optimize::Optimizer restart_optimizer(this->shared_from_this(), this->model, this->scene, this->group_name, viewpoints, this->object_rotation, this->home_pose, restart_settings, progress_display);
			const object_gtsp_co_optimize::TourSolution restarted = restart_optimizer.runDescent(restart_spot);
			const bool reaches_more = restarted.placement_ik.num_reached > solution.placement_ik.num_reached;
			const bool cheaper = restarted.placement_ik.num_reached == solution.placement_ik.num_reached && restarted.total_cost < solution.total_cost - 1e-9;
			RCLCPP_INFO(this->get_logger(), "random restart from abs (%.4f, %.4f, %.4f): reached %d vs %d, cost %.2f vs %.2f, %d vs %d reconfigurations (%.1f s)%s", restart_spot.x(), restart_spot.y(), restart_spot.z(), restarted.placement_ik.num_reached, solution.placement_ik.num_reached, restarted.total_cost, solution.total_cost, restarted.num_reconfigurations, solution.num_reconfigurations, get_elapsed_seconds(), reaches_more || cheaper ? "  <-- kept" : "");
			add_candidate(restarted);
			if (reaches_more || cheaper)
				solution = restarted;
		}
		const double search_seconds = get_elapsed_seconds();
		// The estimated cost is not the real path: plan the cheapest few with OMPL and keep the shortest planned path.
		if (candidate_solutions.size() > 1)
		{
			double shortest_planned_length = std::numeric_limits<double>::infinity();
			for (const object_gtsp_co_optimize::TourSolution& candidate : candidate_solutions)
			{
				if (candidate.total_cost > candidate_solutions.front().total_cost * (1.0 + candidate_cost_window))
					continue;
				scene_geometry::MoveObject(this->scene, scene_geometry::MakeIsometry(candidate.placement_ik.object_position, this->object_rotation));
				const PlannedTour candidate_plan = this->planTour(optimizer.getPosesInTourOrder(candidate.placement_ik, candidate.order), optimizer.getCountedJoints(), optimizer.getEdgeWeights(), /*with_times=*/false);
				RCLCPP_INFO(this->get_logger(), "candidate tour at abs (%.4f, %.4f, %.4f): estimated cost %.2f, planned length %.1f deg, %d failed edges", candidate.placement_ik.object_position.x(), candidate.placement_ik.object_position.y(), candidate.placement_ik.object_position.z(), candidate.total_cost, candidate_plan.length * degrees_per_radian, candidate_plan.num_failed_edges);
				if (candidate_plan.length >= shortest_planned_length)
					continue;
				shortest_planned_length = candidate_plan.length;
				solution = candidate;
			}
		}
		const bool all_reached = solution.placement_ik.num_reached == num_viewpoints;
		const Eigen::Vector3d& object_position = solution.placement_ik.object_position;

		const std::vector<Joints> tour_poses = optimizer.getPosesInTourOrder(solution.placement_ik, solution.order);
		scene_geometry::MoveObject(this->scene, scene_geometry::MakeIsometry(object_position, this->object_rotation));
		// A tour that misses viewpoints is a failure: skip the slow OMPL planning.
		PlannedTour planned_tour;
		if (all_reached)
			planned_tour = this->planTour(tour_poses, optimizer.getCountedJoints(), optimizer.getEdgeWeights());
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
		const std::vector<std::array<double, 4>>& edge_details = planned_tour.edges;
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
			RCLCPP_INFO(this->get_logger(), "Camera deviation from the straight line on the run path: %d of %d edges planned by OMPL; position largest %.1f cm, mean %.1f cm; orientation largest %.1f deg, mean %.1f deg", num_ompl_edges, num_measured_edges, largest_position_deviation * 100.0, num_measured_edges > 0 ? total_position_deviation / num_measured_edges * 100.0 : 0.0, largest_orientation_deviation * degrees_per_radian, num_measured_edges > 0 ? total_orientation_deviation / num_measured_edges * degrees_per_radian : 0.0);
		}
		if (!reconfiguration_edge_flags.empty() && reconfiguration_edge_flags.front() >= 0)
			for (size_t edge_index = 0; edge_index < reconfiguration_edge_flags.size() && edge_index < edge_details.size(); ++edge_index)
				if (reconfiguration_edge_flags[edge_index] == 1)
					RCLCPP_INFO(this->get_logger(), "Reconfiguration edge %zu (MoveIt): camera %.1f cm off the straight line on the run path, %.0f deg, path %.1f rad, %s", edge_index, edge_details[edge_index][1] * 100.0, edge_details[edge_index][2] * degrees_per_radian, edge_details[edge_index][0], edge_details[edge_index][3] > 0.5 ? "planned by OMPL" : "simple joint move");
		if (all_reached)
			RCLCPP_INFO(this->get_logger(), "Done. Object abs (%.4f, %.4f, %.4f) m -- reaches all %d poses, planned length %.1f deg (%d failed edges), %d reconfigurations, smallest joint margin %.2f deg beyond the hard limit; planned time %.2f s for reference (%.1f s).", object_position.x(), object_position.y(), object_position.z(), num_viewpoints, planned_tour.length * degrees_per_radian, planned_tour.num_failed_edges, solution.num_reconfigurations, smallest_margin * degrees_per_radian, planned_tour.time, seconds);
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
		result_json["planned_travel_deg"] = all_reached ? planned_tour.length * degrees_per_radian : -1.0;
		result_json["planned_time"] = all_reached ? planned_tour.time : -1.0;  // s
		result_json["straight_tour_cost_deg"] = solution.tour_length * degrees_per_radian;
		result_json["failed_edges"] = planned_tour.num_failed_edges;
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
		this->planning_time = this->getParameter<double>("real_cost_planning_time", 0.5);
		this->planning_attempts = static_cast<int>(this->getParameter<int64_t>("real_cost_attempts", 3));
		this->retry_planning_time = this->getParameter<double>("co_retry_planning_time", 5.0);
		this->retry_planning_attempts = static_cast<int>(this->getParameter<int64_t>("co_retry_attempts", 1));
		this->unreachable_length_penalty = this->getParameter<double>("unreachable_length_penalty_deg", 2864.789) * M_PI / 180.0;
		this->unreachable_time_penalty = this->getParameter<double>("unreachable_time_penalty_sec", 50.0);
		this->keep_alive = this->getParameter<bool>("keep_alive", false);  // keep republishing markers for RViz
		this->execute_on_robot = this->getParameter<bool>("execute_on_robot", false);  // needs move_group running
		this->execution_planning_time = this->getParameter<double>("execution_planning_time", 5.0);
		this->execution_planning_attempts = static_cast<int>(this->getParameter<int64_t>("execution_planning_attempts", 5));
	}

	// Plans every edge; a failed edge is retried once with the longer retry budget, as the SGD baseline does.
	std::vector<std::array<double, 4>> planEdgesWithRetry(const Joints& first_pose, const std::vector<Joints>& later_poses, const EdgePlanner& plan_edges)
	{
		std::vector<std::array<double, 4>> edge_rows = plan_edges(later_poses, first_pose, this->planning_time, this->planning_attempts);
		for (size_t edge_index = 0; edge_index < later_poses.size() && edge_index < edge_rows.size(); ++edge_index)
		{
			if (edge_rows[edge_index][0] >= 0.0)
				continue;
			const Joints& start_pose = edge_index == 0 ? first_pose : later_poses[edge_index - 1];
			const std::vector<std::array<double, 4>> retry = plan_edges({later_poses[edge_index]}, start_pose, this->retry_planning_time, this->retry_planning_attempts);
			if (!retry.empty())
				edge_rows[edge_index] = retry[0];
		}
		return edge_rows;
	}

	// TODO: also count reconfigurations on the planned OMPL path (large joint swings).
	// Planned length and time of the tour; a failed edge is penalized.
	PlannedTour planTour(const std::vector<Joints>& tour_poses, const std::vector<int>& counted_joints, const joint_travel::EdgeWeights& edge_weights, bool with_times = true)
	{
		const rclcpp::Node::SharedPtr node = this->shared_from_this();
		const EdgePlanner plan_lengths = [&](const std::vector<Joints>& poses, const Joints& start_pose, double time, int attempts) { return PlanTourEdgesWithCameraDeviation(node, this->model, this->scene, poses, start_pose, this->group_name, "tool0", time, attempts, /*count_last_joint=*/false); };
		const EdgePlanner plan_times = [&](const std::vector<Joints>& poses, const Joints& start_pose, double time, int attempts)
		{
			std::vector<std::array<double, 4>> time_rows;
			for (double edge_time : PlanTourEdgeTimes(node, this->model, this->scene, poses, start_pose, this->group_name, time, attempts))
				time_rows.push_back({edge_time, -1.0, -1.0, 0.0});
			return time_rows;
		};
		PlannedTour planned_tour;
		if (tour_poses.empty())
			return planned_tour;
		// The planned path starts at the first viewpoint; the move from home is not part of it.
		const Joints& first_pose = tour_poses.front();
		const std::vector<Joints> later_poses(tour_poses.begin() + 1, tour_poses.end());
		const std::vector<std::array<double, 4>> edge_lengths = this->planEdgesWithRetry(first_pose, later_poses, plan_lengths);
		const std::vector<std::array<double, 4>> edge_times = with_times ? this->planEdgesWithRetry(first_pose, later_poses, plan_times) : std::vector<std::array<double, 4>>();
		planned_tour.edges = edge_lengths;
		for (size_t edge_index = 0; edge_index < later_poses.size(); ++edge_index)
		{
			const Joints& start_pose = edge_index == 0 ? first_pose : later_poses[edge_index - 1];
			const bool length_planned = edge_index < edge_lengths.size() && edge_lengths[edge_index][0] >= 0.0;
			planned_tour.num_failed_edges += length_planned ? 0 : 1;
			planned_tour.length += length_planned ? edge_lengths[edge_index][0] : joint_travel::JointDistance(start_pose, later_poses[edge_index], counted_joints) + this->unreachable_length_penalty;
			const bool time_planned = edge_index < edge_times.size() && edge_times[edge_index][0] >= 0.0;
			planned_tour.time += time_planned ? edge_times[edge_index][0] : joint_travel::StraightMoveTime(start_pose, later_poses[edge_index], edge_weights.max_velocity, edge_weights.max_acceleration) + this->unreachable_time_penalty;
		}
		return planned_tour;
	}

	// Drives the robot through the tour along the unwrapped poses.
	void executeTour(const object_gtsp_co_optimize::TourSolution& solution, const std::vector<Eigen::Isometry3d>& viewpoints, const std::vector<Joints>& tour_poses, const MarkerArrayPublisher& marker_publisher)
	{
		const Eigen::Vector3d& object_position = solution.placement_ik.object_position;
		RCLCPP_WARN(this->get_logger(), "execute_on_robot: driving the robot against the object at abs (%.4f, %.4f, %.4f) m -- on a real robot only correct if the object is actually fixtured there.", object_position.x(), object_position.y(), object_position.z());
		const moveit::planning_interface::MoveGroupInterfacePtr move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(this->shared_from_this(), this->group_name);
		move_group->startStateMonitor();
		move_group->setPlanningTime(this->execution_planning_time);
		move_group->setNumPlanningAttempts(this->execution_planning_attempts);
		move_group->setMaxVelocityScalingFactor(1.0);
		move_group->setMaxAccelerationScalingFactor(1.0);
		move_group->setEndEffectorLink("tool0");
		std::vector<ViewpointCandidate> tour_viewpoints(tour_poses.size());
		std::vector<const ViewpointCandidate*> selected_viewpoints;
		for (size_t tour_position = 0; tour_position < tour_poses.size(); ++tour_position)
		{
			tour_viewpoints[tour_position].tcp_pose = scene_geometry::ToPoseMsg(scene_geometry::Translation(object_position) * viewpoints[static_cast<size_t>(solution.order[tour_position])]);
			tour_viewpoints[tour_position].joint_solution = tour_poses[tour_position];
			tour_viewpoints[tour_position].reachable = true;
			selected_viewpoints.push_back(&tour_viewpoints[tour_position]);
		}
		ExecuteTourOnRobot(this->shared_from_this(), this->model, this->scene, move_group, marker_publisher, selected_viewpoints, this->home_pose, this->group_name, this->execution_planning_time, this->execution_planning_attempts);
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
	double planning_time = 0.5;  // s per OMPL attempt
	int planning_attempts = 3;
	double retry_planning_time = 5.0;  // s per OMPL attempt on an edge that failed the first pass
	int retry_planning_attempts = 1;
	double unreachable_length_penalty = 50.0;  // rad per failed edge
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
