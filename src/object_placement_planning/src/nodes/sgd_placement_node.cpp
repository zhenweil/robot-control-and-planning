// SGD baseline (Mayer and Althoff, "Smart placement, faster robots", 2026, Sec. 2.4), position only: Adam steps along
// the averaged closest-IK gap gradients; restarts near the best position so far (not anywhere, as in the paper) until
// the time budget runs out.

#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <random>
#include <vector>
#include <fstream>
#include <algorithm>
#include <filesystem>
#include <json/json.h>
#include <Eigen/Geometry>
#include <random_numbers/random_numbers.h>

#include <rclcpp/rclcpp.hpp>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>

#include "object_placement_planning/closest_ik.hpp"
#include "object_placement_planning/viewpoint_io.hpp"
#include "object_placement_planning/joint_travel.hpp"
#include "object_placement_planning/scene_geometry.hpp"
#include "object_placement_planning/real_cost_planning.hpp"
#include "object_placement_planning/object_gtsp_co_optimizer.hpp"
#include "object_placement_planning/object_gtsp_co_optimize_setup.hpp"

namespace
{

using Joints = std::vector<double>;
using EdgeDetails = std::vector<std::array<double, 4>>;  // per edge: joint length (rad), camera position deviation (m), camera orientation deviation (rad), 1 if OMPL planned it

// Closest IK of every viewpoint at one object position.
struct StepResult
{
	std::vector<closest_ik::Result> closest;  // per viewpoint
	int num_exact = 0;
	double mean_position_gap = 0.0;	// m, over all viewpoints (0 for exact ones)
};

// The goal moves with the object, so d|goal - tool|/d(position) = (goal - tool) / |goal - tool|; averaged as in the paper.
Eigen::Vector3d ComputeGapGradient(const StepResult& step)
{
	Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
	for (const closest_ik::Result& result : step.closest)
	{
		if (!result.found || result.exact)
			continue;
		const Eigen::Vector3d position_error = result.pose_error.head<3>();
		if (position_error.norm() > 1e-9)
			gradient += position_error.normalized();
	}
	return gradient / static_cast<double>(step.closest.size());
}

// Total joint length (rad) of the measured edges; a failed edge counts the failed cost. -1 with no edges.
double SumPlannedLength(const EdgeDetails& edge_details, double failed_edge_cost)
{
	if (edge_details.empty())
		return -1.0;
	double planned_length = 0.0;
	for (const std::array<double, 4>& edge : edge_details)
		planned_length += edge[0] < 0.0 ? failed_edge_cost : edge[0];
	return planned_length;
}

Json::Value ConvertToJson(const Joints& pose)
{
	Json::Value pose_json(Json::arrayValue);
	for (double value : pose)
		pose_json.append(value);
	return pose_json;
}

Json::Value ConvertToJson(const std::vector<Joints>& poses)
{
	Json::Value poses_json(Json::arrayValue);
	for (const Joints& pose : poses)
		poses_json.append(ConvertToJson(pose));
	return poses_json;
}

Json::Value ConvertToJson(const std::vector<std::vector<Joints>>& paths)
{
	Json::Value paths_json(Json::arrayValue);
	for (const std::vector<Joints>& path : paths)
		paths_json.append(ConvertToJson(path));
	return paths_json;
}

// How far the camera strays from the straight line between consecutive viewpoints on the planned edges.
void LogCameraDeviation(const rclcpp::Logger& logger, const EdgeDetails& edge_details)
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
	const double mean_position_deviation = num_measured_edges > 0 ? total_position_deviation / num_measured_edges : 0.0;
	const double mean_orientation_deviation = num_measured_edges > 0 ? total_orientation_deviation / num_measured_edges : 0.0;
	RCLCPP_INFO(logger, "Camera deviation from the straight line on the run path: %d of %d edges planned by OMPL; position largest %.1f cm, mean %.1f cm; orientation largest %.1f deg, mean %.1f deg", num_ompl_edges, num_measured_edges, largest_position_deviation * 100.0, mean_position_deviation * 100.0, largest_orientation_deviation * 180.0 / M_PI, mean_orientation_deviation * 180.0 / M_PI);
}

}  // namespace

class SgdPlacementNode : public rclcpp::Node
{
public:
	SgdPlacementNode()
		: Node("sgd_placement", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
	{
	}

	void run()
	{
		this->readParameters();
		this->loadProblem();
		this->searchPlacement();
		const double search_seconds = (this->steady_clock.now() - this->start_time).seconds();
		this->finishKeptTour();
		this->writeResult(search_seconds);
	}

private:
	void readParameters()
	{
		this->group_name = object_gtsp_co_optimize::GetParameter<std::string>(*this, "group_name", "panda_arm");
		this->mesh_path = object_gtsp_co_optimize::GetParameter<std::string>(*this, "mesh_path", "");
		this->mesh_scale = object_gtsp_co_optimize::GetParameter<double>(*this, "mesh_scale", 0.01);
		this->tour_input_dir = object_gtsp_co_optimize::GetParameter<std::string>(*this, "tour_input_dir", "/tmp/viewpoint_planner_output");
		this->output_dir = object_gtsp_co_optimize::GetParameter<std::string>(*this, "output_dir", "/tmp/sgd_placement_output");
		this->home_pose = object_gtsp_co_optimize::GetParameter<std::vector<double>>(*this, "initial_joints", {0.0, -0.8745, 0.0, -2.356, 0.0, 1.571, 0.785});
		this->nominal_position = ToVector3(object_gtsp_co_optimize::GetParameter<std::vector<double>>(*this, "object_translation_world", {0.5, 0.0, 0.15}), Eigen::Vector3d(0.5, 0.0, 0.15));
		this->object_rotation = RotationFromRpyDeg(object_gtsp_co_optimize::GetParameter<std::vector<double>>(*this, "object_rotation_rpy_deg", {0.0, 0.0, 0.0}));
		this->start_position = Eigen::Vector3d(object_gtsp_co_optimize::GetParameter<double>(*this, "initial_x", 0.5), object_gtsp_co_optimize::GetParameter<double>(*this, "initial_y", 0.0), object_gtsp_co_optimize::GetParameter<double>(*this, "initial_z", 0.15));
		// Adam (Kingma and Ba, 2015) on the object position; the paper tunes these with Optuna, values not published.
		this->time_budget = object_gtsp_co_optimize::GetParameter<double>(*this, "sgd_time_budget_sec", 300.0);
		this->max_steps_per_descent = static_cast<int>(object_gtsp_co_optimize::GetParameter<int64_t>(*this, "sgd_max_steps", 50));
		this->max_stalled_steps = static_cast<int>(object_gtsp_co_optimize::GetParameter<int64_t>(*this, "sgd_max_stalled_steps", 10));	// standstill before restarting; 0 = off
		this->num_random_ik_attempts = static_cast<int>(object_gtsp_co_optimize::GetParameter<int64_t>(*this, "sgd_ik_attempts", 10));	// random start poses after the seed fails
		this->learning_rate = object_gtsp_co_optimize::GetParameter<double>(*this, "sgd_learning_rate", 0.02);	// m
		this->first_moment_decay = object_gtsp_co_optimize::GetParameter<double>(*this, "sgd_beta1", 0.9);
		this->second_moment_decay = object_gtsp_co_optimize::GetParameter<double>(*this, "sgd_beta2", 0.999);
		this->restart_radius = object_gtsp_co_optimize::GetParameter<double>(*this, "sgd_restart_radius", 0.1);	// m per axis around the best position
		this->refine_time_budget = object_gtsp_co_optimize::GetParameter<double>(*this, "baseline_refine_time_budget_sec", 60.0);	// s per refinement
		// false: as published, stop at the first all-reached spot; its refined tour plans or the run fails.
		this->keep_searching = object_gtsp_co_optimize::GetParameter<bool>(*this, "sgd_keep_searching", true);
		this->deviation_threshold = object_gtsp_co_optimize::GetParameter<double>(*this, "reconfiguration_deviation_threshold_m", 0.02);	// m off the straight line that counts as a reconfiguration
		// The same search box, seed and closest IK as object_gtsp_co_optimize, so the comparison is between the methods only.
		this->settings = object_gtsp_co_optimize::ReadSettings(*this);
		this->settings.method_switches.freeze_object = true;  // the optimizer only refines the tour here
	}

	void loadProblem()
	{
		this->viewpoints = LoadTourTcpPoses(this->tour_input_dir);
		for (Eigen::Isometry3d& viewpoint : this->viewpoints)
			viewpoint.translation() -= this->nominal_position;	// relative to the object position
		this->num_viewpoints = static_cast<int>(this->viewpoints.size());
		const Eigen::Vector3d& lower_bound = this->settings.descent_limits.search_box_lower_bound;
		const Eigen::Vector3d& upper_bound = this->settings.descent_limits.search_box_upper_bound;
		RCLCPP_INFO(this->get_logger(), "Loaded %d tour poses; SGD in box (%.2f..%.2f, %.2f..%.2f, %.2f..%.2f) m, budget %.0f s, %d steps per restart, learning rate %.3f m", this->num_viewpoints, lower_bound.x(), upper_bound.x(), lower_bound.y(), upper_bound.y(), lower_bound.z(), upper_bound.z(), this->time_budget, this->max_steps_per_descent, this->learning_rate);
		this->loader = std::make_unique<robot_model_loader::RobotModelLoader>(this->shared_from_this(), "robot_description");
		this->model = this->loader->getModel();
		this->scene = BuildLocalCollisionScene(this->shared_from_this(), this->mesh_path, this->mesh_scale, this->nominal_position, this->object_rotation);
		object_gtsp_co_optimize::AddMountingSurface(this->scene);
		object_gtsp_co_optimize::AddTurntable(this->scene, this->mesh_path, this->mesh_scale);
	}

	// Exact IK from the seed, then from random poses; if none is exact, the closest pose from the seed.
	closest_ik::Result solveSingleViewpointIk(moveit::core::RobotState& state, random_numbers::RandomNumberGenerator& random_generator, const Eigen::Isometry3d& target, const Joints& seed) const
	{
		const moveit::core::JointModelGroup* group = this->model->getJointModelGroup(this->group_name);
		const moveit::core::LinkModel* tool = this->model->getLinkModel("tool0");
		const closest_ik::SolveSettings& exact_settings = this->settings.ik_settings.exact_solve_settings;
		closest_ik::Result result = closest_ik::Solve(this->scene, state, group, tool, target, seed, exact_settings);
		for (int attempt = 0; attempt < this->num_random_ik_attempts && !result.exact; ++attempt)
		{
			Joints random_start;
			state.setToRandomPositions(group, random_generator);
			state.copyJointGroupPositions(group, random_start);
			result = closest_ik::Solve(this->scene, state, group, tool, target, random_start, exact_settings);
		}
		if (result.exact)
			return result;
		return closest_ik::Solve(this->scene, state, group, tool, target, seed, this->settings.ik_settings.closest_solve_settings);
	}

	// IK of every viewpoint with the object at `position`, in parallel.
	StepResult solveViewpointIk(const Eigen::Vector3d& position, const std::vector<Joints>& seeds, int random_seed) const
	{
		scene_geometry::MoveObject(this->scene, scene_geometry::MakeIsometry(position, this->object_rotation));
		StepResult step;
		step.closest.resize(this->viewpoints.size());
		const unsigned int num_threads = std::max(1u, std::min(std::thread::hardware_concurrency(), static_cast<unsigned int>(this->viewpoints.size())));
		std::vector<std::thread> threads;
		for (unsigned int thread_index = 0; thread_index < num_threads; ++thread_index)
			threads.emplace_back([&, thread_index]()
			{
				moveit::core::RobotState thread_state(this->model);
				thread_state.setToDefaultValues();
				random_numbers::RandomNumberGenerator thread_rng(static_cast<uint32_t>(random_seed + static_cast<int>(thread_index)));
				for (size_t viewpoint_index = thread_index; viewpoint_index < this->viewpoints.size(); viewpoint_index += num_threads)
					step.closest[viewpoint_index] = this->solveSingleViewpointIk(thread_state, thread_rng, scene_geometry::Translation(position) * this->viewpoints[viewpoint_index], seeds[viewpoint_index]);
			});
		for (std::thread& thread : threads)
			thread.join();
		for (const closest_ik::Result& result : step.closest)
		{
			step.num_exact += result.exact ? 1 : 0;
			step.mean_position_gap += result.exact ? 0.0 : (result.found ? result.pose_error.head<3>().norm() : this->settings.ik_settings.closest_solve_settings.margin + 1.0);
		}
		step.mean_position_gap /= static_cast<double>(this->viewpoints.size());
		return step;
	}

	// Refines the tour with the object fixed at `position`, IK starting from SGD's poses; also remembers the tour with the fewest reconfigurations.
	object_gtsp_co_optimize::TourSolution refineTour(const Eigen::Vector3d& position, const StepResult& step)
	{
		std::vector<Joints> start_poses;
		for (const closest_ik::Result& result : step.closest)
			start_poses.push_back(result.q);
		object_gtsp_co_optimize::Settings refine_settings = this->settings;
		refine_settings.descent_limits.time_budget = std::min(this->refine_time_budget, std::max(1.0, this->time_budget - (this->steady_clock.now() - this->start_time).seconds()));
		object_gtsp_co_optimize::Optimizer refiner(this->shared_from_this(), this->model, this->scene, this->group_name, this->viewpoints, this->object_rotation, this->home_pose, refine_settings, object_gtsp_co_optimize::ProgressDisplay{this->mesh_path, this->mesh_scale, false, nullptr});
		const object_gtsp_co_optimize::TourSolution solution = refiner.runDescent(position, start_poses);
		if (object_gtsp_co_optimize::HasFewerReconfigurations(refiner.getFewestReconfigurationsSolution(), this->fewest_solution))
			this->fewest_solution = refiner.getFewestReconfigurationsSolution();
		return solution;
	}

	// Measured on the paths the refinement scored; empty unless every viewpoint is reached.
	EdgeDetails measureTourEdges(const object_gtsp_co_optimize::TourSolution& solution) const
	{
		if (solution.placement_ik.num_reached < this->num_viewpoints)
			return {};
		return MeasureTourEdgePaths(this->model, this->group_name, "tool0", solution.edge_paths, solution.edge_used_ompl, /*count_last_joint=*/false);
	}

	// Refines an all-reached spot and keeps its tour if it plans and is the cheapest so far.
	void refineAndKeepTour(const Eigen::Vector3d& position, const StepResult& step, int step_index)
	{
		const object_gtsp_co_optimize::TourSolution solution = this->refineTour(position, step);
		const int num_failed_edges = solution.placement_ik.num_reached < this->num_viewpoints ? this->num_viewpoints : solution.num_failed_edges;
		if (num_failed_edges > 0)
		{
			RCLCPP_INFO(this->get_logger(), "restart %d step %d: all reached but %d tour edges fail to plan after refinement; restarting", this->num_restarts + 1, step_index, num_failed_edges);
			if (!this->has_unplannable_spot)
			{
				this->has_unplannable_spot = true;
				this->unplannable_step = step;
				this->unplannable_position = position;
			}
			return;
		}
		const bool is_cheapest = !this->has_plannable_tour || solution.total_cost < this->kept_solution.total_cost;
		if (is_cheapest)
		{
			this->has_plannable_tour = true;
			this->kept_solution = solution;
			this->best_step = step;
			this->best_position = position;
		}
		const double planned_length = SumPlannedLength(this->measureTourEdges(solution), this->settings.tour_settings.failed_edge_cost);
		RCLCPP_INFO(this->get_logger(), "restart %d step %d: refined tour plans, cost %.2f, planned length %.1f deg, %d reconfigurations (best cost %.2f)%s; restarting", this->num_restarts + 1, step_index, solution.total_cost, planned_length * 180.0 / M_PI, solution.num_reconfigurations, this->kept_solution.total_cost, is_cheapest ? "  <-- kept" : "");
	}

	// One Adam descent; ends when all are reached, the object stands still, or the steps or time run out.
	void descendFrom(Eigen::Vector3d position)
	{
		const double adam_epsilon = 1e-8;
		std::vector<Joints> seeds(this->viewpoints.size(), this->home_pose);
		Eigen::Vector3d first_moment = Eigen::Vector3d::Zero(), second_moment = Eigen::Vector3d::Zero();
		int num_stalled_steps = 0;
		int most_exact_while_stalled = 0;
		for (int step_index = 1; step_index <= this->max_steps_per_descent && rclcpp::ok() && (this->steady_clock.now() - this->start_time).seconds() < this->time_budget; ++step_index)
		{
			++this->num_steps;
			const StepResult step = this->solveViewpointIk(position, seeds, this->random_seed * 100003 + this->num_steps * 101);
			RCLCPP_INFO(this->get_logger(), "restart %d step %d: abs (%.4f, %.4f, %.4f) m  exact IK %d/%d  mean gap %.4f m", this->num_restarts + 1, step_index, position.x(), position.y(), position.z(), step.num_exact, this->num_viewpoints, step.mean_position_gap);
			if (step.num_exact > this->best_step.num_exact || (step.num_exact == this->best_step.num_exact && step.mean_position_gap < this->best_step.mean_position_gap))
			{
				this->best_step = step;
				this->best_position = position;
			}
			if (step.num_exact == this->num_viewpoints)
			{
				this->refineAndKeepTour(position, step, step_index);
				this->stop_search = !this->keep_searching;
				return;
			}
			for (size_t viewpoint_index = 0; viewpoint_index < this->viewpoints.size(); ++viewpoint_index)
				if (step.closest[viewpoint_index].found)
					seeds[viewpoint_index] = step.closest[viewpoint_index].q;
			const Eigen::Vector3d gradient = ComputeGapGradient(step);
			first_moment = this->first_moment_decay * first_moment + (1.0 - this->first_moment_decay) * gradient;
			second_moment = this->second_moment_decay * second_moment + (1.0 - this->second_moment_decay) * gradient.cwiseProduct(gradient);
			const Eigen::Vector3d first_unbiased = first_moment / (1.0 - std::pow(this->first_moment_decay, step_index));
			const Eigen::Vector3d second_unbiased = second_moment / (1.0 - std::pow(this->second_moment_decay, step_index));
			const Eigen::Vector3d previous_position = position;
			position -= this->learning_rate * first_unbiased.cwiseQuotient((second_unbiased.array().sqrt() + adam_epsilon).matrix());
			position = position.cwiseMax(this->settings.descent_limits.search_box_lower_bound).cwiseMin(this->settings.descent_limits.search_box_upper_bound);
			// Retries at one spot can still reach more, so wait before restarting.
			const bool is_stalled = (position - previous_position).norm() < 1e-6 && step.num_exact <= most_exact_while_stalled;
			num_stalled_steps = is_stalled ? num_stalled_steps + 1 : 0;
			most_exact_while_stalled = is_stalled ? most_exact_while_stalled : step.num_exact;
			if (this->max_stalled_steps > 0 && num_stalled_steps >= this->max_stalled_steps)
				return;
		}
	}

	void searchPlacement()
	{
		this->random_seed = this->settings.ik_settings.random_ik_seed;
		std::mt19937 rng(static_cast<unsigned int>(this->random_seed));
		std::uniform_real_distribution<double> restart_offset(-this->restart_radius, this->restart_radius);
		this->start_time = this->steady_clock.now();
		this->best_position = this->start_position.cwiseMax(this->settings.descent_limits.search_box_lower_bound).cwiseMin(this->settings.descent_limits.search_box_upper_bound);
		this->best_step.num_exact = -1;
		while (!this->stop_search && rclcpp::ok() && (this->steady_clock.now() - this->start_time).seconds() < this->time_budget)
		{
			// The first descent starts at the given start, later ones at a random offset from the best position.
			Eigen::Vector3d position = this->best_position;
			if (this->num_restarts > 0)
				position = (this->best_position + Eigen::Vector3d(restart_offset(rng), restart_offset(rng), restart_offset(rng))).cwiseMax(this->settings.descent_limits.search_box_lower_bound).cwiseMin(this->settings.descent_limits.search_box_upper_bound);
			this->descendFrom(position);
			++this->num_restarts;
		}
	}

	// Logs the causes on a plannable tour; with none, refines the first all-reached spot so there is a tour to report.
	void finishKeptTour()
	{
		if (this->has_plannable_tour)
		{
			object_gtsp_co_optimize::Optimizer cause_checker(this->shared_from_this(), this->model, this->scene, this->group_name, this->viewpoints, this->object_rotation, this->home_pose, this->settings, object_gtsp_co_optimize::ProgressDisplay{this->mesh_path, this->mesh_scale, false, nullptr});
			cause_checker.logReconfigurationCauses(this->kept_solution);
			cause_checker.logDetourCauses(this->kept_solution);
		}
		else if (this->has_unplannable_spot)
		{
			RCLCPP_WARN(this->get_logger(), "No all-reached spot with a plannable tour within the budget; using the first all-reached one at abs (%.4f, %.4f, %.4f)", this->unplannable_position.x(), this->unplannable_position.y(), this->unplannable_position.z());
			this->best_step = this->unplannable_step;
			this->best_position = this->unplannable_position;
			this->kept_solution = this->refineTour(this->best_position, this->best_step);
		}
	}

	// Joint poses of a solution in tour order; empty unless every viewpoint is reached.
	std::vector<Joints> getTourPoses(const object_gtsp_co_optimize::TourSolution& solution) const
	{
		if (solution.placement_ik.num_reached < this->num_viewpoints)
			return {};
		return object_gtsp_co_optimize::Optimizer::getPosesInTourOrder(solution.placement_ik, solution.order);
	}

	// Independent count on the kept tour: MoveIt Cartesian paths along each edge, after the timed search.
	std::vector<int> findCartesianReconfigurationEdges(const std::vector<Joints>& tour_poses)
	{
		scene_geometry::MoveObject(this->scene, scene_geometry::MakeIsometry(this->best_position, this->object_rotation));
		const object_gtsp_co_optimize::TourSettings& tour_settings = this->settings.tour_settings;
		return FindStraightLineReconfigurationEdges(this->model, this->scene, this->group_name, "tool0", tour_poses, tour_settings.reconfiguration_check_camera_move_per_step, tour_settings.reconfiguration_check_camera_turn_per_step_deg * M_PI / 180.0, tour_settings.path_check_max_joint_jump_deg * M_PI / 180.0);
	}

	Json::Value describeFewestReconfigurationsTour()
	{
		const double planned_length = SumPlannedLength(this->measureTourEdges(this->fewest_solution), this->settings.tour_settings.failed_edge_cost);  // rad
		Json::Value fewest_json;
		fewest_json["reconfigurations"] = this->fewest_solution.num_reconfigurations;
		fewest_json["planned_travel_deg"] = planned_length * 180.0 / M_PI;
		fewest_json["failed_edges"] = this->fewest_solution.num_failed_edges;
		fewest_json["x"] = this->fewest_solution.placement_ik.object_position.x();
		fewest_json["y"] = this->fewest_solution.placement_ik.object_position.y();
		fewest_json["z"] = this->fewest_solution.placement_ik.object_position.z();
		for (int viewpoint_index : this->fewest_solution.order)
			fewest_json["tour_order"].append(viewpoint_index);
		fewest_json["joint_solutions"] = ConvertToJson(this->getTourPoses(this->fewest_solution));
		fewest_json["edge_paths"] = ConvertToJson(this->fewest_solution.edge_paths);
		RCLCPP_INFO(this->get_logger(), "Fewest-reconfiguration tour: %d reconfigurations, planned length %.1f deg", this->fewest_solution.num_reconfigurations, planned_length * 180.0 / M_PI);
		return fewest_json;
	}

	void writeResult(double search_seconds)
	{
		const bool all_reached = this->has_plannable_tour || this->has_unplannable_spot;
		const EdgeDetails edge_details = this->measureTourEdges(this->kept_solution);
		const std::vector<Joints> tour_poses = this->getTourPoses(this->kept_solution);
		const double planned_travel = SumPlannedLength(edge_details, this->settings.tour_settings.failed_edge_cost);  // rad
		const int num_reconfigurations = all_reached ? this->kept_solution.num_reconfigurations : -1;
		const int num_reached = std::max(0, this->best_step.num_exact);
		const double seconds = (this->steady_clock.now() - this->start_time).seconds();
		if (all_reached)
			RCLCPP_INFO(this->get_logger(), "Done. Object abs (%.4f, %.4f, %.4f) m -- reaches all %d poses, planned travel %.2f rad (%d restarts, %d steps, %.1f s).", this->best_position.x(), this->best_position.y(), this->best_position.z(), this->num_viewpoints, planned_travel, this->num_restarts, this->num_steps, seconds);
		else
			RCLCPP_WARN(this->get_logger(), "Done. Object abs (%.4f, %.4f, %.4f) m -- reaches only %d/%d poses (%d restarts, %d steps, %.1f s).", this->best_position.x(), this->best_position.y(), this->best_position.z(), num_reached, this->num_viewpoints, this->num_restarts, this->num_steps, seconds);

		Json::Value out;
		out["ok"] = all_reached;
		out["num_reachable"] = num_reached;
		out["num_total"] = this->num_viewpoints;
		out["x"] = this->best_position.x();
		out["y"] = this->best_position.y();
		out["z"] = this->best_position.z();
		out["planned_travel"] = planned_travel;
		out["planned_travel_at_reach"] = planned_travel;
		out["restarts"] = this->num_restarts;
		out["steps"] = this->num_steps;
		out["search_seconds"] = search_seconds;
		out["seconds"] = seconds;
		// The kept refined tour, measured as the final check (path from the first viewpoint); the sweep uses it directly.
		out["has_refined_tour"] = this->has_plannable_tour;
		out["refined_planned_length_deg"] = planned_travel * 180.0 / M_PI;
		out["refined_reconfigurations"] = num_reconfigurations;

		int num_cartesian_reconfigurations = -1;
		std::vector<int> reconfiguration_edge_flags;
		if (this->has_plannable_tour)
		{
			reconfiguration_edge_flags = this->findCartesianReconfigurationEdges(tour_poses);
			if (reconfiguration_edge_flags.empty() || reconfiguration_edge_flags.front() >= 0)
				num_cartesian_reconfigurations = static_cast<int>(std::count(reconfiguration_edge_flags.begin(), reconfiguration_edge_flags.end(), 1));
			RCLCPP_INFO(this->get_logger(), "MoveIt Cartesian check: %d reconfigurations (refinement counted %d)", num_cartesian_reconfigurations, num_reconfigurations);
		}
		out["cartesian_reconfigurations"] = num_cartesian_reconfigurations;

		// A reconfiguration by camera deviation: an edge whose run path strays farther than the threshold from the straight line.
		int num_deviation_reconfigurations = -1;
		if (!edge_details.empty())
		{
			num_deviation_reconfigurations = static_cast<int>(std::count_if(edge_details.begin(), edge_details.end(), [&](const std::array<double, 4>& edge) { return edge[1] > this->deviation_threshold; }));
			RCLCPP_INFO(this->get_logger(), "Reconfigurations by camera deviation (more than %.0f cm off the straight line on the run path): %d", this->deviation_threshold * 100.0, num_deviation_reconfigurations);
			LogCameraDeviation(this->get_logger(), edge_details);
		}
		out["deviation_reconfigurations"] = num_deviation_reconfigurations;
		if (!reconfiguration_edge_flags.empty() && reconfiguration_edge_flags.front() >= 0)
			for (size_t edge_index = 0; edge_index < reconfiguration_edge_flags.size() && edge_index < edge_details.size(); ++edge_index)
				if (reconfiguration_edge_flags[edge_index] == 1)
					RCLCPP_INFO(this->get_logger(), "Reconfiguration edge %zu (MoveIt): camera %.1f cm off the straight line on the run path, %.0f deg, path %.1f rad, %s", edge_index, edge_details[edge_index][1] * 100.0, edge_details[edge_index][2] * 180.0 / M_PI, edge_details[edge_index][0], edge_details[edge_index][3] > 0.5 ? "planned by OMPL" : "straight camera path");
		for (int flag : reconfiguration_edge_flags)
			out["edge_reconfiguration"].append(flag == 1);
		for (const std::array<double, 4>& edge : edge_details)
		{
			out["edge_planned_length_rad"].append(edge[0]);
			out["edge_camera_position_deviation_m"].append(edge[1]);
			out["edge_camera_orientation_deviation_deg"].append(edge[2] * 180.0 / M_PI);
			out["edge_used_ompl"].append(edge[3] > 0.5);
		}
		if (!tour_poses.empty())
		{
			out["joint_solutions"] = ConvertToJson(tour_poses);
			out["edge_paths"] = ConvertToJson(this->kept_solution.edge_paths);  // the scored waypoints, empty = failed; replay and execution use these
		}
		if (this->fewest_solution.placement_ik.num_reached == this->num_viewpoints)
			out["fewest_reconfigurations"] = this->describeFewestReconfigurationsTour();
		std::filesystem::create_directories(this->output_dir);
		std::ofstream(this->output_dir + "/sgd_placement_result.json") << out;
	}

	// Parameters.
	std::string group_name, mesh_path, tour_input_dir, output_dir;
	double mesh_scale = 0.01;
	Joints home_pose;
	Eigen::Vector3d nominal_position = Eigen::Vector3d::Zero();
	Eigen::Matrix3d object_rotation = Eigen::Matrix3d::Identity();
	Eigen::Vector3d start_position = Eigen::Vector3d::Zero();
	object_gtsp_co_optimize::Settings settings;
	double time_budget = 0.0;  // s
	int max_steps_per_descent = 0;
	int max_stalled_steps = 0;
	int num_random_ik_attempts = 0;
	double learning_rate = 0.0;  // m
	double first_moment_decay = 0.0;
	double second_moment_decay = 0.0;
	double restart_radius = 0.0;  // m
	double refine_time_budget = 0.0;  // s
	bool keep_searching = true;
	double deviation_threshold = 0.0;  // m
	int random_seed = 0;

	// Problem.
	std::vector<Eigen::Isometry3d> viewpoints;  // relative to the object position
	int num_viewpoints = 0;
	std::unique_ptr<robot_model_loader::RobotModelLoader> loader;  // kept: it owns the kinematics plugins
	moveit::core::RobotModelConstPtr model;
	planning_scene_monitor::PlanningSceneMonitorPtr scene;

	// Search progress.
	rclcpp::Clock steady_clock{RCL_STEADY_TIME};
	rclcpp::Time start_time;
	Eigen::Vector3d best_position = Eigen::Vector3d::Zero();
	StepResult best_step;
	int num_restarts = 0;
	int num_steps = 0;
	bool stop_search = false;
	bool has_plannable_tour = false;
	object_gtsp_co_optimize::TourSolution kept_solution;
	object_gtsp_co_optimize::TourSolution fewest_solution;  // fewest reconfigurations among all refinements
	// The first all-reached spot whose tour fails to plan: used if no plannable one is found.
	bool has_unplannable_spot = false;
	StepResult unplannable_step;
	Eigen::Vector3d unplannable_position = Eigen::Vector3d::Zero();
};

int main(int argc, char* argv[])
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<SgdPlacementNode>();
	std::thread spin([node]() { rclcpp::spin(node); });
	node->run();
	rclcpp::shutdown();
	spin.join();
	return 0;
}
