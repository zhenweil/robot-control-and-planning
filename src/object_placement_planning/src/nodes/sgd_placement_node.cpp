// SGD baseline (Mayer and Althoff, "Smart placement, faster robots", 2026, Sec. 2.4), position only: Adam steps along
// the averaged closest-IK gap gradients; restarts near the best position so far (not anywhere, as in the paper) until
// the time budget runs out.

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
#include <tuple>
#include <vector>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <json/json.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <random_numbers/random_numbers.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

#include "object_placement_planning/closest_ik.hpp"
#include "object_placement_planning/joint_travel.hpp"
#include "object_placement_planning/object_gtsp_co_optimize_setup.hpp"
#include "object_placement_planning/object_gtsp_co_optimizer.hpp"
#include "object_placement_planning/real_cost_planning.hpp"
#include "object_placement_planning/scene_geometry.hpp"
#include "object_placement_planning/viewpoint_io.hpp"

namespace
{

using Joints = std::vector<double>;

// The surface the robot stands on (top face at the base plane), as in object_placement, so both see the same world.
void AddMountingSurface(const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor)
{
	const double size = 4.0, thickness = 0.05;	// m
	planning_scene_monitor::LockedPlanningSceneRW scene(planning_scene_monitor);
	const std::string base_link = scene->getRobotModel()->getRootLinkName();
	moveit_msgs::msg::CollisionObject surface;
	surface.header.frame_id = base_link;
	surface.id = "mounting_surface";
	shape_msgs::msg::SolidPrimitive box;
	box.type = box.BOX;
	box.dimensions = {size, size, thickness};
	geometry_msgs::msg::Pose pose;
	pose.position.z = -0.5 * thickness;
	pose.orientation.w = 1.0;
	surface.primitives.push_back(box);
	surface.primitive_poses.push_back(pose);
	surface.operation = surface.ADD;
	scene->processCollisionObjectMsg(surface);
	// The base rests on it: allow every link fixed to the root (a URDF's world link has no geometry of its own).
	for (const moveit::core::LinkModel* link : scene->getRobotModel()->getLinkModels())
		if (moveit::core::RobotModel::getRigidlyConnectedParentLinkModel(link) == scene->getRobotModel()->getRootLink())
			scene->getAllowedCollisionMatrixNonConst().setEntry(surface.id, link->getName(), true);
}

// Closest IK of every viewpoint at one object position.
struct StepResult
{
	std::vector<closest_ik::Result> closest;  // per viewpoint
	int num_exact = 0;
	double mean_position_gap = 0.0;	// m, over all viewpoints (0 for exact ones)
};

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
		const std::string group_name = this->GetParameter<std::string>("group_name", "panda_arm");
		std::string mesh_path = this->GetParameter<std::string>("mesh_path", "");
		const double mesh_scale = this->GetParameter<double>("mesh_scale", 0.01);
		const std::string tour_input_dir = this->GetParameter<std::string>("tour_input_dir", "/tmp/viewpoint_planner_output");
		const std::string output_dir = this->GetParameter<std::string>("output_dir", "/tmp/sgd_placement_output");
		const Joints home = this->GetParameter<std::vector<double>>("initial_joints", std::vector<double>{0.0, -0.8745, 0.0, -2.356, 0.0, 1.571, 0.785});
		const Eigen::Vector3d nominal = ToVector3(this->GetParameter<std::vector<double>>("object_translation_world", {0.5, 0.0, 0.15}), Eigen::Vector3d(0.5, 0.0, 0.15));
		const Eigen::Matrix3d rotation = RotationFromRpyDeg(this->GetParameter<std::vector<double>>("object_rotation_rpy_deg", {0.0, 0.0, 0.0}));
		// object_placement's parameter names, so one params file serves both.
		const Eigen::Vector3d lo(this->GetParameter<double>("x_min", -0.6), this->GetParameter<double>("y_min", -0.6), this->GetParameter<double>("z_min", -0.2));
		const Eigen::Vector3d hi(this->GetParameter<double>("x_max", 0.6), this->GetParameter<double>("y_max", 0.6), this->GetParameter<double>("z_max", 0.2));
		const Eigen::Vector3d start(this->GetParameter<double>("initial_x", 0.5), this->GetParameter<double>("initial_y", 0.0), this->GetParameter<double>("initial_z", 0.15));
		const int seed = static_cast<int>(this->GetParameter<int64_t>("random_seed", 42));
		closest_ik::SolveSettings ik_options;
		ik_options.margin = this->GetParameter<double>("closest_ik_margin", 0.02);
		ik_options.rot_scale = this->GetParameter<double>("rot_metric_scale", 0.1);
		ik_options.limit_sharpness = this->GetParameter<double>("manipulability_limit_sharpness", 20.0);
		ik_options.ignore_roll = this->GetParameter<bool>("ignore_camera_roll", false);
		ik_options.exact_margin = this->GetParameter<double>("exact_ik_margin", 0.0);
		ik_options.exact_stretch_margin = this->GetParameter<double>("exact_ik_stretch_margin", 0.0);
		ik_options.try_exact_first = true;
		// The same closest IK as object_gtsp_co_optimize, so the comparison is between the methods only.
		ik_options.use_weighted_cost = this->GetParameter<bool>("closest_ik_weighted_cost", false);
		ik_options.weighted_iters = static_cast<int>(this->GetParameter<int64_t>("closest_ik_weighted_iters", 20));
		ik_options.position_weight = this->GetParameter<double>("closest_ik_position_weight", 1.0);
		ik_options.angle_weight = this->GetParameter<double>("closest_ik_angle_weight", 0.01);
		ik_options.collision_weight = this->GetParameter<double>("closest_ik_collision_weight", 1.0);
		ik_options.camera_object_weight = this->GetParameter<double>("closest_ik_camera_object_weight", 1.0);
		ik_options.self_distance_weight = this->GetParameter<double>("closest_ik_self_distance_weight", 0.0);
		ik_options.self_distance_margin = this->GetParameter<double>("closest_ik_self_distance_margin", 0.08);
		ik_options.joint_room_weight = this->GetParameter<double>("closest_ik_joint_room_weight", 1e-3);
		// Adam (Kingma and Ba, 2015) on the object position; the paper tunes these with Optuna, values not published.
		const double time_budget = this->GetParameter<double>("sgd_time_budget_sec", 300.0);
		const int max_steps = static_cast<int>(this->GetParameter<int64_t>("sgd_max_steps", 50));	// per restart
		const int max_stalled_steps = static_cast<int>(this->GetParameter<int64_t>("sgd_max_stalled_steps", 10));	// standstill before restarting; 0 = off
		const int ik_attempts = static_cast<int>(this->GetParameter<int64_t>("sgd_ik_attempts", 10));	// random start poses after the seed fails
		const double learning_rate = this->GetParameter<double>("sgd_learning_rate", 0.02);	// m
		const double beta1 = this->GetParameter<double>("sgd_beta1", 0.9);
		const double beta2 = this->GetParameter<double>("sgd_beta2", 0.999);
		const double restart_radius = this->GetParameter<double>("sgd_restart_radius", 0.1);	// m per axis around the best position
		// Restarts sampled around where the last descent ended instead: a normal distribution, so nearer spots are likelier.
		const bool restart_near_last = this->GetParameter<bool>("sgd_restart_near_last", false);
		const double restart_sigma = this->GetParameter<double>("sgd_restart_sigma", 0.1);	// m per axis
		const double adam_epsilon = 1e-8;
		// Each all-reached spot is refined (frozen object); SGD keeps searching and keeps the cheapest plannable tour.
		const bool require_plannable_tour = this->GetParameter<bool>("sgd_require_plannable_tour", true);
		const double refine_time_budget = this->GetParameter<double>("baseline_refine_time_budget_sec", 60.0);	// s per refinement
		// false: as published, stop at the first all-reached spot; its refined tour plans or the run fails.
		const bool keep_searching = this->GetParameter<bool>("sgd_keep_searching", true);
		if (mesh_path.empty())
			mesh_path = ament_index_cpp::get_package_share_directory("object_placement_planning") + "/meshes/bunny_holding_eggs_repaired_cm_binary.stl";
		std::vector<Eigen::Isometry3d> viewpoints = LoadTourTcpPoses(tour_input_dir);	// relative to the object position below
		for (Eigen::Isometry3d& viewpoint : viewpoints)
			viewpoint.translation() -= nominal;
		const int num_viewpoint = static_cast<int>(viewpoints.size());
		RCLCPP_INFO(this->get_logger(), "Loaded %d tour poses; SGD in box (%.2f..%.2f, %.2f..%.2f, %.2f..%.2f) m, budget %.0f s, %d steps per restart, learning rate %.3f m", num_viewpoint, lo.x(), hi.x(), lo.y(), hi.y(), lo.z(), hi.z(), time_budget, max_steps, learning_rate);

		robot_model_loader::RobotModelLoader loader(this->shared_from_this(), "robot_description");
		const moveit::core::RobotModelConstPtr model = loader.getModel();
		moveit::core::RobotState state(model);
		state.setToDefaultValues();
		const moveit::core::JointModelGroup* group = state.getJointModelGroup(group_name);
		const moveit::core::LinkModel* tool = model->getLinkModel("tool0");
		const planning_scene_monitor::PlanningSceneMonitorPtr scene = BuildLocalCollisionScene(this->shared_from_this(), mesh_path, mesh_scale, nominal, rotation);
		AddMountingSurface(scene);
		object_gtsp_co_optimize::AddTurntable(scene, mesh_path, mesh_scale);

		// Closest IK of every viewpoint at `position`, in parallel, each started from seeds[v].
		const unsigned int num_threads = std::max(1u, std::min(std::thread::hardware_concurrency(), static_cast<unsigned int>(num_viewpoint)));
		closest_ik::SolveSettings exact_options = ik_options;
		exact_options.exact_only = true;
		closest_ik::SolveSettings closest_options = ik_options;
		closest_options.try_exact_first = false;
		int num_ik_calls = 0;  // seeds the random start poses, so runs repeat
		// Exact IK from the seed, then from up to ik_attempts random poses; if none is exact, the closest pose from the seed.
		auto SolveClosestIk = [&](const Eigen::Vector3d& position, const std::vector<Joints>& seeds)
		{
			++num_ik_calls;
			scene_geometry::MoveObject(scene, scene_geometry::MakeIsometry(position, rotation));
			StepResult step;
			step.closest.resize(viewpoints.size());
			std::vector<std::thread> threads;
			for (unsigned int t = 0; t < num_threads; ++t)
				threads.emplace_back([&, t]()
				{
					moveit::core::RobotState thread_state(state);
					random_numbers::RandomNumberGenerator thread_rng(static_cast<uint32_t>(seed * 100003 + num_ik_calls * 101 + static_cast<int>(t)));
					for (size_t v = t; v < viewpoints.size(); v += num_threads)
					{
						const Eigen::Isometry3d target = scene_geometry::Translation(position) * viewpoints[v];
						closest_ik::Result result = closest_ik::Solve(scene, thread_state, group, tool, target, seeds[v], exact_options);
						for (int attempt = 0; attempt < ik_attempts && !result.exact; ++attempt)
						{
							Joints random_start;
							thread_state.setToRandomPositions(group, thread_rng);
							thread_state.copyJointGroupPositions(group, random_start);
							result = closest_ik::Solve(scene, thread_state, group, tool, target, random_start, exact_options);
						}
						step.closest[v] = result.exact ? result : closest_ik::Solve(scene, thread_state, group, tool, target, seeds[v], closest_options);
					}
				});
			for (std::thread& thread : threads)
				thread.join();
			for (const closest_ik::Result& result : step.closest)
			{
				step.num_exact += result.exact ? 1 : 0;
				step.mean_position_gap += result.exact ? 0.0 : (result.found ? result.pose_error.head<3>().norm() : ik_options.margin + 1.0);
			}
			step.mean_position_gap /= static_cast<double>(num_viewpoint);
			return step;
		};

		std::mt19937 rng(static_cast<unsigned int>(seed));
		std::uniform_real_distribution<double> restart_offset(-restart_radius, restart_radius);
		std::normal_distribution<double> normal_offset(0.0, restart_sigma);
		// A restart spot near `center`, resampled until inside the box (clamped if that keeps failing).
		auto SampleNear = [&](const Eigen::Vector3d& center)
		{
			Eigen::Vector3d sample = center;
			for (int tries = 0; tries < 100; ++tries)
			{
				sample = center + Eigen::Vector3d(normal_offset(rng), normal_offset(rng), normal_offset(rng));
				if ((sample.array() >= lo.array()).all() && (sample.array() <= hi.array()).all())
					return sample;
			}
			return Eigen::Vector3d(sample.cwiseMax(lo).cwiseMin(hi));
		};
		const auto start_time = std::chrono::steady_clock::now();
		auto GetElapsedSeconds = [&]() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count(); };
		const object_gtsp_co_optimize::Settings base_settings = object_gtsp_co_optimize::ReadSettings(*this);
		// Diagnostic: the latest and the kept refined tours, for the reconfiguration cause log.
		object_gtsp_co_optimize::TourSolution latest_refined_solution;
		object_gtsp_co_optimize::TourSolution kept_refined_solution;
		std::vector<Joints> latest_refined_tour_poses;
		std::vector<Joints> kept_refined_tour_poses;
		std::vector<std::array<double, 4>> latest_refined_edge_details;  // per edge: joint length (rad), camera position deviation (m), camera orientation deviation (rad), 1 if OMPL planned it
		std::vector<std::array<double, 4>> kept_refined_edge_details;
		// Second tour kept: fewest reconfigurations among all the refinements scored.
		object_gtsp_co_optimize::TourSolution fewest_solution;
		std::vector<Joints> fewest_tour_poses;
		// Returns (failed edges, total cost, planned length in rad, reconfigurations) of the refined tour.
		auto RefineAndCountFailedTourEdges = [&](const Eigen::Vector3d& position)
		{
			latest_refined_tour_poses.clear();
			latest_refined_edge_details.clear();
			object_gtsp_co_optimize::Settings refine_settings = base_settings;
			refine_settings.method_switches.freeze_object = true;
			refine_settings.descent_limits.time_budget = std::min(refine_time_budget, std::max(1.0, time_budget - GetElapsedSeconds()));
			object_gtsp_co_optimize::Optimizer refiner(this->shared_from_this(), model, scene, group_name, viewpoints, rotation, home, refine_settings, object_gtsp_co_optimize::ProgressDisplay{mesh_path, mesh_scale, false, nullptr});
			const object_gtsp_co_optimize::TourSolution solution = refiner.runDescent(position);
			latest_refined_solution = solution;
			if (object_gtsp_co_optimize::HasFewerReconfigurations(refiner.getFewestReconfigurationsSolution(), fewest_solution))
			{
				fewest_solution = refiner.getFewestReconfigurationsSolution();
				fewest_tour_poses = refiner.getPosesInTourOrder(fewest_solution.placement_ik, fewest_solution.order);
			}
			if (solution.placement_ik.num_reached < num_viewpoint)
				return std::make_tuple(num_viewpoint, solution.total_cost, -1.0, solution.num_reconfigurations);
			// Measured on the paths the refinement scored; a failed edge counts the failed cost.
			latest_refined_tour_poses = refiner.getPosesInTourOrder(solution.placement_ik, solution.order);
			latest_refined_edge_details = MeasureTourEdgePaths(model, group_name, "tool0", solution.edge_paths, solution.edge_used_ompl, /*count_last_joint=*/false);
			double planned_length = 0.0;
			for (const std::array<double, 4>& edge : latest_refined_edge_details)
				planned_length += edge[0] < 0.0 ? base_settings.tour_settings.failed_edge_cost : edge[0];
			return std::make_tuple(solution.num_failed_edges, solution.total_cost, planned_length, solution.num_reconfigurations);
		};

		Eigen::Vector3d best_position = start.cwiseMax(lo).cwiseMin(hi);
		StepResult best_step;
		best_step.num_exact = -1;
		Eigen::Vector3d last_position = best_position;	// where the last descent ended
		int restart = 0, total_steps = 0;
		bool all_reached = false;
		bool has_plannable_tour = false;
		bool stop_search = false;
		double best_tour_cost = std::numeric_limits<double>::max();
		double best_planned_length = -1.0;  // rad, of the kept refined tour
		int best_reconfigurations = -1;
		// The first all-reached spot whose tour fails to plan: used if the budget ends before a plannable one is found.
		bool has_unplannable_fallback = false;
		StepResult unplannable_fallback_step;
		Eigen::Vector3d unplannable_fallback_position = Eigen::Vector3d::Zero();
		while (!all_reached && !stop_search && rclcpp::ok() && GetElapsedSeconds() < time_budget)
		{
			// The first descent starts at the given start (as object_placement), later ones at a random offset from the best position
			// (or near where the last descent ended).
			Eigen::Vector3d position = restart == 0 ? start.cwiseMax(lo).cwiseMin(hi) : restart_near_last ? SampleNear(last_position) : Eigen::Vector3d(Eigen::Vector3d(best_position + Eigen::Vector3d(restart_offset(rng), restart_offset(rng), restart_offset(rng))).cwiseMax(lo).cwiseMin(hi));
			std::vector<Joints> seeds(viewpoints.size(), home);
			Eigen::Vector3d first_moment = Eigen::Vector3d::Zero(), second_moment = Eigen::Vector3d::Zero();
			int num_stalled_steps = 0;
			int most_exact_while_stalled = 0;
			for (int step_index = 1; step_index <= max_steps && rclcpp::ok() && GetElapsedSeconds() < time_budget; ++step_index)
			{
				const StepResult step = SolveClosestIk(position, seeds);
				RCLCPP_INFO(this->get_logger(), "restart %d step %d: abs (%.4f, %.4f, %.4f) m  exact IK %d/%d  mean gap %.4f m", restart + 1, step_index, position.x(), position.y(), position.z(), step.num_exact, num_viewpoint, step.mean_position_gap);
				++total_steps;
				if (step.num_exact > best_step.num_exact || (step.num_exact == best_step.num_exact && step.mean_position_gap < best_step.mean_position_gap))
				{
					best_step = step;
					best_position = position;
				}
				if (step.num_exact == num_viewpoint)
				{
					if (!require_plannable_tour)
					{
						all_reached = true;
						best_step = step;
						best_position = position;
						break;
					}
					const auto [num_failed_edges, tour_cost, planned_length, num_reconfigurations] = RefineAndCountFailedTourEdges(position);
					stop_search = !keep_searching;
					if (num_failed_edges == 0)
					{
						const bool is_cheapest = tour_cost < best_tour_cost;
						if (is_cheapest)
						{
							has_plannable_tour = true;
							kept_refined_solution = latest_refined_solution;
							kept_refined_tour_poses = latest_refined_tour_poses;
							kept_refined_edge_details = latest_refined_edge_details;
							best_tour_cost = tour_cost;
							best_planned_length = planned_length;
							best_reconfigurations = num_reconfigurations;
							best_step = step;
							best_position = position;
						}
						RCLCPP_INFO(this->get_logger(), "restart %d step %d: refined tour plans, cost %.2f, planned length %.1f deg, %d reconfigurations (best cost %.2f)%s; restarting", restart + 1, step_index, tour_cost, planned_length * 180.0 / M_PI, num_reconfigurations, best_tour_cost, is_cheapest ? "  <-- kept" : "");
						break;
					}
					RCLCPP_INFO(this->get_logger(), "restart %d step %d: all reached but %d tour edges fail to plan after refinement; restarting", restart + 1, step_index, num_failed_edges);
					if (!has_unplannable_fallback)
					{
						has_unplannable_fallback = true;
						unplannable_fallback_step = step;
						unplannable_fallback_position = position;
					}
					break;
				}
				// The goal moves with the object, so d|goal - tool|/d(position) = (goal - tool) / |goal - tool|; averaged as in the paper.
				Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
				for (size_t v = 0; v < viewpoints.size(); ++v)
				{
					const closest_ik::Result& result = step.closest[v];
					if (!result.found)
						continue;
					seeds[v] = result.q;
					const Eigen::Vector3d position_error = result.pose_error.head<3>();
					if (!result.exact && position_error.norm() > 1e-9)
						gradient += position_error / position_error.norm();
				}
				gradient /= static_cast<double>(num_viewpoint);
				first_moment = beta1 * first_moment + (1.0 - beta1) * gradient;
				second_moment = beta2 * second_moment + (1.0 - beta2) * gradient.cwiseProduct(gradient);
				const Eigen::Vector3d first_unbiased = first_moment / (1.0 - std::pow(beta1, step_index));
				const Eigen::Vector3d second_unbiased = second_moment / (1.0 - std::pow(beta2, step_index));
				const Eigen::Vector3d previous_position = position;
				position -= learning_rate * first_unbiased.cwiseQuotient((second_unbiased.array().sqrt() + adam_epsilon).matrix());
				position = position.cwiseMax(lo).cwiseMin(hi);
				// Retries at one spot can still reach more, so wait before restarting.
				const bool is_stalled = (position - previous_position).norm() < 1e-6 && step.num_exact <= most_exact_while_stalled;
				num_stalled_steps = is_stalled ? num_stalled_steps + 1 : 0;
				most_exact_while_stalled = is_stalled ? most_exact_while_stalled : step.num_exact;
				if (max_stalled_steps > 0 && num_stalled_steps >= max_stalled_steps)
					break;
			}
			last_position = position;
			++restart;
		}
		if (has_plannable_tour)
			all_reached = true;
		if (!all_reached && has_unplannable_fallback)
		{
			RCLCPP_WARN(this->get_logger(), "No all-reached spot with a plannable tour within the budget; using the first all-reached one at abs (%.4f, %.4f, %.4f)", unplannable_fallback_position.x(), unplannable_fallback_position.y(), unplannable_fallback_position.z());
			all_reached = true;
			best_step = unplannable_fallback_step;
			best_position = unplannable_fallback_position;
		}
		const double search_seconds = GetElapsedSeconds();
		if (has_plannable_tour)
		{
			object_gtsp_co_optimize::Settings cause_settings = base_settings;
			cause_settings.method_switches.freeze_object = true;
			object_gtsp_co_optimize::Optimizer cause_checker(this->shared_from_this(), model, scene, group_name, viewpoints, rotation, home, cause_settings, object_gtsp_co_optimize::ProgressDisplay{mesh_path, mesh_scale, false, nullptr});
			cause_checker.logReconfigurationCauses(kept_refined_solution);
			cause_checker.logDetourCauses(kept_refined_solution);
		}

		// No plannable tour: report the refined tour at the result, failed edges included.
		if (all_reached && !has_plannable_tour)
		{
			const auto [num_failed_edges, tour_cost, planned_length, num_reconfigurations] = RefineAndCountFailedTourEdges(best_position);
			best_planned_length = planned_length;
			best_reconfigurations = num_reconfigurations;
			kept_refined_solution = latest_refined_solution;
			kept_refined_tour_poses = latest_refined_tour_poses;
			kept_refined_edge_details = latest_refined_edge_details;
		}
		const double planned_travel = best_planned_length;  // rad

		const double seconds = GetElapsedSeconds();
		if (all_reached)
			RCLCPP_INFO(this->get_logger(), "Done. Object abs (%.4f, %.4f, %.4f) m -- reaches all %d poses, planned travel %.2f rad (%d restarts, %d steps, %.1f s).", best_position.x(), best_position.y(), best_position.z(), num_viewpoint, planned_travel, restart, total_steps, seconds);
		else
			RCLCPP_WARN(this->get_logger(), "Done. Object abs (%.4f, %.4f, %.4f) m -- reaches only %d/%d poses (%d restarts, %d steps, %.1f s).", best_position.x(), best_position.y(), best_position.z(), std::max(0, best_step.num_exact), num_viewpoint, restart, total_steps, seconds);

		std::filesystem::create_directories(output_dir);
		Json::Value out;
		out["ok"] = all_reached;
		out["num_reachable"] = std::max(0, best_step.num_exact);
		out["num_total"] = num_viewpoint;
		out["x"] = best_position.x();
		out["y"] = best_position.y();
		out["z"] = best_position.z();
		out["planned_travel"] = planned_travel;
		out["planned_travel_at_reach"] = planned_travel;
		out["restarts"] = restart;
		out["steps"] = total_steps;
		out["search_seconds"] = search_seconds;
		out["seconds"] = seconds;
		// The kept refined tour, measured as the final check (path from the first viewpoint); the sweep uses it directly.
		out["has_refined_tour"] = has_plannable_tour;
		out["refined_planned_length_deg"] = best_planned_length * 180.0 / M_PI;
		out["refined_reconfigurations"] = best_reconfigurations;
		// Independent count on the kept tour: MoveIt Cartesian paths along each edge, after the timed search.
		int num_cartesian_reconfigurations = -1;
		std::vector<int> reconfiguration_edge_flags;
		if (has_plannable_tour)
		{
			scene_geometry::MoveObject(scene, scene_geometry::MakeIsometry(best_position, rotation));
			reconfiguration_edge_flags = FindStraightLineReconfigurationEdges(model, scene, group_name, "tool0", kept_refined_tour_poses, base_settings.tour_settings.reconfiguration_check_camera_move_per_step, base_settings.tour_settings.reconfiguration_check_camera_turn_per_step_deg * M_PI / 180.0, base_settings.tour_settings.path_check_max_joint_jump_deg * M_PI / 180.0);
			if (reconfiguration_edge_flags.empty() || reconfiguration_edge_flags.front() >= 0)
				num_cartesian_reconfigurations = static_cast<int>(std::count(reconfiguration_edge_flags.begin(), reconfiguration_edge_flags.end(), 1));
			RCLCPP_INFO(this->get_logger(), "MoveIt Cartesian check: %d reconfigurations (refinement counted %d)", num_cartesian_reconfigurations, best_reconfigurations);
		}
		out["cartesian_reconfigurations"] = num_cartesian_reconfigurations;
		// How far the camera strays from the straight line between consecutive viewpoints on the path that is run, measured on the planned edges of the kept tour.
		const std::vector<std::array<double, 4>>& edge_details = kept_refined_edge_details;
		// A reconfiguration by camera deviation: an edge whose run path strays farther than this from the straight line between its viewpoints.
		const double deviation_threshold = this->GetParameter<double>("reconfiguration_deviation_threshold_m", 0.02);
		int num_deviation_reconfigurations = -1;
		if (!edge_details.empty())
		{
			num_deviation_reconfigurations = static_cast<int>(std::count_if(edge_details.begin(), edge_details.end(), [&](const std::array<double, 4>& edge) { return edge[1] > deviation_threshold; }));
			RCLCPP_INFO(this->get_logger(), "Reconfigurations by camera deviation (more than %.0f cm off the straight line on the run path): %d", deviation_threshold * 100.0, num_deviation_reconfigurations);
		}
		out["deviation_reconfigurations"] = num_deviation_reconfigurations;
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
			RCLCPP_INFO(this->get_logger(), "Camera deviation from the straight line on the run path: %d of %d edges planned by OMPL; position largest %.1f cm, mean %.1f cm; orientation largest %.1f deg, mean %.1f deg", num_ompl_edges, num_measured_edges, largest_position_deviation * 100.0, num_measured_edges > 0 ? total_position_deviation / num_measured_edges * 100.0 : 0.0, largest_orientation_deviation * 180.0 / M_PI, num_measured_edges > 0 ? total_orientation_deviation / num_measured_edges * 180.0 / M_PI : 0.0);
		}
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
		for (const Joints& pose : kept_refined_tour_poses)
		{
			Json::Value joints_json(Json::arrayValue);
			for (double value : pose)
				joints_json.append(value);
			out["joint_solutions"].append(joints_json);
		}
		if (!kept_refined_tour_poses.empty())
		{
			// Per edge the waypoints that were scored; empty = failed. Replay and execution use these.
			for (const std::vector<Joints>& path : kept_refined_solution.edge_paths)
			{
				Json::Value path_json(Json::arrayValue);
				for (const Joints& waypoint : path)
				{
					Json::Value waypoint_json(Json::arrayValue);
					for (double value : waypoint)
						waypoint_json.append(value);
					path_json.append(waypoint_json);
				}
				out["edge_paths"].append(path_json);
			}
		}
		if (fewest_solution.placement_ik.num_reached == num_viewpoint)
		{
			double fewest_planned_length = 0.0;  // rad
			for (const std::array<double, 4>& edge : MeasureTourEdgePaths(model, group_name, "tool0", fewest_solution.edge_paths, fewest_solution.edge_used_ompl, /*count_last_joint=*/false))
				fewest_planned_length += edge[0] < 0.0 ? base_settings.tour_settings.failed_edge_cost : edge[0];
			Json::Value& fewest_json = out["fewest_reconfigurations"];
			fewest_json["reconfigurations"] = fewest_solution.num_reconfigurations;
			fewest_json["planned_travel_deg"] = fewest_planned_length * 180.0 / M_PI;
			fewest_json["failed_edges"] = fewest_solution.num_failed_edges;
			fewest_json["x"] = fewest_solution.placement_ik.object_position.x();
			fewest_json["y"] = fewest_solution.placement_ik.object_position.y();
			fewest_json["z"] = fewest_solution.placement_ik.object_position.z();
			for (int viewpoint : fewest_solution.order)
				fewest_json["tour_order"].append(viewpoint);
			for (const Joints& pose : fewest_tour_poses)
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
			RCLCPP_INFO(this->get_logger(), "Fewest-reconfiguration tour: %d reconfigurations, planned length %.1f deg", fewest_solution.num_reconfigurations, fewest_planned_length * 180.0 / M_PI);
		}
		std::ofstream(output_dir + "/sgd_placement_result.json") << out;
	}

private:
	template <typename T>
	T GetParameter(const std::string& name, const T& fallback)
	{
		if (!this->has_parameter(name))
			this->declare_parameter(name, fallback);
		return this->get_parameter(name).get_value<T>();
	}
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
