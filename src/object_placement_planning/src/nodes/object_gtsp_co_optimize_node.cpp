// Runs object_gtsp_co_optimize: reads parameters, runs the descent, reports the result and saves it.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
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

#include "object_placement_planning/cmaes.hpp"
#include "object_placement_planning/restart_spot_chooser.hpp"
#include "object_placement_planning/joint_travel.hpp"
#include "object_placement_planning/object_gtsp_co_optimize_setup.hpp"
#include "object_placement_planning/object_gtsp_co_optimizer.hpp"
#include "object_placement_planning/object_placement.hpp"
#include "object_placement_planning/real_cost_planning.hpp"
#include "object_placement_planning/scene_geometry.hpp"
#include "object_placement_planning/viewpoint_io.hpp"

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
		// Keep searching until the budget is used: every start that reaches all viewpoints solves its tour and frees its broken edges, and the
		// tour with the fewest reconfigurations is kept. The search time is the time to the first all-reached spot.
		object_gtsp_co_optimize::TourSolution solution = optimizer.runDescent(this->start_position);
		const double first_descent_begin = 0.0;
		object_gtsp_co_optimize::TourSolution fewest_solution = optimizer.getFewestReconfigurationsSolution();
		object_gtsp_co_optimize::TourSolution best_tour;
		bool has_tour = false;
		double search_seconds = -1.0;
		int num_tours = 0;
		int num_restarts = 0;
		// The best tours found so far, fewest reconfigurations first; the polish solves start from them.
		std::vector<object_gtsp_co_optimize::TourSolution> elite_tours;
		// A descent that reached all viewpoints returns the tour with the fewest reconfigurations it found.
		auto consider = [&](const object_gtsp_co_optimize::TourSolution& found, object_gtsp_co_optimize::Optimizer& owner, double descent_begin)
		{
			if (found.placement_ik.num_reached < num_viewpoints)
				return;
			if (search_seconds < 0.0)
			{
				search_seconds = descent_begin + owner.getSecondsToFirstReach();
				RCLCPP_INFO(this->get_logger(), "All %d viewpoints reached after %.1f s (%d restarts).", num_viewpoints, search_seconds, num_restarts);
			}
			// Reach only: the first all-reached spot ends the search, with no tour.
			if (limits.stop_at_first_reach)
			{
				best_tour = found;
				has_tour = true;
				return;
			}
			// A tour with a failed edge cannot be executed: it is never kept.
			if (found.num_failed_edges > 0)
			{
				RCLCPP_INFO(this->get_logger(), "Tour at abs (%.4f, %.4f, %.4f) has %d failed edges: not kept.", found.placement_ik.object_position.x(), found.placement_ik.object_position.y(), found.placement_ik.object_position.z(), found.num_failed_edges);
				return;
			}
			++num_tours;
			elite_tours.push_back(found);
			std::stable_sort(elite_tours.begin(), elite_tours.end(), [](const object_gtsp_co_optimize::TourSolution& first, const object_gtsp_co_optimize::TourSolution& second) { return object_gtsp_co_optimize::HasFewerReconfigurations(first, second); });
			if (elite_tours.size() > 30)
				elite_tours.resize(30);
			const bool is_best = !has_tour || object_gtsp_co_optimize::HasFewerReconfigurations(found, best_tour);
			RCLCPP_INFO(this->get_logger(), "Tour %d at abs (%.4f, %.4f, %.4f): %d reconfigurations, %d failed edges, tour length %.3f m, cost %.2f%s", num_tours, found.placement_ik.object_position.x(), found.placement_ik.object_position.y(), found.placement_ik.object_position.z(), found.num_reconfigurations, found.num_failed_edges, found.tour_length, found.total_cost, is_best ? "  <-- kept" : "");
			if (is_best)
			{
				best_tour = found;
				has_tour = true;
			}
		};
		consider(solution, optimizer, first_descent_begin);
		// Polish: a short descent warm-started from one of the three best tours (its spot nudged 1 cm, its poses kept). UCB picks the tour.
		const int polish_solves = static_cast<int>(object_gtsp_co_optimize::GetParameter<int64_t>(*this, "kme_polish_solves_per_restart", 0));
		std::mt19937 polish_rng(static_cast<unsigned int>(settings.ik_settings.random_ik_seed) + 104729u);
		std::map<std::array<long long, 3>, std::vector<double>> polish_costs_by_spot;
		auto get_spot_key = [](const Eigen::Vector3d& spot) { return std::array<long long, 3>{std::llround(spot.x() * 1000.0), std::llround(spot.y() * 1000.0), std::llround(spot.z() * 1000.0)}; };
		auto get_tour_cost = [](const object_gtsp_co_optimize::TourSolution& tour) { return 3.0 * tour.num_reconfigurations + tour.total_cost; };
		auto polish = [&](int num_solves)
		{
			for (int solve_index = 0; solve_index < num_solves; ++solve_index)
			{
				if (elite_tours.size() < 2 || limits.time_budget - get_elapsed_seconds() < 1.0)
					return;
				std::vector<size_t> arm_indices;
				for (size_t index = 0; index < elite_tours.size() && arm_indices.size() < 3; ++index)
				{
					const bool is_new_spot = std::none_of(arm_indices.begin(), arm_indices.end(), [&](size_t taken) { return (elite_tours[taken].placement_ik.object_position - elite_tours[index].placement_ik.object_position).norm() < 0.02; });
					if (is_new_spot)
						arm_indices.push_back(index);
				}
				double total_solves = 0.0;
				std::vector<double> all_costs;
				for (size_t arm_index : arm_indices)
				{
					const object_gtsp_co_optimize::TourSolution& arm = elite_tours[arm_index];
					std::vector<double>& costs = polish_costs_by_spot[get_spot_key(arm.placement_ik.object_position)];
					if (costs.empty())
						costs.push_back(get_tour_cost(arm));
					total_solves += static_cast<double>(costs.size());
					all_costs.insert(all_costs.end(), costs.begin(), costs.end());
				}
				double mean_all = 0.0;
				for (double cost : all_costs)
					mean_all += cost / static_cast<double>(all_costs.size());
				double variance = 0.0;
				for (double cost : all_costs)
					variance += (cost - mean_all) * (cost - mean_all) / static_cast<double>(all_costs.size());
				const double spread = std::max(0.5, std::sqrt(variance));
				size_t chosen_arm = arm_indices.front();
				double lowest_bound = std::numeric_limits<double>::max();
				for (size_t arm_index : arm_indices)
				{
					const std::vector<double>& costs = polish_costs_by_spot[get_spot_key(elite_tours[arm_index].placement_ik.object_position)];
					double mean = 0.0;
					for (double cost : costs)
						mean += cost / static_cast<double>(costs.size());
					const double lower_bound = mean - spread * std::sqrt(2.0 * std::log(total_solves + 1.0) / static_cast<double>(costs.size()));
					if (lower_bound < lowest_bound)
					{
						lowest_bound = lower_bound;
						chosen_arm = arm_index;
					}
				}
				const object_gtsp_co_optimize::TourSolution arm_tour = elite_tours[chosen_arm];
				std::vector<object_gtsp_co_optimize::Joints> own_poses;
				for (const object_gtsp_co_optimize::IkSolution& ik_solution : arm_tour.placement_ik.ik_solutions)
					own_poses.push_back(ik_solution.joints);
				std::normal_distribution<double> draw_nudge(0.0, 0.01);
				const Eigen::Vector3d polish_start = arm_tour.placement_ik.object_position + Eigen::Vector3d(draw_nudge(polish_rng), draw_nudge(polish_rng), draw_nudge(polish_rng));
				object_gtsp_co_optimize::Settings polish_settings = settings;
				polish_settings.descent_limits.time_budget = limits.time_budget - get_elapsed_seconds();
				object_gtsp_co_optimize::Optimizer polish_optimizer(this->shared_from_this(), this->model, this->scene, this->group_name, viewpoints, this->object_rotation, this->home_pose, polish_settings, progress_display);
				const object_gtsp_co_optimize::TourSolution polished = polish_optimizer.runDescent(polish_start, own_poses);
				if (polished.placement_ik.num_reached == num_viewpoints && polished.num_failed_edges == 0)
					polish_costs_by_spot[get_spot_key(arm_tour.placement_ik.object_position)].push_back(get_tour_cost(polished));
				RCLCPP_INFO(this->get_logger(), "polish at abs (%.4f, %.4f, %.4f): %d reconfigurations, tour length %.3f m (was %d, %.3f m)", arm_tour.placement_ik.object_position.x(), arm_tour.placement_ik.object_position.y(), arm_tour.placement_ik.object_position.z(), polished.num_reconfigurations, polished.tour_length, arm_tour.num_reconfigurations, arm_tour.tour_length);
				consider(polished, polish_optimizer, get_elapsed_seconds());
			}
		};
		polish(polish_solves);
		// With kme_restart_cmaes, restarts after the random ones start at points drawn by CMA-ES from every descent step so far.
		const bool use_restart_cmaes = object_gtsp_co_optimize::GetParameter<bool>(*this, "kme_restart_cmaes", false);
		const int num_random_restarts = static_cast<int>(object_gtsp_co_optimize::GetParameter<int64_t>(*this, "kme_restart_cmaes_random_restarts", 2));
		const double restart_cmaes_step = object_gtsp_co_optimize::GetParameter<double>(*this, "kme_restart_cmaes_initial_step", 0.05);
		// kme_restart_statistics_mode: off or history_guided; guided restarts score random spots against every scored step so far.
		const std::string statistics_mode = object_gtsp_co_optimize::GetParameter<std::string>(*this, "kme_restart_statistics_mode", "off");
		const bool use_local_chooser = statistics_mode == "local_guided" || statistics_mode == "local_guided_half" || statistics_mode == "local_guided_fast" || statistics_mode == "local_guided_full" || statistics_mode == "adaptive_guided";
		const bool use_spot_chooser = statistics_mode == "history_guided" || use_local_chooser;
		object_gtsp_co_optimize::RestartSpotChooser spot_chooser(limits.search_box_lower_bound, limits.search_box_upper_bound, static_cast<unsigned int>(settings.ik_settings.random_ik_seed) + 7919u);
		if (statistics_mode == "local_guided_half")
			spot_chooser.setMaxHistoryShare(0.5);
		if (statistics_mode == "local_guided_fast")
			spot_chooser.setWarmup(1.0, 1);
		if (statistics_mode == "local_guided_full" || statistics_mode == "adaptive_guided")
		{
			spot_chooser.setWarmup(1.0, 1);
			spot_chooser.setRequiredReached(num_viewpoints);
		}
		const bool keeps_history = use_restart_cmaes || use_spot_chooser;
		std::vector<object_gtsp_co_optimize::TourSolution> scored_samples;
		if (keeps_history)
			scored_samples = optimizer.getScoredSamples();
		std::unique_ptr<cmaes::Cmaes> restart_search;
		Eigen::Vector3d last_told_best_position = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
		std::mt19937 restart_rng(static_cast<unsigned int>(settings.ik_settings.random_ik_seed));
		std::uniform_real_distribution<double> restart_x(limits.search_box_lower_bound.x(), limits.search_box_upper_bound.x());
		std::uniform_real_distribution<double> restart_y(limits.search_box_lower_bound.y(), limits.search_box_upper_bound.y());
		std::uniform_real_distribution<double> restart_z(limits.search_box_lower_bound.z(), limits.search_box_upper_bound.z());
		while (rclcpp::ok() && !(limits.stop_at_first_reach && has_tour))
		{
			const double time_left = limits.time_budget - get_elapsed_seconds();
			if (time_left < 1.0)
				break;
			++num_restarts;
			const double x = restart_x(restart_rng);
			const double y = restart_y(restart_rng);
			const double z = restart_z(restart_rng);
			Eigen::Vector3d restart_spot(x, y, z);
			if (use_spot_chooser && spot_chooser.shouldUseHistory(num_restarts))
			{
				if (statistics_mode == "adaptive_guided")
					restart_spot = spot_chooser.chooseSpotAdaptive(scored_samples);
				else if (use_local_chooser)
					restart_spot = spot_chooser.chooseSpotNearBest(scored_samples);
				else
					restart_spot = spot_chooser.chooseSpot(scored_samples);
				RCLCPP_INFO(this->get_logger(), "restart %d is history guided: %zu scored steps", num_restarts, scored_samples.size());
			}
			if (use_restart_cmaes && num_restarts > num_random_restarts)
			{
				std::sort(scored_samples.begin(), scored_samples.end(), object_gtsp_co_optimize::IsBetterSolution);
				if (!restart_search)
					restart_search = std::make_unique<cmaes::Cmaes>(scored_samples.front().placement_ik.object_position, restart_cmaes_step, static_cast<unsigned int>(settings.ik_settings.random_ik_seed), 0);
				const size_t population_size = static_cast<size_t>(restart_search->getPopulationSize());
				std::vector<Eigen::VectorXd> best_points;
				for (const object_gtsp_co_optimize::TourSolution& sample : scored_samples)
				{
					const Eigen::Vector3d sample_position = sample.placement_ik.object_position;
					const bool is_new = std::none_of(best_points.begin(), best_points.end(), [&](const Eigen::VectorXd& point) { return (point - sample_position).norm() < 1e-6; });
					if (is_new && best_points.size() < population_size)
						best_points.push_back(sample_position);
				}
				// Told again only when the best step changed, so the cloud does not shrink on repeats.
				if (best_points.size() >= population_size / 2 && (best_points.front() - last_told_best_position).norm() > 1e-6)
				{
					restart_search->tellRankedGeneration(best_points);
					last_told_best_position = best_points.front();
				}
				restart_spot = restart_search->askGeneration().front();
				RCLCPP_INFO(this->get_logger(), "restart %d from the CMA-ES cloud: %zu scored steps, mean abs (%.4f, %.4f, %.4f), cloud size %.4f m", num_restarts, scored_samples.size(), restart_search->getMean()(0), restart_search->getMean()(1), restart_search->getMean()(2), restart_search->getStepSize());
			}
			object_gtsp_co_optimize::Settings restart_settings = settings;
			restart_settings.descent_limits.time_budget = time_left;
			object_gtsp_co_optimize::Optimizer restart_optimizer(this->shared_from_this(), this->model, this->scene, this->group_name, viewpoints, this->object_rotation, this->home_pose, restart_settings, progress_display);
			const double descent_begin = get_elapsed_seconds();
			const object_gtsp_co_optimize::TourSolution restarted = restart_optimizer.runDescent(restart_spot);
			RCLCPP_INFO(this->get_logger(), "restart %d from abs (%.4f, %.4f, %.4f): reached %d/%d (%.1f s)", num_restarts, restart_spot.x(), restart_spot.y(), restart_spot.z(), restarted.placement_ik.num_reached, num_viewpoints, get_elapsed_seconds());
			consider(restarted, restart_optimizer, descent_begin);
			polish(polish_solves);
			if (keeps_history)
				scored_samples.insert(scored_samples.end(), restart_optimizer.getScoredSamples().begin(), restart_optimizer.getScoredSamples().end());
			// The best reach so far: most reached, then smallest gap.
			const bool reaches_more = restarted.placement_ik.num_reached > solution.placement_ik.num_reached;
			const bool has_smaller_gap = restarted.placement_ik.num_reached == solution.placement_ik.num_reached && restarted.placement_ik.gap_sum < solution.placement_ik.gap_sum;
			if (reaches_more || has_smaller_gap)
				solution = restarted;
		}
		if (has_tour)
			solution = best_tour;
		else
			RCLCPP_WARN(this->get_logger(), "Not all viewpoints reached within %.1f s (%d restarts).", get_elapsed_seconds(), num_restarts);
		if (search_seconds < 0.0)
			search_seconds = get_elapsed_seconds();
		RCLCPP_INFO(this->get_logger(), "Budget used: %d restarts, %d tours solved, %.1f s.", num_restarts, num_tours, get_elapsed_seconds());
		// A moving object solves no tour: save the reach result only.
		if (solution.order.empty())
		{
			Json::Value reach_json;
			reach_json["ok"] = solution.placement_ik.num_reached == num_viewpoints;
			reach_json["num_reachable"] = solution.placement_ik.num_reached;
			reach_json["num_total"] = num_viewpoints;
			reach_json["x"] = solution.placement_ik.object_position.x();
			reach_json["y"] = solution.placement_ik.object_position.y();
			reach_json["z"] = solution.placement_ik.object_position.z();
			reach_json["restarts"] = num_restarts;
			reach_json["search_seconds"] = search_seconds;
			std::filesystem::create_directories(this->output_dir);
			std::ofstream(this->output_dir + "/object_gtsp_co_optimize_result.json") << reach_json;
			return;
		}
		const Eigen::Vector3d& object_position = solution.placement_ik.object_position;

		const std::vector<Joints> tour_poses = optimizer.getPosesInTourOrder(solution.placement_ik, solution.order);
		scene_geometry::MoveObject(this->scene, scene_geometry::MakeIsometry(object_position, this->object_rotation));
		// Measured on the paths the search scored; a failed edge counts the failed cost.
		std::vector<std::array<double, 4>> edge_details;
		double planned_length = 0.0;  // m
		if (has_tour)
		{
			edge_details = MeasureTourEdgePaths(this->model, this->group_name, "tool0", solution.edge_paths, solution.edge_used_ompl);
			for (size_t edge_index = 0; edge_index < edge_details.size(); ++edge_index)
			{
				const bool is_failed = edge_details[edge_index][0] < 0.0;
				planned_length += is_failed ? settings.tour_settings.failed_edge_cost : edge_details[edge_index][0];
			}
		}
		const double smallest_margin = optimizer.computeSmallestJointMargin(tour_poses);
		const double seconds = get_elapsed_seconds();
		// How far the camera strays from the straight line between consecutive viewpoints on the path that is run, measured on the planned edges.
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
		if (has_tour)
			RCLCPP_INFO(this->get_logger(), "Done. Object abs (%.4f, %.4f, %.4f) m -- reaches all %d poses, planned length %.3f m (%d failed edges), %d reconfigurations, smallest joint margin %.2f deg beyond the hard limit (%.1f s).", object_position.x(), object_position.y(), object_position.z(), num_viewpoints, planned_length, solution.num_failed_edges, solution.num_reconfigurations, smallest_margin * degrees_per_radian, seconds);
		if (has_tour)
		{
			optimizer.logReconfigurationCauses(solution);
		}
		else
			RCLCPP_WARN(this->get_logger(), "Done. Object abs (%.4f, %.4f, %.4f) m -- reaches only %d/%d poses (%.1f s).", object_position.x(), object_position.y(), object_position.z(), std::max(0, solution.placement_ik.num_reached), num_viewpoints, seconds);

		Json::Value result_json;
		result_json["ok"] = has_tour;
		result_json["num_reachable"] = std::max(0, solution.placement_ik.num_reached);
		result_json["num_total"] = num_viewpoints;
		result_json["x"] = object_position.x();
		result_json["y"] = object_position.y();
		result_json["z"] = object_position.z();
		result_json["planned_travel_m"] = has_tour ? planned_length : -1.0;
		double camera_travel = 0.0;  // m
		for (const double edge_length : MeasureTourEdgeCameraLengths(this->model, this->group_name, "tool0", solution.edge_paths))
			camera_travel += std::max(edge_length, 0.0);
		result_json["camera_travel_m"] = has_tour ? camera_travel : -1.0;
		result_json["straight_tour_cost_m"] = solution.tour_length;
		result_json["failed_edges"] = solution.num_failed_edges;
		result_json["reconfigurations"] = solution.num_reconfigurations;
		result_json["smallest_joint_margin_deg"] = smallest_margin * degrees_per_radian;
		result_json["search_seconds"] = search_seconds;
		result_json["seconds"] = seconds;
		for (int viewpoint : solution.order)
			result_json["tour_order"].append(viewpoint);
		for (const std::array<double, 4>& edge : edge_details)
		{
			result_json["edge_planned_length_m"].append(edge[0]);
			result_json["edge_camera_position_deviation_m"].append(edge[1]);
			result_json["edge_camera_orientation_deviation_deg"].append(edge[2] * degrees_per_radian);
			result_json["edge_used_ompl"].append(edge[3] > 0.5);
		}
		// The tour leaves home and returns to it, so edge i joins pose i and pose i + 1.
		std::vector<Joints> poses_from_home_to_home = {this->home_pose};
		poses_from_home_to_home.insert(poses_from_home_to_home.end(), tour_poses.begin(), tour_poses.end());
		poses_from_home_to_home.push_back(this->home_pose);
		for (const Joints& pose : poses_from_home_to_home)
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
		// Second tour kept: the fewest-reconfiguration one, now the same rule as the tour above.
		if (fewest_solution.placement_ik.num_reached == num_viewpoints)
		{
			double fewest_planned_length = 0.0;  // m
			for (const std::array<double, 4>& edge : MeasureTourEdgePaths(this->model, this->group_name, "tool0", fewest_solution.edge_paths, fewest_solution.edge_used_ompl))
				fewest_planned_length += edge[0] < 0.0 ? settings.tour_settings.failed_edge_cost : edge[0];
			Json::Value& fewest_json = result_json["fewest_reconfigurations"];
			fewest_json["reconfigurations"] = fewest_solution.num_reconfigurations;
			fewest_json["planned_travel_m"] = fewest_planned_length;
			double fewest_camera_travel = 0.0;  // m
			for (const double edge_length : MeasureTourEdgeCameraLengths(this->model, this->group_name, "tool0", fewest_solution.edge_paths))
				fewest_camera_travel += std::max(edge_length, 0.0);
			fewest_json["camera_travel_m"] = fewest_camera_travel;
			fewest_json["failed_edges"] = fewest_solution.num_failed_edges;
			fewest_json["x"] = fewest_solution.placement_ik.object_position.x();
			fewest_json["y"] = fewest_solution.placement_ik.object_position.y();
			fewest_json["z"] = fewest_solution.placement_ik.object_position.z();
			for (int viewpoint : fewest_solution.order)
				fewest_json["tour_order"].append(viewpoint);
			std::vector<Joints> fewest_poses_from_home_to_home = {this->home_pose};
			const std::vector<Joints> fewest_tour_poses = optimizer.getPosesInTourOrder(fewest_solution.placement_ik, fewest_solution.order);
			fewest_poses_from_home_to_home.insert(fewest_poses_from_home_to_home.end(), fewest_tour_poses.begin(), fewest_tour_poses.end());
			fewest_poses_from_home_to_home.push_back(this->home_pose);
			for (const Joints& pose : fewest_poses_from_home_to_home)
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
			RCLCPP_INFO(this->get_logger(), "Fewest-reconfiguration tour: %d reconfigurations, planned length %.3f m", fewest_solution.num_reconfigurations, fewest_planned_length);
		}
		std::filesystem::create_directories(this->output_dir);
		std::ofstream(this->output_dir + "/object_gtsp_co_optimize_result.json") << result_json;
		// One file per start, so later checks need no rerun.
		char start_label[64];
		std::snprintf(start_label, sizeof(start_label), "%.3f_%.3f_%.3f", this->start_position.x(), this->start_position.y(), this->start_position.z());
		std::ofstream(this->output_dir + "/object_gtsp_co_optimize_result_" + start_label + ".json") << result_json;

		// Final markers, drawn as object_placement draws them.
		ObjectPlacementResult placement_result;
		placement_result.ok = has_tour;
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

		if (this->execute_on_robot && !has_tour)
			RCLCPP_WARN(this->get_logger(), "Not executing: the tour misses viewpoints.");
		else if (this->execute_on_robot)
			this->executeTour(solution, viewpoints, marker_publisher);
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
		this->keep_alive = this->getParameter<bool>("keep_alive", false);  // keep republishing markers for RViz
		this->execute_on_robot = this->getParameter<bool>("execute_on_robot", false);  // needs move_group running
		this->execution_planning_time = this->getParameter<double>("execution_planning_time", 5.0);
		this->execution_planning_attempts = static_cast<int>(this->getParameter<int64_t>("execution_planning_attempts", 5));
	}

	// Drives the robot through the tour along the paths the search scored.
	void executeTour(const object_gtsp_co_optimize::TourSolution& solution, const std::vector<Eigen::Isometry3d>& viewpoints, const MarkerArrayPublisher& marker_publisher)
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
		// The first edge leaves home and the last one returns to it.
		if (!this->moveToPose(move_group, this->home_pose))
		{
			RCLCPP_ERROR(this->get_logger(), "Not executing: could not reach home.");
			return;
		}
		for (size_t edge_index = 0; edge_index < edge_messages.size(); ++edge_index)
		{
			if (edge_index < solution.order.size())
			{
				const Eigen::Isometry3d target = scene_geometry::Translation(object_position) * viewpoints[static_cast<size_t>(solution.order[edge_index])];
				marker_publisher->publish(BuildCurrentTargetMarkerArray(this->now(), scene_geometry::ToPoseMsg(target)));
			}
			if (move_group->execute(edge_messages[edge_index]) != moveit::core::MoveItErrorCode::SUCCESS)
			{
				RCLCPP_ERROR(this->get_logger(), "Aborting execution: edge %zu failed to execute.", edge_index);
				return;
			}
		}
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
