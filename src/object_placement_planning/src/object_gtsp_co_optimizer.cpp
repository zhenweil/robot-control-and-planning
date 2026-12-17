
#include <mutex>
#include <cmath>
#include <limits>
#include <thread>
#include <utility>
#include <numeric>
#include <algorithm>
#include <rcutils/logging.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/kinematic_constraints/utils.h>
#include <geometric_shapes/shapes.h>
#include <ompl/util/RandomNumbers.h>
#include <random_numbers/random_numbers.h>


#include "object_placement_planning/gtsp.hpp"
#include "object_placement_planning/marker_utils.hpp"
#include "object_placement_planning/scene_geometry.hpp"
#include "object_placement_planning/manipulability.hpp"
#include "object_placement_planning/real_cost_planning.hpp"
#include "object_placement_planning/object_gtsp_co_optimizer.hpp"

namespace object_gtsp_co_optimize
{

namespace
{

// A margin blocks if its room above the clearance is under this many safe distances.
// TODO: 6 and 2 were never tuned; check other values on the hard cases.
constexpr double miss_blocking_multiple = 6.0; //TODO: this magic numbers are stupid.
constexpr double reached_blocking_multiple = 2.0;
constexpr double degrees_per_radian = 180.0 / M_PI;  // settings and logs use degrees
constexpr double joint_path_check_step_deg = 1.0;  // largest joint change between collision checks
constexpr double radians_per_degree = M_PI / 180.0;
// The camera cylinder of the robot URDF, behind the tool point along its -z.
constexpr double camera_body_length = 0.1;   // m
constexpr double camera_body_radius = 0.01;  // m
constexpr double camera_body_sample_spacing = 0.005;  // m
constexpr double smallest_move_share = 0.1;  // a shorter constrained move is not tried
constexpr double smallest_kept_share = 0.3;  // Needed: at 0, the tiny trimmed direction stalls KME (checked 2026-12-05).

// Safe distances that one KME margin unit stands for.
constexpr double joint_safe_distance = 0.05;  // rad
constexpr double stretch_safe_distance = 0.02;
constexpr double collision_safe_distance = 0.01;  // m

Joints AddToJoints(const Joints& joints, const Eigen::VectorXd& change)
{
	Joints result = joints;
	for (size_t joint_index = 0; joint_index < result.size(); ++joint_index)
		result[joint_index] += change(static_cast<Eigen::Index>(joint_index));
	return result;
}

// Grid cell of a point, cells camera_body_radius wide.
std::array<int, 3> GetGridCell(const Eigen::Vector3d& point)
{
	return {static_cast<int>(std::floor(point.x() / camera_body_radius)), static_cast<int>(std::floor(point.y() / camera_body_radius)), static_cast<int>(std::floor(point.z() / camera_body_radius))};
}

// Whether the camera body at this pose comes within its radius of a surface point.
bool IsCameraTouchingSurface(const Eigen::Isometry3d& camera, const std::map<std::array<int, 3>, std::vector<Eigen::Vector3d>>& surface_grid)
{
	for (double depth = camera_body_radius; depth <= camera_body_length; depth += camera_body_sample_spacing)
	{
		const Eigen::Vector3d body_point = camera * Eigen::Vector3d(0.0, 0.0, -depth);
		const std::array<int, 3> center_cell = GetGridCell(body_point);
		for (int x = -1; x <= 1; ++x)
			for (int y = -1; y <= 1; ++y)
				for (int z = -1; z <= 1; ++z)
				{
					const auto found = surface_grid.find({center_cell[0] + x, center_cell[1] + y, center_cell[2] + z});
					if (found == surface_grid.end())
						continue;
					for (const Eigen::Vector3d& surface_point : found->second)
						if ((surface_point - body_point).squaredNorm() < camera_body_radius * camera_body_radius)
							return true;
				}
	}
	return false;
}

bool IsCameraObjectBreak(const std::string& break_reason)
{
	return break_reason.find("camera - object") != std::string::npos || break_reason.find("object - camera") != std::string::npos;
}

double GetLargestJointChange(const Joints& from, const Joints& to)
{
	double largest_change = 0.0;
	for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
		largest_change = std::max(largest_change, std::abs(to[joint_index] - from[joint_index]));
	return largest_change;
}

// Projector onto the arm's self-motion: joint moves that keep the camera still.
Eigen::MatrixXd GetSelfMotionProjector(const Eigen::MatrixXd& jacobian)
{
	const Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian, Eigen::ComputeFullV);
	const Eigen::VectorXd& singular_values = svd.singularValues();
	const double tolerance = 1e-6 * std::max(1.0, singular_values.size() > 0 ? singular_values[0] : 0.0);
	const Eigen::Index rank = (singular_values.array() > tolerance).count();
	const Eigen::MatrixXd null_basis = svd.matrixV().rightCols(jacobian.cols() - rank);
	return null_basis * null_basis.transpose();
}

int FindPoseIndex(const std::vector<Joints>& ik_pose_candidates, const Joints& pose)
{
	for (size_t candidate_index = 0; candidate_index < ik_pose_candidates.size(); ++candidate_index)
		if (ik_pose_candidates[candidate_index] == pose)
			return static_cast<int>(candidate_index);
	return 0;
}

// Turntable and stand from the planning scene, drawn at their offset from the object mesh.
std::vector<visualization_msgs::msg::Marker> GetTurntableMarkers(const planning_scene_monitor::PlanningSceneMonitorPtr& scene, const Eigen::Isometry3d& mesh_pose, const rclcpp::Time& stamp)
{
	std::vector<visualization_msgs::msg::Marker> markers;
	planning_scene_monitor::LockedPlanningSceneRO locked_scene(scene);
	const collision_detection::World::ObjectConstPtr object = locked_scene->getWorld()->getObject("object");
	const collision_detection::World::ObjectConstPtr turntable = locked_scene->getWorld()->getObject("turntable");
	if (!object || !turntable || object->global_shape_poses_.empty())
		return markers;
	for (size_t shape_index = 0; shape_index < turntable->shapes_.size(); ++shape_index)
	{
		const shapes::Cylinder* cylinder = dynamic_cast<const shapes::Cylinder*>(turntable->shapes_[shape_index].get());
		if (!cylinder)
			continue;
		// Drawn only above the ground (the mounting surface top, z = 0); the stand runs on below it.
		Eigen::Isometry3d shape_pose = mesh_pose * object->global_shape_poses_[0].inverse() * turntable->global_shape_poses_[shape_index];
		const double top_height = shape_pose.translation().z() + 0.5 * cylinder->length;
		const double bottom_height = std::max(0.0, shape_pose.translation().z() - 0.5 * cylinder->length);
		if (top_height <= bottom_height)
			continue;
		shape_pose.translation().z() = 0.5 * (top_height + bottom_height);
		visualization_msgs::msg::Marker marker = marker_utils::MakeMarker("object_placement_turntable", visualization_msgs::msg::Marker::CYLINDER, stamp, static_cast<int>(shape_index));
		marker.pose = scene_geometry::ToPoseMsg(shape_pose);
		marker.scale.x = marker.scale.y = 2.0 * cylinder->radius;
		marker.scale.z = top_height - bottom_height;
		marker.color = marker_utils::Rgba(0.5f, 0.5f, 0.5f, 0.8f);
		markers.push_back(marker);
	}
	return markers;
}

}  // namespace

Optimizer::Optimizer(rclcpp::Node::SharedPtr node, moveit::core::RobotModelConstPtr model, planning_scene_monitor::PlanningSceneMonitorPtr scene, const std::string& group_name, std::vector<Eigen::Isometry3d> viewpoints, const Eigen::Matrix3d& object_rotation, Joints home_pose, Settings settings, ProgressDisplay progress_display)
	: node(std::move(node)), model(std::move(model)), scene(std::move(scene)), home_pose(std::move(home_pose)), settings(std::move(settings)), viewpoints(std::move(viewpoints)), object_rotation(object_rotation), progress_display(std::move(progress_display))
{
	// OMPL takes its seed once, before its first use in the process.
	static std::once_flag seed_ompl_once;
	std::call_once(seed_ompl_once, [&]() { ompl::RNG::setSeed(static_cast<std::uint_fast32_t>(std::max(1, this->settings.ik_settings.random_ik_seed))); });
	this->state = std::make_unique<moveit::core::RobotState>(this->model);
	this->state->setToDefaultValues();
	this->group = this->state->getJointModelGroup(group_name);
	this->tool = this->model->getLinkModel("tool0");
	this->camera_links = closest_ik::GetCameraLinks(this->tool);
	SetJointSpeedLimits(this->model, group_name, this->settings.tour_settings.edge_weights);
	this->counted_joints = joint_travel::AllJoints(static_cast<int>(this->home_pose.size()) - 1);  // the last joint only spins the camera
	this->num_threads = std::max(1u, std::min(std::thread::hardware_concurrency(), static_cast<unsigned int>(this->viewpoints.size())));
	random_numbers::RandomNumberGenerator extra_ik_start_rng(static_cast<uint32_t>(this->settings.ik_settings.random_ik_seed));
	moveit::core::RobotState extra_ik_start_state(*this->state);
	for (int start_index = 0; start_index < this->settings.tour_settings.num_extra_ik_starts_for_gtsp; ++start_index)
	{
		Joints extra_ik_start;
		extra_ik_start_state.setToRandomPositions(this->group, extra_ik_start_rng);
		extra_ik_start_state.copyJointGroupPositions(this->group, extra_ik_start);
		this->extra_ik_starts_for_gtsp.push_back(extra_ik_start);
	}
}

// ---------------------------------------------------------------- Descent

TourSolution Optimizer::runDescent(const Eigen::Vector3d& start)
{
	this->start_time = std::chrono::steady_clock::now();
	const Eigen::Vector3d clamped_start = this->clampToSearchBox(start);
	// Solve exact IK and closest IK, and run GTSP. 
	TourSolution solution = this->solveTourAtPosition(clamped_start, std::vector<Joints>(this->viewpoints.size(), this->home_pose), {}, {});
	this->object_trail.assign(1, clamped_start);
	this->last_kept_move_direction = Eigen::Vector3d::Zero();
	this->publishProgressMarkers(solution.placement_ik, solution.order, Eigen::Vector3d::Zero());
	this->logTourSolution("start", solution);
	TourSolution best_solution = solution;
	int best_iteration = 0;
	int last_iteration = 0;
	const MethodSwitches& switches = this->settings.method_switches;
	bool object_frozen = switches.freeze_object;
	std::vector<double> best_costs;  // per iteration since all were reached
	int most_reached = solution.placement_ik.num_reached;
	int iterations_without_more_reached = 0;
	for (int iteration = 1; iteration <= this->settings.descent_limits.max_iterations && rclcpp::ok() && std::chrono::duration<double>(std::chrono::steady_clock::now() - this->start_time).count() < this->settings.descent_limits.time_budget; ++iteration)
	{
		last_iteration = iteration;
		bool any_step_kept = false; // If there is nothing left to improve, stop iteration.
		if (!object_frozen)
			any_step_kept = this->runKmeReachStep(solution, iteration) || any_step_kept;
		if (switches.freeze_object_when_reached && !object_frozen && this->isAllReached(solution.placement_ik))
		{
			object_frozen = true;
			RCLCPP_INFO(this->node->get_logger(), "iteration %d: all reached; object frozen at abs (%.4f, %.4f, %.4f)", iteration, solution.placement_ik.object_position.x(), solution.placement_ik.object_position.y(), solution.placement_ik.object_position.z());
		}
		if (switches.use_slide)
			any_step_kept = this->runPoseSlideStep(solution, iteration) || any_step_kept;
		const bool is_retrying_misses = object_frozen && !this->isAllReached(solution.placement_ik);
		if (is_retrying_misses)
			any_step_kept = this->retryIkOfMisses(solution, iteration) || any_step_kept;
		if (switches.use_cpd && !object_frozen && (switches.use_cpd_before_reached || this->isAllReached(solution.placement_ik)))
			any_step_kept = this->runCpdStep(solution, iteration) || any_step_kept;
		if (HasMoreReachedOrLowerCost(solution, best_solution))
		{
			best_solution = solution;
			best_iteration = iteration;
		}
		// A frozen object with misses keeps retrying their IK until the budget ends.
		if (!any_step_kept && !is_retrying_misses)
			break;
		const int reach_window = this->settings.descent_limits.stop_reach_after_iterations;
		iterations_without_more_reached = solution.placement_ik.num_reached > most_reached ? 0 : iterations_without_more_reached + 1;
		most_reached = std::max(most_reached, solution.placement_ik.num_reached);
		if (reach_window > 0 && !switches.freeze_object && !this->isAllReached(solution.placement_ik) && iterations_without_more_reached >= reach_window)
		{
			RCLCPP_INFO(this->node->get_logger(), "iteration %d: no viewpoint newly reached over %d iterations; descent stops", iteration, reach_window);
			break;
		}
		const int window = this->settings.descent_limits.stop_after_iterations;
		if (window <= 0 || switches.freeze_object || !this->isAllReached(solution.placement_ik))
			continue;
		best_costs.push_back(best_costs.empty() ? solution.total_cost : std::min(best_costs.back(), solution.total_cost));
		if (static_cast<int>(best_costs.size()) <= window)
			continue;
		const double earlier_cost = best_costs[best_costs.size() - 1 - static_cast<size_t>(window)];
		if (earlier_cost - best_costs.back() >= this->settings.descent_limits.stop_min_gain * earlier_cost)
			continue;
		RCLCPP_INFO(this->node->get_logger(), "iteration %d: little gain over %d iterations; descent stops", iteration, window);
		break;
	}
	if (best_iteration != last_iteration)
		RCLCPP_INFO(this->node->get_logger(), "best of the descent came at iteration %d of %d", best_iteration, last_iteration);
	// KME on reconfigurations can lose viewpoints, so the best may come before it within an iteration.
	if (HasMoreReachedOrLowerCost(this->best_scored_solution, best_solution))
	{
		RCLCPP_INFO(this->node->get_logger(), "best of the descent came before KME on reconfigurations: reached %d vs %d at the end of iterations", this->best_scored_solution.placement_ik.num_reached, best_solution.placement_ik.num_reached);
		best_solution = this->best_scored_solution;
	}
	this->logTourSolution("end", best_solution);
	if (!this->isAllReached(best_solution.placement_ik))
		this->logReachTimes("never reached all");
	RCLCPP_INFO(this->node->get_logger(), "time (s): descent %.2f, IK %.2f, TSP %.2f, line checks %.2f, detours %.2f, of which OMPL %.2f (%d tries, %d failed, longest success %.2f)", std::chrono::duration<double>(std::chrono::steady_clock::now() - this->start_time).count(), this->ik_seconds, this->tsp_seconds, this->line_check_seconds, this->detour_seconds, this->ompl_seconds, this->num_ompl_tries, this->num_ompl_failures, this->longest_ompl_success_seconds);
	this->logMissedViewpoints(best_solution.placement_ik);
	return best_solution;
}

// Reach step and KME on misses; once all are reached, KME on reconfigurations.
bool Optimizer::runKmeReachStep(TourSolution& solution, int iteration)
{
	const MethodSwitches& switches = this->settings.method_switches;
	bool moved = false;
	Eigen::Vector3d kept_reach_direction = Eigen::Vector3d::Zero();
	if (!this->isAllReached(solution.placement_ik))
		moved = this->moveTowardMisses(solution, kept_reach_direction, iteration);
	if (switches.use_kme && !this->isAllReached(solution.placement_ik))
		moved = this->expandMarginsOfMisses(solution, this->settings.step_sizes.initial_step, kept_reach_direction, iteration) || moved;
	// Reach and KME change IK only; the tour is scored once here.
	if (moved)
	{
		// Viewpoint order only once all are reached.
		solution = this->refinePosesAndScore(solution);
		if (switches.use_tour_before_reached || this->isAllReached(solution.placement_ik))
		{
			if (this->isAllReached(solution.placement_ik))
				this->logReachTimes("all reached");
			solution = this->improveTourForPlacement(solution.placement_ik, solution.order);
		}
		this->logTourSolution("iteration " + std::to_string(iteration) + " reach/KME kept, tour scored", solution);
	}
	// KME on reconfigurations may lose viewpoints, so the state before it may be the best.
	if (HasMoreReachedOrLowerCost(solution, this->best_scored_solution))
		this->best_scored_solution = solution;
	if (switches.use_kme && !switches.freeze_object_when_reached && (switches.use_room_before_reached || this->isAllReached(solution.placement_ik)) && solution.num_reconfigurations > 0)
		moved = this->expandMarginsOfReconfigurations(solution, iteration) || moved;
	if (switches.use_reconfiguration_slide && this->isAllReached(solution.placement_ik) && solution.num_reconfigurations + solution.num_blocked_edges > 0)
		moved = this->runReconfigurationSlideStep(solution, iteration) || moved;
	return moved;
}

// Object step along the mean miss error; kept if more are reached, or as many with the gap sum not larger.
bool Optimizer::moveTowardMisses(TourSolution& solution, Eigen::Vector3d& kept_direction, int iteration)
{
	const std::chrono::steady_clock::time_point direction_start = std::chrono::steady_clock::now();
	const Eigen::Vector3d reach_move = this->computeMoveTowardMisses(solution.placement_ik);
	this->reach_direction_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - direction_start).count();
	if (reach_move.norm() < 1e-12)
		return false;
	const Eigen::Vector3d direction = this->trimAgainstLastKeptMove(reach_move.normalized());
	if (direction.isZero())
		return false;
	double step = this->settings.step_sizes.initial_step;

	// Start reach step with 2cm step size. If rejected, half the step size.
	for (int attempt = 0; attempt < this->settings.step_sizes.max_line_search_tries && step >= this->settings.step_sizes.min_step; ++attempt, step *= 0.5)
	{
		const PlacementIkSolutions all_viewpoint_ik_after_move = this->solveIkForAllViewpoints(this->clampToSearchBox(solution.placement_ik.object_position + step * direction), this->convertIkSolutionsToVectorOfJoints(solution.placement_ik), {});
		const bool reaches_more = all_viewpoint_ik_after_move.num_reached > solution.placement_ik.num_reached;
		const bool same_reach_gaps_not_larger = all_viewpoint_ik_after_move.num_reached == solution.placement_ik.num_reached && all_viewpoint_ik_after_move.gap_sum <= solution.placement_ik.gap_sum;
		const bool kept = reaches_more || same_reach_gaps_not_larger;
		RCLCPP_INFO(this->node->get_logger(), "iteration %d reach: step %.4f m -> abs (%.4f, %.4f, %.4f)  reached %d/%zu  gap sum %.4f m vs %.4f%s", iteration, step, all_viewpoint_ik_after_move.object_position.x(), all_viewpoint_ik_after_move.object_position.y(), all_viewpoint_ik_after_move.object_position.z(), all_viewpoint_ik_after_move.num_reached, this->viewpoints.size(), all_viewpoint_ik_after_move.gap_sum, solution.placement_ik.gap_sum, kept ? "  <-- kept" : "");
		if (!kept)
			continue;
		solution.placement_ik = all_viewpoint_ik_after_move;
		this->recordObjectMove(solution, direction);
		kept_direction = direction;
		return true;
	}
	return false;
}

// KME on misses: kept if misses gain reach or margin, losing few.
bool Optimizer::expandMarginsOfMisses(TourSolution& solution, double object_step_size, const Eigen::Vector3d& kept_reach_direction, int iteration)
{
	const std::vector<size_t> missed_viewpoints = this->getMissedViewpointIndices(solution.placement_ik);
	if (missed_viewpoints.empty())
		return false;
	const std::chrono::steady_clock::time_point margin_start = std::chrono::steady_clock::now();
	std::vector<room_margins::Margin> margins_before = this->getMarginsOfViewpoints(solution.placement_ik, missed_viewpoints, miss_blocking_multiple);
	// The broken edges between reached viewpoints are freed in the same move.
	std::vector<std::pair<size_t, Joints>> break_poses;
	if (this->settings.method_switches.use_reach_frees_broken_edges)
	{
		break_poses = this->getBreakPosesOfReconfigurations(solution);
		const std::vector<room_margins::Margin> break_margins = this->getMarginsOfBreakPoses(break_poses, miss_blocking_multiple);
		margins_before.insert(margins_before.end(), break_margins.begin(), break_margins.end());
	}
	std::vector<JumpStep> jump_steps;
	if (this->settings.method_switches.use_reach_frees_broken_edges && this->settings.method_switches.use_jump_turn_margin)
	{
		jump_steps = this->getJumpStepsOfReconfigurations(solution);
		const std::vector<room_margins::Margin> jump_margins = this->getMarginsOfJumpSteps(jump_steps, Eigen::Vector3d::Zero());
		margins_before.insert(margins_before.end(), jump_margins.begin(), jump_margins.end());
	}
	this->miss_margin_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - margin_start).count();
	const double smooth_minimum_before = room_margins::SmoothMinimum(margins_before);
	for (int attempt = 0; attempt < this->settings.step_sizes.max_line_search_tries && object_step_size >= this->settings.step_sizes.min_step; ++attempt, object_step_size *= 0.5)
	{
		bool reached_viewpoint_margins_protected = false;
		const std::chrono::steady_clock::time_point kme_start = std::chrono::steady_clock::now();
		Eigen::Vector3d direction = this->trimAgainstLastKeptMove(this->computeKmeDirection(solution.placement_ik, margins_before, object_step_size, reached_viewpoint_margins_protected));
		this->miss_margin_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - kme_start).count();
		if (direction.isZero())
			return false;
		// Don't undo this iteration's reach move.
		const double against_reach = direction.dot(kept_reach_direction);
		if (against_reach < 0.0)
		{
			const Eigen::Vector3d kept_part = direction - against_reach * kept_reach_direction;
			RCLCPP_INFO(this->node->get_logger(), "iteration %d room-then-reach: direction (%.2f, %.2f, %.2f) undoes the reach move by %.2f; %.2f left%s", iteration, direction.x(), direction.y(), direction.z(), -against_reach, kept_part.norm(), kept_part.norm() < smallest_kept_share ? ", skipped" : "");
			if (kept_part.norm() < smallest_kept_share)
				return false;
			direction = kept_part.normalized();
		}
		// New IK starts from the carried poses; the old poses are the fallback.
		const PlacementIkSolutions all_viewpoint_ik_after_move = this->solveIkForAllViewpoints(this->clampToSearchBox(solution.placement_ik.object_position + object_step_size * direction), this->carryPoses(solution.placement_ik, object_step_size * direction), this->convertIkSolutionsToVectorOfJoints(solution.placement_ik));
		// Same poses carried with the object, so before and after compare like with like.
		const std::chrono::steady_clock::time_point after_start = std::chrono::steady_clock::now();
		std::vector<room_margins::Margin> margins_after = this->getMarginsOfCarriedPoses(solution.placement_ik, missed_viewpoints, object_step_size * direction, miss_blocking_multiple);
		if (this->settings.method_switches.use_reach_frees_broken_edges)
		{
			const std::vector<room_margins::Margin> carried_break_margins = this->getMarginsOfCarriedBreakPoses(solution.placement_ik, break_poses, object_step_size * direction, miss_blocking_multiple);
			margins_after.insert(margins_after.end(), carried_break_margins.begin(), carried_break_margins.end());
		}
		const std::vector<room_margins::Margin> carried_jump_margins = this->getMarginsOfJumpSteps(jump_steps, object_step_size * direction);
		margins_after.insert(margins_after.end(), carried_jump_margins.begin(), carried_jump_margins.end());
		this->miss_margin_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - after_start).count();
		const double smooth_minimum_after = room_margins::SmoothMinimum(margins_after);
		int num_lost = 0;
		for (size_t viewpoint_index = 0; viewpoint_index < this->viewpoints.size(); ++viewpoint_index)
			num_lost += solution.placement_ik.is_reached[viewpoint_index] && !all_viewpoint_ik_after_move.is_reached[viewpoint_index] ? 1 : 0;
		const bool has_gain = all_viewpoint_ik_after_move.num_reached > solution.placement_ik.num_reached || smooth_minimum_after > smooth_minimum_before + 1e-3;
		const bool kept = this->isKmeMoveKept(solution, all_viewpoint_ik_after_move, solution.order, false, has_gain);
		RCLCPP_INFO(this->node->get_logger(), "iteration %d room-then-reach: step %.4f m -> abs (%.4f, %.4f, %.4f)  reached %d/%zu (lost %d)  misses %zu  smooth minimum margin %.2f -> %.2f floors  reached viewpoint margins protected: %s%s", iteration, object_step_size, all_viewpoint_ik_after_move.object_position.x(), all_viewpoint_ik_after_move.object_position.y(), all_viewpoint_ik_after_move.object_position.z(), all_viewpoint_ik_after_move.num_reached, this->viewpoints.size(), num_lost, missed_viewpoints.size(), smooth_minimum_before, smooth_minimum_after, reached_viewpoint_margins_protected ? "yes" : "no", kept ? "  <-- kept" : "");
		if (!kept)
			continue;
		solution.placement_ik = all_viewpoint_ik_after_move;
		this->recordObjectMove(solution, direction);
		return true;
	}
	return false;
}

// KME on reconfigurations: same keep rule; gain is fewer broken lines or farther along them.
bool Optimizer::expandMarginsOfReconfigurations(TourSolution& solution, int iteration)
{
	double object_step_size = this->settings.step_sizes.initial_step;
	const std::vector<room_margins::Margin> margins = this->getMarginsOfReconfigurations(solution, miss_blocking_multiple);
	this->logReconfigurationBreaks(solution, iteration);
	const double progress_before = this->computeBrokenLineProgress(solution);
	for (int attempt = 0; attempt < this->settings.step_sizes.max_line_search_tries && object_step_size >= this->settings.step_sizes.min_step; ++attempt, object_step_size *= 0.5)
	{
		const Eigen::Vector3d move_share = this->computeReconfigurationMove(solution.placement_ik, margins, object_step_size);
		if (move_share.isZero())
		{
			RCLCPP_INFO(this->node->get_logger(), "iteration %d reconfiguration room: step %.4f m skipped, no move keeps the reached viewpoints (%zu margins to free)", iteration, object_step_size, margins.size());
			continue;
		}
		const Eigen::Vector3d object_move = object_step_size * move_share;
		// New IK starts from the carried poses; the old poses are the fallback.
		this->is_guessing_detours = this->settings.tour_settings.detour_guess_factor > 0.0;
		TourSolution tour_after_move = this->solveTourAtPosition(solution.placement_ik.object_position + object_move, this->carryPoses(solution.placement_ik, object_move), this->convertIkSolutionsToVectorOfJoints(solution.placement_ik), solution.order);
		this->is_guessing_detours = false;
		double progress_after = 0.0;
		auto is_move_kept = [&]()
		{
			progress_after = this->computeBrokenLineProgress(tour_after_move);
			return this->isKmeMoveKept(solution, tour_after_move.placement_ik, tour_after_move.order, true, progress_after > progress_before + 1e-9);
		};
		bool kept = is_move_kept();
		const bool has_guesses = !this->guessed_edges.empty() && (!this->settings.method_switches.use_tour_before_reached || this->isAllReached(tour_after_move.placement_ik));
		this->dropGuessedEdges();
		// A move that passes on guesses must also pass on real paths.
		if (kept && has_guesses)
		{
			tour_after_move = this->improveTourForPlacement(tour_after_move.placement_ik, tour_after_move.order);
			kept = is_move_kept();
		}
		RCLCPP_INFO(this->node->get_logger(), "iteration %d reconfiguration room: step %.4f m -> abs (%.4f, %.4f, %.4f)  reached %d/%zu  reconfigurations %d vs %d  line progress %.2f -> %.2f%s", iteration, object_move.norm(), tour_after_move.placement_ik.object_position.x(), tour_after_move.placement_ik.object_position.y(), tour_after_move.placement_ik.object_position.z(), tour_after_move.placement_ik.num_reached, this->viewpoints.size(), tour_after_move.num_reconfigurations, solution.num_reconfigurations, progress_before, progress_after, kept ? "  <-- kept" : "");
		if (!kept)
			continue;
		solution = tour_after_move;
		this->recordObjectMove(solution, move_share);
		return true;
	}
	return false;
}

// Keep rule of both KME steps: few viewpoints lost, no new breaks, and some gain.
bool Optimizer::isKmeMoveKept(const TourSolution& before, const PlacementIkSolutions& placement_ik_after, const std::vector<int>& order_after, bool is_followed, bool has_gain)
{
	int num_lost = 0;
	for (size_t viewpoint_index = 0; viewpoint_index < this->viewpoints.size(); ++viewpoint_index)
		num_lost += before.placement_ik.is_reached[viewpoint_index] && !placement_ik_after.is_reached[viewpoint_index] ? 1 : 0;
	if (static_cast<double>(num_lost) > this->settings.cost_weights.allowed_reach_loss * static_cast<double>(before.placement_ik.num_reached))
		return false;
	// Breaks between viewpoints reached both before and after the move.
	auto count_breaks = [&](const PlacementIkSolutions& placement_ik, const std::vector<int>& order)
	{
		int num_breaks = 0;
		for (size_t tour_position : this->getReconfigurationEdges(placement_ik, order))
		{
			const size_t from_viewpoint = static_cast<size_t>(order[tour_position - 1]);
			const size_t to_viewpoint = static_cast<size_t>(order[tour_position]);
			const bool is_kept_edge = before.placement_ik.is_reached[from_viewpoint] && before.placement_ik.is_reached[to_viewpoint] && placement_ik_after.is_reached[from_viewpoint] && placement_ik_after.is_reached[to_viewpoint];
			num_breaks += is_kept_edge ? 1 : 0;
		}
		return num_breaks;
	};
	const int num_breaks_before = count_breaks(before.placement_ik, before.order);
	// Keep the cached paths: checking another position would clear them.
	const auto straight_paths = this->straight_path_cache;
	const auto edge_paths = this->edge_path_cache;
	const Eigen::Vector3d cache_position = this->straight_path_cache_position;
	PlacementIkSolutions followed_ik = placement_ik_after;
	if (!is_followed)
	{
		followed_ik = this->unwrapFullTurnsAlongTour(followed_ik, order_after);
		this->followTourAlongStraightCameraPaths(followed_ik, order_after);
	}
	const int num_breaks_after = count_breaks(followed_ik, order_after);
	this->straight_path_cache = straight_paths;
	this->edge_path_cache = edge_paths;
	this->straight_path_cache_position = cache_position;
	this->placeObjectAt(before.placement_ik.object_position);
	if (num_breaks_after > num_breaks_before)
		RCLCPP_INFO(this->node->get_logger(), "move rejected: it adds breaks, %d vs %d", num_breaks_after, num_breaks_before);
	return num_breaks_after <= num_breaks_before && (has_gain || num_breaks_after < num_breaks_before);
}

// Move (share of the step) freeing the broken lines, keeping reached viewpoints.
Eigen::Vector3d Optimizer::computeReconfigurationMove(const PlacementIkSolutions& placement_ik, const std::vector<room_margins::Margin>& margins, double object_step_size)
{
	if (margins.empty())
		return Eigen::Vector3d::Zero();
	std::vector<room_margins::Margin> kept_margins = this->getMarginsOfViewpoints(placement_ik, this->getReachedViewpointIndices(placement_ik), reached_blocking_multiple);
	// No reversal of the last kept move, held like a margin; not once all are reached.
	if (this->settings.method_switches.use_no_reversal && !this->last_kept_move_direction.isZero() && placement_ik.num_reached < static_cast<int>(this->viewpoints.size()))
	{
		room_margins::Margin no_reversal;
		no_reversal.floor = 1e-3;
		no_reversal.slope = this->last_kept_move_direction;
		kept_margins.push_back(no_reversal);
	}
	const Eigen::Vector3d move_share = room_margins::MostRoomMove(margins, object_step_size, kept_margins) / object_step_size;
	if (move_share.norm() >= smallest_move_share)
		return move_share;
	// No move protects the reached viewpoints; try one anyway, the IK check decides.
	if (this->settings.method_switches.use_room_tries_when_tight)
		return room_margins::MostRoomDirection(margins, object_step_size);
	return Eigen::Vector3d::Zero();
}

// Sum over broken camera lines of the share followed before breaking.
double Optimizer::computeBrokenLineProgress(const TourSolution& solution)
{
	double progress = 0.0;
	for (size_t tour_position : this->getReconfigurationEdges(solution.placement_ik, solution.order))
	{
		const Joints& from_pose = solution.placement_ik.ik_solutions[static_cast<size_t>(solution.order[tour_position - 1])].joints;
		const Joints& to_pose = solution.placement_ik.ik_solutions[static_cast<size_t>(solution.order[tour_position])].joints;
		moveit::core::RobotState path_state(*this->state);
		const Eigen::Isometry3d from_camera = this->getCameraPose(path_state, from_pose);
		const Eigen::Isometry3d to_camera = this->getCameraPose(path_state, to_pose);
		const int num_steps = this->computeNumCameraSteps((to_camera.translation() - from_camera.translation()).norm(), Eigen::Quaterniond(from_camera.rotation()).angularDistance(Eigen::Quaterniond(to_camera.rotation())));
		const std::vector<Joints> path = this->traceStraightCameraPath(path_state, from_pose, to_pose).second;
		progress += static_cast<double>(path.size() - 1) / static_cast<double>(num_steps);
	}
	return progress;
}

// Pose slides along self-motion, with the object held still.
bool Optimizer::runPoseSlideStep(TourSolution& solution, int iteration)
{
	const std::vector<Eigen::VectorXd> slides = this->computePoseSlidesDownTourLength(solution);
	const bool has_slide = std::any_of(slides.begin(), slides.end(), [](const Eigen::VectorXd& slide) { return slide.size() > 0; });
	double slide_scale = this->settings.step_sizes.initial_slide_scale_deg * radians_per_degree;
	for (int attempt = 0; attempt < this->settings.step_sizes.max_line_search_tries && has_slide; ++attempt, slide_scale *= 0.5)
	{
		// Misses did not slide and the object stayed: keep their IK.
		const TourSolution tour_after_slide = this->improveTourForPlacement(this->solveIkForAllViewpoints(solution.placement_ik.object_position, this->slideArmPoses(solution.placement_ik, slides, slide_scale), this->convertIkSolutionsToVectorOfJoints(solution.placement_ik), &solution.placement_ik), solution.order);
		const bool kept = tour_after_slide.total_cost < solution.total_cost - this->settings.step_sizes.min_slide_gain;
		RCLCPP_INFO(this->node->get_logger(), "iteration %d poses: slide scale %.2f deg  reached %d/%zu  reconfigurations %d  blocked edges %d  tour length %.1f deg  smallest margin %.2f deg  cost %.2f vs %.2f%s", iteration, slide_scale * degrees_per_radian, tour_after_slide.placement_ik.num_reached, this->viewpoints.size(), tour_after_slide.num_reconfigurations, tour_after_slide.num_blocked_edges, tour_after_slide.tour_length * degrees_per_radian, tour_after_slide.smallest_joint_margin * degrees_per_radian, tour_after_slide.total_cost, solution.total_cost, kept ? "  <-- kept" : "");
		if (!kept)
			continue;
		solution = tour_after_slide;
		return true;
	}
	return false;
}

// Swings the elbow (self-motion) of the poses at both ends of every reconfiguration and blocked edge, both ways; kept if the cost drops.
// Lives in the object-moving step, so the frozen-object refinement of the baseline never runs it. Needs a redundant arm.
bool Optimizer::runReconfigurationSlideStep(TourSolution& solution, int iteration)
{
	std::vector<Eigen::VectorXd> slides(this->viewpoints.size());
	bool has_slide = false;
	// A blocked edge counts like a reconfiguration edge.
	std::vector<size_t> slide_edges = this->getReconfigurationEdges(solution.placement_ik, solution.order);
	for (size_t blocked_edge : this->getBlockedEdges(solution.placement_ik, solution.order))
		slide_edges.push_back(blocked_edge);
	for (size_t tour_position : slide_edges)
	{
		for (size_t end_position : {tour_position - 1, tour_position})
		{
			const size_t viewpoint_index = static_cast<size_t>(solution.order[end_position]);
			if (!solution.placement_ik.is_reached[viewpoint_index])
				continue;
			const Eigen::MatrixXd jacobian = closest_ik::GetToolJacobian(*this->state, this->group, this->tool, solution.placement_ik.ik_solutions[viewpoint_index].joints, this->settings.ik_settings.exact_solve_settings.ignore_roll);
			const Eigen::MatrixXd projector = GetSelfMotionProjector(jacobian);
			Eigen::Index widest_column = 0;
			const double widest_norm = projector.colwise().norm().maxCoeff(&widest_column);
			if (widest_norm < 1e-6)
				continue;
			slides[viewpoint_index] = projector.col(widest_column) / widest_norm;
			has_slide = true;
		}
	}
	double slide_scale = this->settings.step_sizes.initial_slide_scale_deg * radians_per_degree;
	for (int attempt = 0; attempt < this->settings.step_sizes.max_line_search_tries && has_slide; ++attempt, slide_scale *= 0.5)
	{
		for (const double sign : {1.0, -1.0})
		{
			std::vector<Eigen::VectorXd> signed_slides = slides;
			for (Eigen::VectorXd& slide : signed_slides)
				slide *= sign;
			TourSolution tour_after_slide = solution;
			tour_after_slide.placement_ik = this->solveIkForAllViewpoints(solution.placement_ik.object_position, this->slideArmPoses(solution.placement_ik, signed_slides, slide_scale), this->convertIkSolutionsToVectorOfJoints(solution.placement_ik), &solution.placement_ik);
			tour_after_slide = this->refinePosesAndScore(tour_after_slide);
			const bool kept = tour_after_slide.placement_ik.num_reached >= solution.placement_ik.num_reached && tour_after_slide.total_cost < solution.total_cost - this->settings.step_sizes.min_slide_gain;
			RCLCPP_INFO(this->node->get_logger(), "iteration %d reconfiguration slide: scale %.2f deg  direction %+.0f  reached %d/%zu  reconfigurations %d vs %d  blocked edges %d  cost %.2f vs %.2f%s", iteration, slide_scale * degrees_per_radian, sign, tour_after_slide.placement_ik.num_reached, this->viewpoints.size(), tour_after_slide.num_reconfigurations, solution.num_reconfigurations, tour_after_slide.num_blocked_edges, tour_after_slide.total_cost, solution.total_cost, kept ? "  <-- kept" : "");
			if (!kept)
				continue;
			solution = tour_after_slide;
			return true;
		}
	}
	return false;
}

// Frozen object: new random IK starts for the misses at the same position; kept if more are reached.
bool Optimizer::retryIkOfMisses(TourSolution& solution, int iteration)
{
	++this->ik_retry_count;
	const TourSolution retried = this->solveTourAtPosition(solution.placement_ik.object_position, this->convertIkSolutionsToVectorOfJoints(solution.placement_ik), {}, solution.order);
	const bool kept = retried.placement_ik.num_reached > solution.placement_ik.num_reached;
	RCLCPP_INFO(this->node->get_logger(), "iteration %d IK retry %d at the frozen position: reached %d/%zu vs %d%s", iteration, this->ik_retry_count, retried.placement_ik.num_reached, this->viewpoints.size(), solution.placement_ik.num_reached, kept ? "  <-- kept" : "");
	if (!kept)
		return false;
	solution = retried;
	return true;
}

// CPD: one object step down the tour length, no line search. The direction drops the part against the last kept move, the
// step comes from a parabola through the carried-pose tour length, and the single solve is kept if it adds no reconfiguration,
// loses no viewpoint and lowers the cost.
bool Optimizer::runCpdStep(TourSolution& solution, int iteration)
{
	const Eigen::Vector3d direction = this->trimAgainstLastKeptMove(this->computeCpdDirection(solution));
	if (direction.isZero())
		return false;
	const double object_step_size = this->computeCpdStepSize(solution, direction);
	if (object_step_size <= 0.0)
		return false;
	this->is_guessing_detours = this->settings.tour_settings.detour_guess_factor > 0.0;
	TourSolution tour_after_move = this->solveTourAtPosition(solution.placement_ik.object_position + object_step_size * direction, this->carryPoses(solution.placement_ik, object_step_size * direction), this->convertIkSolutionsToVectorOfJoints(solution.placement_ik), solution.order);
	this->is_guessing_detours = false;
	auto is_move_kept = [&]()
	{
		const bool adds_reconfiguration = this->settings.method_switches.use_kme && this->isAllReached(solution.placement_ik) && tour_after_move.num_reconfigurations > solution.num_reconfigurations;
		// CPD never gives up a reached viewpoint; reach belongs to KME.
		const bool loses_viewpoint = tour_after_move.placement_ik.num_reached < solution.placement_ik.num_reached;
		return tour_after_move.total_cost < solution.total_cost - 1e-9 && !adds_reconfiguration && !loses_viewpoint;
	};
	bool kept = is_move_kept();
	const bool has_guesses = !this->guessed_edges.empty() && (!this->settings.method_switches.use_tour_before_reached || this->isAllReached(tour_after_move.placement_ik));
	this->dropGuessedEdges();
	// A move that passes on guesses must also pass on real paths.
	if (kept && has_guesses)
	{
		const double guessed_cost = tour_after_move.total_cost;
		tour_after_move = this->improveTourForPlacement(tour_after_move.placement_ik, tour_after_move.order);
		kept = is_move_kept();
		RCLCPP_INFO(this->node->get_logger(), "guessed move checked: cost %.2f guessed, %.2f real%s", guessed_cost, tour_after_move.total_cost, kept ? "" : ", rejected");
	}
	RCLCPP_INFO(this->node->get_logger(), "iteration %d tour: step %.4f m -> abs (%.4f, %.4f, %.4f)  reached %d/%zu  gap sum %.4f m  reconfigurations %d  blocked edges %d  tour length %.1f deg  smallest margin %.2f deg  cost %.2f vs %.2f%s", iteration, object_step_size, tour_after_move.placement_ik.object_position.x(), tour_after_move.placement_ik.object_position.y(), tour_after_move.placement_ik.object_position.z(), tour_after_move.placement_ik.num_reached, this->viewpoints.size(), tour_after_move.placement_ik.gap_sum, tour_after_move.num_reconfigurations, tour_after_move.num_blocked_edges, tour_after_move.tour_length * degrees_per_radian, tour_after_move.smallest_joint_margin * degrees_per_radian, tour_after_move.total_cost, solution.total_cost, kept ? "  <-- kept" : "");
	if (!kept)
		return false;
	solution = tour_after_move;
	this->recordObjectMove(solution, direction);
	return true;
}

// Object step along a direction from a parabola through the joint travel of the carried poses at three small moves; zero if
// no gain is predicted. Joint arithmetic only: no IK, no collision checks.
double Optimizer::computeCpdStepSize(const TourSolution& solution, const Eigen::Vector3d& direction)
{
	const double probe = 0.25 * this->settings.step_sizes.cpd_max_step;
	const auto get_carried_travel = [&](double distance)
	{
		const std::vector<Joints> carried_poses = this->carryPoses(solution.placement_ik, distance * direction);
		std::vector<Joints> tour_poses;
		for (int viewpoint : solution.order)
			tour_poses.push_back(carried_poses[static_cast<size_t>(viewpoint)]);
		return joint_travel::TravelCost(tour_poses, this->settings.tour_settings.edge_weights, this->counted_joints);
	};
	const double travel_here = get_carried_travel(0.0);
	const double travel_near = get_carried_travel(probe);
	const double travel_far = get_carried_travel(2.0 * probe);
	const double slope = (-3.0 * travel_here + 4.0 * travel_near - travel_far) / (2.0 * probe);
	const double curvature = (travel_far - 2.0 * travel_near + travel_here) / (probe * probe);
	if (slope >= 0.0)
		return 0.0;
	if (curvature <= 0.0)
		return this->settings.step_sizes.cpd_max_step;
	const double minimum_step = -slope / curvature;
	if (minimum_step < this->settings.step_sizes.min_step)
		return 0.0;
	return std::min(minimum_step, this->settings.step_sizes.cpd_max_step);
}

// The part of a move direction that does not point against the last kept move; zero if less than smallest_kept_share is left.
Eigen::Vector3d Optimizer::trimAgainstLastKeptMove(const Eigen::Vector3d& direction) const
{
	if (!this->settings.method_switches.use_no_reversal || this->last_kept_move_direction.isZero())
		return direction;
	const double against_last_move = direction.dot(this->last_kept_move_direction);
	if (against_last_move >= 0.0)
		return direction;
	const Eigen::Vector3d kept_part = direction - against_last_move * this->last_kept_move_direction;
	if (kept_part.norm() < smallest_kept_share)
		return Eigen::Vector3d::Zero();
	return kept_part.normalized();
}

void Optimizer::recordObjectMove(const TourSolution& solution, const Eigen::Vector3d& direction)
{
	this->object_trail.push_back(solution.placement_ik.object_position);
	if (direction.norm() > 1e-12)
		this->last_kept_move_direction = direction.normalized();
	this->publishProgressMarkers(solution.placement_ik, solution.order, direction);
}

// ---------------------------------------------------------------- Tour scoring

TourSolution Optimizer::solveTourAtPosition(const Eigen::Vector3d& object_position, const std::vector<Joints>& start_poses, const std::vector<Joints>& fallback_start_poses, const std::vector<int>& order)
{
	const Eigen::Vector3d object_position_in_search_box = this->clampToSearchBox(object_position);
	const PlacementIkSolutions all_viewpoint_ik = this->solveIkForAllViewpoints(object_position_in_search_box, start_poses, fallback_start_poses);
	return this->improveTourForPlacement(all_viewpoint_ik, order);
}

TourSolution Optimizer::improveTourForPlacement(const PlacementIkSolutions& placement_ik, const std::vector<int>& order)
{
	TourSolution solution;
	solution.placement_ik = placement_ik;
	solution.order = order;
	return this->runGtspAndScore(solution);
}

// Scores the given order and a GTSP reorder; keeps the better.
TourSolution Optimizer::runGtspAndScore(const TourSolution& solution)
{
	// Unless switched on, no GTSP until all are reached; the order stays as given.
	if (!this->settings.method_switches.use_tour_before_reached && !this->isAllReached(solution.placement_ik))
		return this->refinePosesAndScore(solution);
	TourSolution given = solution;
	// No order yet: an empty tour would score as free.
	if (given.order.empty())
		given.order = this->reorderTourWithGtsp(given.placement_ik, {});
	TourSolution reordered = given;
	const TourSolution solution_in_given_order = this->refinePosesAndScore(given);
	reordered.order = this->reorderTourWithGtsp(reordered.placement_ik, reordered.order);
	const TourSolution solution_in_gtsp_order = this->refinePosesAndScore(reordered);
	const bool reaches_more = solution_in_gtsp_order.placement_ik.num_reached > solution_in_given_order.placement_ik.num_reached;
	const bool cheaper = solution_in_gtsp_order.placement_ik.num_reached == solution_in_given_order.placement_ik.num_reached && solution_in_gtsp_order.total_cost < solution_in_given_order.total_cost;
	if (reaches_more || cheaper)
		return solution_in_gtsp_order;
	return solution_in_given_order;
}

TourSolution Optimizer::refinePosesAndScore(const TourSolution& solution)
{
	TourSolution refined_solution = solution;
	refined_solution.placement_ik = this->unwrapFullTurnsAlongTour(refined_solution.placement_ik, refined_solution.order);
	// Misses first: following camera paths may change poses after.
	refined_solution.placement_ik = this->solveMissedViewpointIkFromTourNeighbors(refined_solution.placement_ik, refined_solution.order);
	refined_solution.num_reconfigurations = this->followTourAlongStraightCameraPaths(refined_solution.placement_ik, refined_solution.order);
	refined_solution.num_blocked_edges = static_cast<int>(this->getBlockedEdges(refined_solution.placement_ik, refined_solution.order).size());
	// The path starts at the first viewpoint; the move from home is free.
	refined_solution.edge_paths = this->getTourEdgePaths(refined_solution.placement_ik, refined_solution.order);
	refined_solution.edge_used_ompl.clear();
	refined_solution.tour_length = 0.0;
	refined_solution.num_failed_edges = 0;
	for (size_t edge_index = 0; edge_index < refined_solution.edge_paths.size(); ++edge_index)
	{
		const std::pair<Joints, Joints> cache_key(refined_solution.placement_ik.ik_solutions[static_cast<size_t>(refined_solution.order[edge_index])].joints, refined_solution.placement_ik.ik_solutions[static_cast<size_t>(refined_solution.order[edge_index + 1])].joints);
		refined_solution.edge_used_ompl.push_back(this->straight_path_cache.at(cache_key).first ? 0 : 1);
		refined_solution.tour_length += this->computePathCost(refined_solution.edge_paths[edge_index]);
		refined_solution.num_failed_edges += refined_solution.edge_paths[edge_index].empty() ? 1 : 0;
	}
	std::vector<Joints> reached_poses;
	for (size_t viewpoint_index : this->getReachedViewpointIndices(refined_solution.placement_ik))
		reached_poses.push_back(refined_solution.placement_ik.ik_solutions[viewpoint_index].joints);
	refined_solution.smallest_joint_margin = this->computeSmallestJointMargin(reached_poses);
	const CostWeights& weights = this->settings.cost_weights;
	refined_solution.total_cost = refined_solution.tour_length + weights.gap_penalty * refined_solution.placement_ik.gap_sum;
	if (weights.through_object_charge > 0.0 && !refined_solution.order.empty())
	{
		this->findLinesThroughObject(refined_solution.placement_ik.object_position);
		for (size_t tour_position = 1; tour_position < refined_solution.order.size(); ++tour_position)
			if (this->isLineThroughObject(static_cast<size_t>(refined_solution.order[tour_position - 1]), static_cast<size_t>(refined_solution.order[tour_position])))
				refined_solution.total_cost += weights.through_object_charge;
	}
	// Guessed detours are not real paths, so such tours are not remembered.
	if (!this->is_guessing_detours && HasFewerReconfigurations(refined_solution, this->fewest_reconfigurations_solution))
		this->fewest_reconfigurations_solution = refined_solution;
	return refined_solution;
}

const TourSolution& Optimizer::getFewestReconfigurationsSolution() const
{
	return this->fewest_reconfigurations_solution;
}

bool HasMoreReachedOrLowerCost(const TourSolution& candidate, const TourSolution& incumbent)
{
	if (candidate.order.empty() || incumbent.order.empty())
		return !candidate.order.empty();
	if (candidate.placement_ik.num_reached != incumbent.placement_ik.num_reached)
		return candidate.placement_ik.num_reached > incumbent.placement_ik.num_reached;
	return candidate.total_cost < incumbent.total_cost - 1e-9;
}

bool HasFewerReconfigurations(const TourSolution& candidate, const TourSolution& incumbent)
{
	if (candidate.order.empty() || incumbent.order.empty())
		return !candidate.order.empty();
	if (candidate.placement_ik.num_reached != incumbent.placement_ik.num_reached)
		return candidate.placement_ik.num_reached > incumbent.placement_ik.num_reached;
	if (candidate.num_failed_edges != incumbent.num_failed_edges)
		return candidate.num_failed_edges < incumbent.num_failed_edges;
	if (candidate.num_reconfigurations != incumbent.num_reconfigurations)
		return candidate.num_reconfigurations < incumbent.num_reconfigurations;
	return candidate.total_cost < incumbent.total_cost - 1e-9;
}

// ---------------------------------------------------------------- Step directions

// Least-squares object move onto the misses' cameras: minus the mean position error.
Eigen::Vector3d Optimizer::computeMoveTowardMisses(const PlacementIkSolutions& placement_ik) const
{
	Eigen::Vector3d move = Eigen::Vector3d::Zero();
	int num_missed = 0;
	for (size_t viewpoint_index : this->getMissedViewpointIndices(placement_ik))
	{
		move -= placement_ik.ik_solutions[viewpoint_index].position_error;
		++num_missed;
	}
	if (num_missed == 0)
		return Eigen::Vector3d::Zero();
	return move / num_missed;
}

// Unit object direction down the tour length; poses follow by IK.
Eigen::Vector3d Optimizer::computeCpdDirection(const TourSolution& solution)
{
	const std::vector<Eigen::VectorXd> length_gradients = this->computeTourLengthGradientPerViewpoint(solution.placement_ik, solution.order);
	Eigen::Vector3d move = Eigen::Vector3d::Zero();
	for (size_t viewpoint_index = 0; viewpoint_index < this->viewpoints.size(); ++viewpoint_index)
	{
		const Eigen::MatrixXd jacobian = closest_ik::GetToolJacobian(*this->state, this->group, this->tool, solution.placement_ik.ik_solutions[viewpoint_index].joints, this->settings.ik_settings.exact_solve_settings.ignore_roll);
		const Eigen::MatrixXd joint_rate_per_object_move = scene_geometry::DampedPinv(jacobian, this->settings.ik_settings.jacobian_damping).leftCols<3>();
		move -= joint_rate_per_object_move.transpose() * length_gradients[viewpoint_index];
	}
	if (move.norm() <= 1e-12)
		return Eigen::Vector3d::Zero();
	return move.normalized();
}

// Self-motion slide per reached pose, down the tour length; largest is 1.
std::vector<Eigen::VectorXd> Optimizer::computePoseSlidesDownTourLength(const TourSolution& solution)
{
	std::vector<Eigen::VectorXd> slides(this->viewpoints.size());
	const std::vector<Eigen::VectorXd> length_gradients = this->computeTourLengthGradientPerViewpoint(solution.placement_ik, solution.order);
	double largest_slide = 0.0;
	for (size_t viewpoint_index : this->getReachedViewpointIndices(solution.placement_ik))
	{
		const Eigen::MatrixXd jacobian = closest_ik::GetToolJacobian(*this->state, this->group, this->tool, solution.placement_ik.ik_solutions[viewpoint_index].joints, this->settings.ik_settings.exact_solve_settings.ignore_roll);
		slides[viewpoint_index] = -GetSelfMotionProjector(jacobian) * length_gradients[viewpoint_index];
		largest_slide = std::max(largest_slide, slides[viewpoint_index].norm());
	}
	for (Eigen::VectorXd& slide : slides)
		if (slide.size() > 0)
			slide = largest_slide > 1e-9 ? Eigen::VectorXd(slide / largest_slide) : Eigen::VectorXd();
	return slides;
}

// Per viewpoint: gradient of the tour length with respect to its joints.
std::vector<Eigen::VectorXd> Optimizer::computeTourLengthGradientPerViewpoint(const PlacementIkSolutions& placement_ik, const std::vector<int>& order) const
{
	const Eigen::Index num_joints = static_cast<Eigen::Index>(this->home_pose.size());
	std::vector<Eigen::VectorXd> gradients(this->viewpoints.size(), Eigen::VectorXd::Zero(num_joints));
	const double delta = 1e-5;
	// The path starts at the first viewpoint, so the first edge is from its predecessor.
	for (size_t tour_position = 1; tour_position < order.size(); ++tour_position)
	{
		const size_t to_viewpoint = static_cast<size_t>(order[tour_position]);
		const Joints& from_pose = placement_ik.ik_solutions[static_cast<size_t>(order[tour_position - 1])].joints;
		// Central differences; the edge cost depends on to - from only.
		Eigen::VectorXd edge_gradient = Eigen::VectorXd::Zero(num_joints);
		Joints shifted = placement_ik.ik_solutions[to_viewpoint].joints;
		for (size_t joint_index = 0; joint_index < shifted.size(); ++joint_index)
		{
			const double value = shifted[joint_index];
			shifted[joint_index] = value + delta;
			const double cost_up = joint_travel::EdgeCost(from_pose, shifted, this->settings.tour_settings.edge_weights, this->counted_joints);
			shifted[joint_index] = value - delta;
			const double cost_down = joint_travel::EdgeCost(from_pose, shifted, this->settings.tour_settings.edge_weights, this->counted_joints);
			shifted[joint_index] = value;
			edge_gradient[static_cast<Eigen::Index>(joint_index)] = (cost_up - cost_down) / (2.0 * delta);
		}
		gradients[to_viewpoint] += edge_gradient;
		gradients[static_cast<size_t>(order[tour_position - 1])] -= edge_gradient;
	}
	return gradients;
}

std::vector<Joints> Optimizer::slideArmPoses(const PlacementIkSolutions& placement_ik, const std::vector<Eigen::VectorXd>& slides, double slide_scale) const
{
	// TODO: check if missed viewpoint needs to slide
	std::vector<Joints> slid_poses = this->convertIkSolutionsToVectorOfJoints(placement_ik);
	const double margin = this->settings.step_sizes.slide_joint_margin_deg * radians_per_degree;
	for (size_t viewpoint_index = 0; viewpoint_index < slid_poses.size(); ++viewpoint_index)
	{
		if (slides[viewpoint_index].size() == 0)
			continue;
		for (size_t joint_index = 0; joint_index < slid_poses[viewpoint_index].size(); ++joint_index)
		{
			const moveit::core::VariableBounds& bounds = this->getJointBounds(joint_index);
			double& value = slid_poses[viewpoint_index][joint_index];
			const double before = value;
			value += slide_scale * slides[viewpoint_index][static_cast<Eigen::Index>(joint_index)];
			// Stay off the limits, but never push a joint further out.
			if (bounds.position_bounded_)
				value = std::clamp(value, std::min(before, bounds.min_position_ + margin), std::max(before, bounds.max_position_ - margin));
		}
	}
	return slid_poses;
}

// Direction that most raises the margins, trimmed so reached viewpoints keep theirs if possible.
Eigen::Vector3d Optimizer::computeKmeDirection(const PlacementIkSolutions& placement_ik, const std::vector<room_margins::Margin>& margins, double object_step_size, bool& reached_viewpoint_margins_protected)
{
	reached_viewpoint_margins_protected = false;
	if (margins.empty())
		return Eigen::Vector3d::Zero();
	const Eigen::Vector3d room_direction = room_margins::MostRoomDirection(margins, object_step_size);
	if (room_direction.isZero())
		return Eigen::Vector3d::Zero();
	const std::vector<room_margins::Margin> reached_margins = this->getMarginsOfViewpoints(placement_ik, this->getReachedViewpointIndices(placement_ik), reached_blocking_multiple);
	const Eigen::Vector3d trimmed_direction = this->removePartsTighteningMargins(room_direction, reached_margins);
	reached_viewpoint_margins_protected = trimmed_direction.norm() >= smallest_kept_share;
	if (!reached_viewpoint_margins_protected)
		return room_direction;
	return trimmed_direction.normalized();
}

// Removes the parts of move that tighten any margin, repeatedly.
Eigen::Vector3d Optimizer::removePartsTighteningMargins(const Eigen::Vector3d& move, const std::vector<room_margins::Margin>& margins) const
{
	Eigen::Vector3d direction = move;
	for (int round = 0; round < 20; ++round)
	{
		bool changed = false;
		for (const room_margins::Margin& margin : margins)
		{
			const double rate = margin.slope.dot(direction);
			if (rate >= -1e-12 || margin.slope.squaredNorm() < 1e-24)
				continue;
			direction -= rate / margin.slope.squaredNorm() * margin.slope;
			changed = true;
		}
		if (!changed)
			break;
	}
	return direction;
}

// ---------------------------------------------------------------- KME margins

// Joint-limit, stretch and collision margins of one pose that are near blocking.
// TODO: counting flaw: the blocking window changes which margins count before vs after a move.
std::vector<room_margins::Margin> Optimizer::getMarginsOfPose(moveit::core::RobotState& state, size_t viewpoint_index, const Joints& joints, double blocking_multiple, double angle_weight, bool always_include_stretch)
{
	const int viewpoint = static_cast<int>(viewpoint_index);
	const int num_joints = static_cast<int>(joints.size());
	const Eigen::MatrixXd joint_rate_per_object_move = this->getJointRatePerObjectMove(state, joints, this->settings.ik_settings.jacobian_damping, angle_weight);
	std::vector<room_margins::Margin> margins;
	for (int joint_index = 0; joint_index < num_joints; ++joint_index)
	{
		const moveit::core::VariableBounds& bounds = this->getJointBounds(static_cast<size_t>(joint_index));
		if (!bounds.position_bounded_)
			continue;
		const Eigen::VectorXd joint_direction = Eigen::VectorXd::Unit(num_joints, joint_index);
		const std::string joint_name = this->group->getActiveJointModels()[static_cast<size_t>(joint_index)]->getName();
		const double room_to_lower_limit = joints[static_cast<size_t>(joint_index)] - bounds.min_position_;
		const double room_to_upper_limit = bounds.max_position_ - joints[static_cast<size_t>(joint_index)];
		if (room_to_lower_limit < blocking_multiple * joint_safe_distance)
			margins.push_back({viewpoint, joint_name + " low limit", room_to_lower_limit, joint_safe_distance, joint_rate_per_object_move.transpose() * joint_direction, joint_direction});
		if (room_to_upper_limit < blocking_multiple * joint_safe_distance)
			margins.push_back({viewpoint, joint_name + " high limit", room_to_upper_limit, joint_safe_distance, joint_rate_per_object_move.transpose() * -joint_direction, -joint_direction});
	}
	const double stretch = Eigen::JacobiSVD<Eigen::MatrixXd>(manipulability::ToolJacobian(state, this->group, this->tool, joints)).singularValues().minCoeff();
	// Stretch room is measured from the exact-IK stretch clearance.
	const double stretch_room = stretch - this->settings.ik_settings.exact_solve_settings.exact_stretch_margin;
	if (always_include_stretch || stretch_room < blocking_multiple * stretch_safe_distance)
	{
		const double delta = 1e-5;  // rad
		Eigen::VectorXd stretch_slope(num_joints);
		for (int joint_index = 0; joint_index < num_joints; ++joint_index)
		{
			Joints shifted = joints;
			shifted[static_cast<size_t>(joint_index)] += delta;
			stretch_slope(joint_index) = (Eigen::JacobiSVD<Eigen::MatrixXd>(manipulability::ToolJacobian(state, this->group, this->tool, shifted)).singularValues().minCoeff() - stretch) / delta;
		}
		margins.push_back({viewpoint, "stretch", stretch_room, stretch_safe_distance, joint_rate_per_object_move.transpose() * stretch_slope, stretch_slope});
	}
	// Collision room is measured from the exact-IK rule: arm links keep exact_margin, the camera only must not touch.
	const double arm_clearance = this->settings.ik_settings.exact_solve_settings.exact_margin;  // m
	const double window = arm_clearance + blocking_multiple * collision_safe_distance;  // m
	state.setJointGroupPositions(this->group, joints);
	state.update();
	const closest_ik::ClosePairs close_pairs = closest_ik::FindClosePairs(this->scene, state, this->group, closest_ik::CloseRequest(state, this->group, window), window);
	for (size_t pair_index = 0; pair_index < close_pairs.dists.size(); ++pair_index)
	{
		double clearance = arm_clearance;
		if (closest_ik::PairHasAnyLink(close_pairs.names[pair_index], this->camera_links))
			clearance = 0.0;
		const double room = close_pairs.dists[pair_index] - clearance;
		if (room >= blocking_multiple * collision_safe_distance)
			continue;
		const Eigen::VectorXd joint_slope = close_pairs.gradients[pair_index].transpose();
		margins.push_back({viewpoint, "collision " + close_pairs.names[pair_index], room, collision_safe_distance, joint_rate_per_object_move.transpose() * joint_slope + close_pairs.object_slopes[pair_index], joint_slope});
	}
	return margins;
}

std::vector<room_margins::Margin> Optimizer::getMarginsOfViewpoints(const PlacementIkSolutions& placement_ik, const std::vector<size_t>& viewpoint_indices, double blocking_multiple)
{
	this->placeObjectAt(placement_ik.object_position);
	// One list per viewpoint, joined in order afterwards.
	std::vector<std::vector<room_margins::Margin>> margins_per_viewpoint(viewpoint_indices.size());
	this->runInParallel(viewpoint_indices.size(), [&](moveit::core::RobotState& thread_state, size_t item_index)
	{
		const size_t viewpoint_index = viewpoint_indices[item_index];
		margins_per_viewpoint[item_index] = this->getMarginsOfPose(thread_state, viewpoint_index, placement_ik.ik_solutions[viewpoint_index].joints, blocking_multiple, this->getCarryAngleWeight(placement_ik, viewpoint_index));
	});
	std::vector<room_margins::Margin> margins;
	for (const std::vector<room_margins::Margin>& pose_margins : margins_per_viewpoint)
		margins.insert(margins.end(), pose_margins.begin(), pose_margins.end());
	return margins;
}

// Margins after the object moves, poses carried along to first order.
std::vector<room_margins::Margin> Optimizer::getMarginsOfCarriedPoses(const PlacementIkSolutions& placement_ik, const std::vector<size_t>& viewpoint_indices, const Eigen::Vector3d& object_move, double blocking_multiple)
{
	this->placeObjectAt(placement_ik.object_position + object_move);
	// One list per viewpoint, joined in order afterwards.
	std::vector<std::vector<room_margins::Margin>> margins_per_viewpoint(viewpoint_indices.size());
	this->runInParallel(viewpoint_indices.size(), [&](moveit::core::RobotState& thread_state, size_t item_index)
	{
		const size_t viewpoint_index = viewpoint_indices[item_index];
		const double angle_weight = this->getCarryAngleWeight(placement_ik, viewpoint_index);
		const Joints carried_pose = this->carryPose(thread_state, placement_ik.ik_solutions[viewpoint_index].joints, object_move, angle_weight);
		margins_per_viewpoint[item_index] = this->getMarginsOfPose(thread_state, viewpoint_index, carried_pose, blocking_multiple, angle_weight);
	});
	std::vector<room_margins::Margin> margins;
	for (const std::vector<room_margins::Margin>& pose_margins : margins_per_viewpoint)
		margins.insert(margins.end(), pose_margins.begin(), pose_margins.end());
	return margins;
}

// Joint change per object move: the tool follows, its angle weighted by angle_weight (1 = exactly).
Eigen::MatrixXd Optimizer::getJointRatePerObjectMove(moveit::core::RobotState& state, const Joints& joints, double damping, double angle_weight) const
{
	const Eigen::MatrixXd jacobian = manipulability::ToolJacobian(state, this->group, this->tool, joints);
	Eigen::VectorXd row_weights = Eigen::VectorXd::Ones(jacobian.rows());
	row_weights.tail(3).setConstant(angle_weight);
	Eigen::MatrixXd normal_matrix = jacobian.transpose() * row_weights.asDiagonal() * jacobian;
	normal_matrix.diagonal().array() += damping * damping;
	const Eigen::MatrixXd joint_rate = normal_matrix.ldlt().solve(jacobian.transpose() * row_weights.asDiagonal());
	return joint_rate.leftCols<3>();
}

// A missed pose comes from closest IK, which weights the angle like this; a reached one is exact.
double Optimizer::getCarryAngleWeight(const PlacementIkSolutions& placement_ik, size_t viewpoint_index) const
{
	if (placement_ik.is_reached[viewpoint_index])
		return 1.0;
	const closest_ik::SolveSettings& closest_settings = this->settings.ik_settings.closest_solve_settings;
	return closest_settings.angle_weight / closest_settings.position_weight;
}

// Pose moved to first order so the tool follows an object move.
Joints Optimizer::carryPose(moveit::core::RobotState& state, const Joints& joints, const Eigen::Vector3d& object_move, double angle_weight)
{
	if (joints.empty() || object_move.isZero())
		return joints;
	const Eigen::MatrixXd jacobian = manipulability::ToolJacobian(state, this->group, this->tool, joints);
	const double stretch = Eigen::JacobiSVD<Eigen::MatrixXd>(jacobian).singularValues().minCoeff();
	// Damping grows near a singularity so the carried pose doesn't blow up.
	const double extra_damping_squared = std::max(0.0, stretch_safe_distance * stretch_safe_distance - stretch * stretch);
	const double damping = std::sqrt(this->settings.ik_settings.jacobian_damping * this->settings.ik_settings.jacobian_damping + extra_damping_squared);
	return AddToJoints(joints, this->getJointRatePerObjectMove(state, joints, damping, angle_weight) * object_move);
}

std::vector<Joints> Optimizer::carryPoses(const PlacementIkSolutions& placement_ik, const Eigen::Vector3d& object_move)
{
	std::vector<Joints> carried_poses;
	for (const IkSolution& ik_solution : placement_ik.ik_solutions)
		carried_poses.push_back(this->carryPose(*this->state, ik_solution.joints, object_move, this->getCarryAngleWeight(placement_ik, carried_poses.size())));
	return carried_poses;
}

// The camera pose one step past the end of a traced camera line.
Eigen::Isometry3d Optimizer::getNextCameraPose(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose, const std::vector<Joints>& path) const
{
	const Eigen::Isometry3d from_camera = this->getCameraPose(state, from_pose);
	const Eigen::Isometry3d to_camera = this->getCameraPose(state, to_pose);
	const Eigen::Quaterniond from_rotation(from_camera.rotation());
	const Eigen::Quaterniond to_rotation(to_camera.rotation());
	const int num_steps = this->computeNumCameraSteps((to_camera.translation() - from_camera.translation()).norm(), from_rotation.angularDistance(to_rotation));
	const double share = std::min(1.0, static_cast<double>(path.size()) / static_cast<double>(num_steps));
	Eigen::Isometry3d next_camera = Eigen::Isometry3d::Identity();
	next_camera.translation() = (1.0 - share) * from_camera.translation() + share * to_camera.translation();
	next_camera.linear() = from_rotation.slerp(share, to_rotation).toRotationMatrix();
	return next_camera;
}

// Largest joint turn (rad) of the next camera step, pose and camera moved with the object.
double Optimizer::computeNextStepTurn(moveit::core::RobotState& state, const Joints& pose, const Eigen::Isometry3d& next_camera, const Eigen::Vector3d& object_move)
{
	const bool ignore_roll = this->settings.ik_settings.exact_solve_settings.ignore_roll;
	const Joints moved_pose = this->carryPose(state, pose, object_move, 1.0);
	Eigen::Isometry3d moved_camera = next_camera;
	moved_camera.translation() += object_move;
	state.setJointGroupPositions(this->group, moved_pose);
	state.update();
	const scene_geometry::Vector6d pose_error = closest_ik::GetPoseError(moved_camera, state.getGlobalLinkTransform(this->tool), ignore_roll);
	const Eigen::MatrixXd jacobian = closest_ik::GetToolJacobian(state, this->group, this->tool, moved_pose, ignore_roll);
	const Joints next_pose = AddToJoints(moved_pose, scene_geometry::DampedPinv(jacobian, this->settings.ik_settings.jacobian_damping) * pose_error);
	return GetLargestJointChange(moved_pose, next_pose);
}

// Where the camera lines between reached viewpoints jump.
std::vector<Optimizer::JumpStep> Optimizer::getJumpStepsOfReconfigurations(const TourSolution& solution)
{
	std::vector<JumpStep> jump_steps;
	for (size_t tour_position : this->getReconfigurationEdges(solution.placement_ik, solution.order))
	{
		const size_t from_viewpoint = static_cast<size_t>(solution.order[tour_position - 1]);
		const size_t to_viewpoint = static_cast<size_t>(solution.order[tour_position]);
		if (!solution.placement_ik.is_reached[from_viewpoint] || !solution.placement_ik.is_reached[to_viewpoint])
			continue;
		const Joints& from_pose = solution.placement_ik.ik_solutions[from_viewpoint].joints;
		const Joints& to_pose = solution.placement_ik.ik_solutions[to_viewpoint].joints;
		moveit::core::RobotState path_state(*this->state);
		const auto [break_reason, path] = this->traceStraightCameraPath(path_state, from_pose, to_pose);
		if (break_reason.find(" jumps ") == std::string::npos)
			continue;
		jump_steps.push_back({to_viewpoint, path.back(), this->getNextCameraPose(path_state, from_pose, to_pose, path)});
	}
	return jump_steps;
}

// Room left under the jump limit, per jump, after an object move.
std::vector<room_margins::Margin> Optimizer::getMarginsOfJumpSteps(const std::vector<JumpStep>& jump_steps, const Eigen::Vector3d& object_move)
{
	const double turn_floor = 2.0 * radians_per_degree;
	const double slope_move = 0.002;  // m
	const double turn_limit = this->settings.tour_settings.path_check_max_joint_jump_deg * radians_per_degree;
	moveit::core::RobotState state(*this->state);
	std::vector<room_margins::Margin> margins;
	for (const auto& [viewpoint_index, pose, next_camera] : jump_steps)
	{
		const double turn = this->computeNextStepTurn(state, pose, next_camera, object_move);
		Eigen::Vector3d room_slope = Eigen::Vector3d::Zero();
		for (int axis = 0; axis < 3; ++axis)
		{
			const Eigen::Vector3d offset = slope_move * Eigen::Vector3d::Unit(axis);
			room_slope(axis) = (this->computeNextStepTurn(state, pose, next_camera, object_move - offset) - this->computeNextStepTurn(state, pose, next_camera, object_move + offset)) / (2.0 * slope_move);
		}
		margins.push_back({static_cast<int>(viewpoint_index), "jump turn", turn_limit - turn, turn_floor, room_slope, Eigen::VectorXd::Zero(static_cast<Eigen::Index>(pose.size()))});
	}
	return margins;
}

// At a jump: the joint turn the next camera step needs, now and with the object moved 2 cm.
void Optimizer::logJump(size_t to_viewpoint, const std::string& break_reason, const Joints& from_pose, const Joints& to_pose, const std::vector<Joints>& path)
{
	moveit::core::RobotState state(*this->state);
	const Joints& pose = path.back();
	const Eigen::Isometry3d next_camera = this->getNextCameraPose(state, from_pose, to_pose, path);
	const double trial_move = 0.02;  // m
	const double turn_now = this->computeNextStepTurn(state, pose, next_camera, Eigen::Vector3d::Zero()) / radians_per_degree;
	double best_turn = turn_now;
	std::string best_move = "none";
	for (int axis = 0; axis < 3; ++axis)
		for (const double sign : {-1.0, 1.0})
		{
			const double turn = this->computeNextStepTurn(state, pose, next_camera, sign * trial_move * Eigen::Vector3d::Unit(axis)) / radians_per_degree;
			if (turn >= best_turn)
				continue;
			best_turn = turn;
			best_move = std::string(sign < 0.0 ? "-" : "+") + "xyz"[axis];
		}
	const double stretch = Eigen::JacobiSVD<Eigen::MatrixXd>(manipulability::ToolJacobian(state, this->group, this->tool, pose)).singularValues().minCoeff();
	RCLCPP_INFO(this->node->get_logger(), "jump into viewpoint %zu: %s, stretch before it %.4f, wrist 2 before it %.1f deg, next step turn %.1f deg, best after 2 cm object move %.1f deg (%s)", to_viewpoint, break_reason.c_str(), stretch, pose[4] / radians_per_degree, turn_now, best_turn, best_move.c_str());
}

// Where the broken camera lines of reached viewpoints stop or collide: viewpoint and pose.
std::vector<std::pair<size_t, Joints>> Optimizer::getBreakPosesOfReconfigurations(const TourSolution& solution)
{
	std::vector<std::pair<size_t, Joints>> break_poses;
	for (size_t tour_position : this->getReconfigurationEdges(solution.placement_ik, solution.order))
	{
		const size_t from_viewpoint = static_cast<size_t>(solution.order[tour_position - 1]);
		const size_t to_viewpoint = static_cast<size_t>(solution.order[tour_position]);
		// An edge with a missed end is no reconfiguration yet.
		if (!solution.placement_ik.is_reached[from_viewpoint] || !solution.placement_ik.is_reached[to_viewpoint])
			continue;
		const Joints& from_pose = solution.placement_ik.ik_solutions[from_viewpoint].joints;
		const Joints& to_pose = solution.placement_ik.ik_solutions[to_viewpoint].joints;
		moveit::core::RobotState path_state(*this->state);
		const auto [break_reason, path] = this->traceStraightCameraPath(path_state, from_pose, to_pose);
		// Camera-object hits move with the object, so they can't be freed.
		const bool is_joint_limit = break_reason.find("passes its limit") != std::string::npos;
		const bool is_arm_collision = break_reason.find("collision ") != std::string::npos && !IsCameraObjectBreak(break_reason);
		// A jump is likely a singularity: free the last pose before it.
		const bool is_joint_jump = this->settings.method_switches.use_room_frees_jumps && break_reason.find(" jumps ") != std::string::npos;
		if (is_joint_jump)
			this->logJump(to_viewpoint, break_reason, from_pose, to_pose, path);
		if (is_joint_limit || is_arm_collision || is_joint_jump)
			break_poses.push_back({to_viewpoint, path.back()});
		// The robot takes a detour here, so free the joint move too.
		const Joints colliding_pose = this->findFirstCollidingPoseOnJointMove(path_state, from_pose, to_pose);
		if (!colliding_pose.empty())
			break_poses.push_back({to_viewpoint, colliding_pose});
	}
	return break_poses;
}

std::vector<room_margins::Margin> Optimizer::getMarginsOfBreakPoses(const std::vector<std::pair<size_t, Joints>>& break_poses, double blocking_multiple)
{
	std::vector<room_margins::Margin> margins;
	for (const auto& [viewpoint_index, pose] : break_poses)
	{
		const std::vector<room_margins::Margin> pose_margins = this->getMarginsOfPose(*this->state, viewpoint_index, pose, blocking_multiple, 1.0, this->settings.method_switches.use_room_frees_jumps);
		margins.insert(margins.end(), pose_margins.begin(), pose_margins.end());
	}
	return margins;
}

// The same break poses carried along to first order after the object moves.
std::vector<room_margins::Margin> Optimizer::getMarginsOfCarriedBreakPoses(const PlacementIkSolutions& placement_ik, const std::vector<std::pair<size_t, Joints>>& break_poses, const Eigen::Vector3d& object_move, double blocking_multiple)
{
	this->placeObjectAt(placement_ik.object_position + object_move);
	std::vector<room_margins::Margin> margins;
	for (const auto& [viewpoint_index, pose] : break_poses)
	{
		const Joints carried_pose = this->carryPose(*this->state, pose, object_move, 1.0);
		const std::vector<room_margins::Margin> pose_margins = this->getMarginsOfPose(*this->state, viewpoint_index, carried_pose, blocking_multiple, 1.0, this->settings.method_switches.use_room_frees_jumps);
		margins.insert(margins.end(), pose_margins.begin(), pose_margins.end());
	}
	return margins;
}

// What moving the object can free on broken camera lines.
std::vector<room_margins::Margin> Optimizer::getMarginsOfReconfigurations(const TourSolution& solution, double blocking_multiple)
{
	std::vector<room_margins::Margin> margins = this->getMarginsOfBreakPoses(this->getBreakPosesOfReconfigurations(solution), blocking_multiple);
	if (!this->settings.method_switches.use_jump_turn_margin)
		return margins;
	const std::vector<room_margins::Margin> jump_margins = this->getMarginsOfJumpSteps(this->getJumpStepsOfReconfigurations(solution), Eigen::Vector3d::Zero());
	margins.insert(margins.end(), jump_margins.begin(), jump_margins.end());
	return margins;
}

// ---------------------------------------------------------------- IK

// Exact IK per viewpoint from given, then random starts; else closest IK.
PlacementIkSolutions Optimizer::solveIkForAllViewpoints(const Eigen::Vector3d& object_position, const std::vector<Joints>& start_poses, const std::vector<Joints>& fallback_start_poses, const PlacementIkSolutions* kept_misses)
{
	const std::chrono::steady_clock::time_point timer_start = std::chrono::steady_clock::now();
	this->placeObjectAt(object_position);
	const IkSettings& ik_settings = this->settings.ik_settings;
	const size_t num_viewpoints = this->viewpoints.size();
	PlacementIkSolutions placement_ik;
	placement_ik.object_position = object_position;
	placement_ik.ik_solutions.assign(num_viewpoints, IkSolution());
	for (size_t viewpoint_index = 0; viewpoint_index < num_viewpoints; ++viewpoint_index)
		placement_ik.ik_solutions[viewpoint_index].joints = start_poses[viewpoint_index];
	placement_ik.is_reached.assign(num_viewpoints, false);
	placement_ik.closest_ik_candidates.assign(num_viewpoints, {});
	this->runInParallel(num_viewpoints, [&](moveit::core::RobotState& thread_state, size_t viewpoint_index)
	{
		if (kept_misses != nullptr && !kept_misses->is_reached[viewpoint_index])
		{
			placement_ik.ik_solutions[viewpoint_index] = kept_misses->ik_solutions[viewpoint_index];
			placement_ik.closest_ik_candidates[viewpoint_index] = kept_misses->closest_ik_candidates[viewpoint_index];
			return;
		}
		const Eigen::Isometry3d target = this->getViewpointTarget(object_position, viewpoint_index);
		const std::chrono::steady_clock::time_point exact_start = std::chrono::steady_clock::now();
		closest_ik::Result result = closest_ik::Solve(this->scene, thread_state, this->group, this->tool, target, start_poses[viewpoint_index], ik_settings.exact_solve_settings);
		if (result.exact)
			++this->num_solved_by_start_pose;
		else if (viewpoint_index < fallback_start_poses.size())
		{
			result = closest_ik::Solve(this->scene, thread_state, this->group, this->tool, target, fallback_start_poses[viewpoint_index], ik_settings.exact_solve_settings);
			if (result.exact)
				++this->num_solved_by_fallback_pose;
		}
		this->exact_ik_nanoseconds += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - exact_start).count();
		const std::chrono::steady_clock::time_point random_start_time = std::chrono::steady_clock::now();
		// Seeded by viewpoint and object position, so a rerun gives the same starts.
		random_numbers::RandomNumberGenerator viewpoint_rng(this->getRandomIkSeed(object_position, viewpoint_index));
		for (int attempt = 0; attempt < ik_settings.exact_ik_random_attempts && !result.exact; ++attempt)
		{
			Joints random_start;
			thread_state.setToRandomPositions(this->group, viewpoint_rng);
			thread_state.copyJointGroupPositions(this->group, random_start);
			result = closest_ik::Solve(this->scene, thread_state, this->group, this->tool, target, random_start, ik_settings.exact_solve_settings);
			if (result.exact)
				++this->num_solved_by_random_start;
		}
		this->random_ik_nanoseconds += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - random_start_time).count();
		if (!result.exact)
		{
			const std::chrono::steady_clock::time_point closest_start = std::chrono::steady_clock::now();
			const std::vector<Joints> closest_starts = {start_poses[viewpoint_index]};
			const std::vector<closest_ik::Result> closest_results = this->solveClosestIkFromStarts(thread_state, target, closest_starts, true);
			result = closest_ik::Result();
			for (const closest_ik::Result& closest_result : closest_results)
				if (closest_result.exact)
					result = closest_result;
			if (!result.exact && !closest_results.empty())
			{
				placement_ik.closest_ik_candidates[viewpoint_index] = this->keepSolutionsNearBestGap(thread_state, closest_results);
				result = closest_ik::Result();
				result.found = true;
				result.q = placement_ik.closest_ik_candidates[viewpoint_index].front().joints;
			}
			this->closest_ik_nanoseconds += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - closest_start).count();
			if (result.exact)
				++this->num_solved_by_closest_ik;
			else
				++this->num_left_unsolved;
		}
		if (!result.found)
		{
			// Nothing collision-free near: keep the start pose with a large gap.
			placement_ik.ik_solutions[viewpoint_index].gap = ik_settings.closest_solve_settings.margin + 1.0;
			return;
		}
		placement_ik.is_reached[viewpoint_index] = result.exact;
		if (result.exact)
			placement_ik.ik_solutions[viewpoint_index].joints = result.q;
		else
			placement_ik.ik_solutions[viewpoint_index] = placement_ik.closest_ik_candidates[viewpoint_index].front();
	});
	for (size_t viewpoint_index = 0; viewpoint_index < num_viewpoints; ++viewpoint_index)
	{
		placement_ik.num_reached += placement_ik.is_reached[viewpoint_index] ? 1 : 0;
		placement_ik.gap_sum += placement_ik.ik_solutions[viewpoint_index].gap;
	}
	this->ik_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - timer_start).count();
	return placement_ik;
}

// Closest IK per start; then clearance push, or an exact finish if near.
std::vector<closest_ik::Result> Optimizer::solveClosestIkFromStarts(moveit::core::RobotState& state, const Eigen::Isometry3d& target, const std::vector<Joints>& starts, bool push_for_clearance)
{
	std::vector<closest_ik::Result> results;
	for (const Joints& start : starts)
	{
		closest_ik::Result result = closest_ik::Solve(this->scene, state, this->group, this->tool, target, start, this->settings.ik_settings.closest_solve_settings);
		++this->num_closest_solves;
		this->num_closest_steps += result.num_steps;
		if (result.num_steps >= this->settings.ik_settings.closest_solve_settings.weighted_iters)
			++this->num_capped_closest_solves;
		if (!result.found)
			continue;
		const bool short_of_clearance = this->computeClearanceShortfall(state, result.q) > 0.0;
		if (short_of_clearance && push_for_clearance)
			++this->num_clearance_pushes;
		if (short_of_clearance && push_for_clearance)
			result = this->pushArmToExactClearance(state, target, result);
		else if (!short_of_clearance && !result.exact && result.gap < this->settings.ik_settings.max_closest_ik_gap_to_retry_exact_ik)
		{
			const closest_ik::Result exact = closest_ik::Solve(this->scene, state, this->group, this->tool, target, result.q, this->settings.ik_settings.exact_solve_settings);
			if (exact.exact)
				result = exact;
		}
		results.push_back(result);
		if (result.exact)
			break;
	}
	return results;
}

// Moves the arm out to the exact clearance along self-motion while tracking the target.
closest_ik::Result Optimizer::pushArmToExactClearance(moveit::core::RobotState& state, const Eigen::Isometry3d& target, const closest_ik::Result& closest_result) const
{
	const IkSettings& ik_settings = this->settings.ik_settings;
	const double margin = ik_settings.exact_solve_settings.exact_margin;
	if (margin <= 0.0)
		return closest_result;
	const double max_joint_step = 0.05;  // rad
	const int max_iterations = 40;
	Joints joints = closest_result.q;
	for (int iteration = 0; iteration < max_iterations; ++iteration)
	{
		state.setJointGroupPositions(this->group, joints);
		state.update();
		const closest_ik::ClosePairs close_pairs = closest_ik::FindClosePairs(this->scene, state, this->group, closest_ik::CloseRequest(state, this->group, margin), margin);
		Eigen::VectorXd clearance_push = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(joints.size()));
		for (size_t pair_index = 0; pair_index < close_pairs.names.size(); ++pair_index)
		{
			if (closest_ik::PairHasAnyLink(close_pairs.names[pair_index], this->camera_links))
				continue;
			const Eigen::VectorXd gradient = close_pairs.gradients[pair_index].transpose();
			clearance_push += (margin - close_pairs.dists[pair_index]) * gradient / (gradient.squaredNorm() + 1e-9);
		}
		if (clearance_push.norm() < 1e-9)
			break;
		const scene_geometry::Vector6d pose_error = closest_ik::GetPoseError(target, state.getGlobalLinkTransform(this->tool), ik_settings.exact_solve_settings.ignore_roll);
		const Eigen::MatrixXd jacobian = closest_ik::GetToolJacobian(state, this->group, this->tool, joints, ik_settings.exact_solve_settings.ignore_roll);
		const Eigen::MatrixXd pseudo_inverse = scene_geometry::DampedPinv(jacobian, ik_settings.jacobian_damping);
		const Eigen::MatrixXd self_motion = Eigen::MatrixXd::Identity(jacobian.cols(), jacobian.cols()) - pseudo_inverse * jacobian;
		Eigen::VectorXd joint_step = pseudo_inverse * pose_error + self_motion * clearance_push;
		if (joint_step.cwiseAbs().maxCoeff() > max_joint_step)
			joint_step *= max_joint_step / joint_step.cwiseAbs().maxCoeff();
		joints = AddToJoints(joints, joint_step);
		state.setJointGroupPositions(this->group, joints);
		state.enforceBounds(this->group);
		state.copyJointGroupPositions(this->group, joints);
	}
	const closest_ik::Result exact = closest_ik::Solve(this->scene, state, this->group, this->tool, target, joints, ik_settings.exact_solve_settings);
	if (exact.exact)
		return exact;
	if (!scene_geometry::IsStateValid(this->scene, &state, this->group, joints.data()))
		return closest_result;
	state.setJointGroupPositions(this->group, joints);
	state.update();
	closest_ik::Result pushed;
	pushed.found = true;
	pushed.exact = false;
	pushed.pose_error = closest_ik::GetPoseError(target, state.getGlobalLinkTransform(this->tool), ik_settings.exact_solve_settings.ignore_roll);
	pushed.gap = scene_geometry::PoseGap(pushed.pose_error, ik_settings.closest_solve_settings.rot_scale);
	pushed.q = joints;
	pushed.weighted_cost = closest_result.weighted_cost;
	const double pushed_gap = pushed.gap + this->computeClearanceShortfall(state, joints);
	const double closest_gap = scene_geometry::PoseGap(closest_result.pose_error, ik_settings.closest_solve_settings.rot_scale) + this->computeClearanceShortfall(state, closest_result.q);
	if (pushed_gap < closest_gap)
		return pushed;
	return closest_result;
}

// Closest poses within max_gap_above_best_closest_ik_pose of the best.
std::vector<IkSolution> Optimizer::keepSolutionsNearBestGap(moveit::core::RobotState& state, const std::vector<closest_ik::Result>& closest_results) const
{
	const IkSettings& ik_settings = this->settings.ik_settings;
	std::vector<IkSolution> all_solutions;
	double best_gap = std::numeric_limits<double>::max();
	for (const closest_ik::Result& result : closest_results)
	{
		const IkSolution pose = this->scoreIkResult(state, result);
		best_gap = std::min(best_gap, pose.gap);
		all_solutions.push_back(pose);
	}
	if (ik_settings.closest_solve_settings.use_weighted_cost)
	{
		// The weighted cost already counts room and clearance: start from its cheapest.
		size_t cheapest_index = 0;
		for (size_t result_index = 1; result_index < closest_results.size(); ++result_index)
			if (closest_results[result_index].weighted_cost < closest_results[cheapest_index].weighted_cost)
				cheapest_index = result_index;
		std::vector<IkSolution> near_solutions = {all_solutions[cheapest_index]};
		for (size_t pose_index = 0; pose_index < all_solutions.size(); ++pose_index)
			if (pose_index != cheapest_index && all_solutions[pose_index].gap <= all_solutions[cheapest_index].gap + ik_settings.max_gap_above_best_closest_ik_pose)
				near_solutions.push_back(all_solutions[pose_index]);
		return near_solutions;
	}
	std::vector<IkSolution> near_solutions;
	for (const IkSolution& pose : all_solutions)
		if (pose.gap <= best_gap + ik_settings.max_gap_above_best_closest_ik_pose)
			near_solutions.push_back(pose);
	return near_solutions;
}

IkSolution Optimizer::scoreIkResult(moveit::core::RobotState& state, const closest_ik::Result& result) const
{
	IkSolution pose;
	pose.joints = result.q;
	pose.position_error = result.pose_error.head<3>();
	pose.angle_error = result.pose_error.tail<3>().norm();
	pose.clearance_shortfall = this->computeClearanceShortfall(state, result.q);
	pose.gap = scene_geometry::PoseGap(result.pose_error, this->settings.ik_settings.closest_solve_settings.rot_scale) + pose.clearance_shortfall;
	return pose;
}

// How far the arm (camera side aside) is inside the exact clearance.
double Optimizer::computeClearanceShortfall(moveit::core::RobotState& state, const Joints& joints) const
{
	const double exact_margin = this->settings.ik_settings.exact_solve_settings.exact_margin;
	if (exact_margin <= 0.0)
		return 0.0;
	state.setJointGroupPositions(this->group, joints);
	state.update();
	const closest_ik::ClosePairs close_pairs = closest_ik::FindClosePairs(this->scene, state, this->group, closest_ik::CloseRequest(state, this->group, exact_margin), exact_margin);
	double clearance = exact_margin;
	for (size_t pair_index = 0; pair_index < close_pairs.names.size(); ++pair_index)
		if (!closest_ik::PairHasAnyLink(close_pairs.names[pair_index], this->camera_links))
			clearance = std::min(clearance, close_pairs.dists[pair_index]);
	return std::max(0.0, exact_margin - clearance);
}

uint32_t Optimizer::getRandomIkSeed(const Eigen::Vector3d& object_position, size_t viewpoint_index) const
{
	const Eigen::Vector3d cell = (object_position * 1e4).array().round();
	uint64_t hash = static_cast<uint64_t>(this->settings.ik_settings.random_ik_seed) * 1000003ULL + static_cast<uint64_t>(viewpoint_index) * 7919ULL + static_cast<uint64_t>(this->ik_retry_count) * 104729ULL;
	for (int axis = 0; axis < 3; ++axis)
		hash = hash * 6364136223846793005ULL + static_cast<uint64_t>(static_cast<int64_t>(cell[axis]));
	return static_cast<uint32_t>(hash ^ (hash >> 32));
}

// ---------------------------------------------------------------- Viewpoint order and edges

// GTSP over each viewpoint's IK pose candidates, re-solved with the tour's edges at their real cost.
std::vector<int> Optimizer::reorderTourWithGtsp(PlacementIkSolutions& placement_ik, const std::vector<int>& order)
{
	const std::vector<std::vector<Joints>> ik_pose_candidates = this->collectIkPoseCandidatesPerViewpointForGtsp(placement_ik);
	const TourSettings& tour_settings = this->settings.tour_settings;
	gtsp::Solver solver(ik_pose_candidates, this->home_pose, tour_settings.edge_weights, tour_settings.two_opt_rounds);
	solver.SetTravelJoints(this->counted_joints);
	// Charge edges whose straight line runs into the object, before the first solve.
	const double through_object_charge = this->settings.cost_weights.through_object_charge;
	if (through_object_charge > 0.0)
	{
		this->findLinesThroughObject(placement_ik.object_position);
		for (size_t from_viewpoint = 0; from_viewpoint < ik_pose_candidates.size(); ++from_viewpoint)
			for (size_t to_viewpoint = from_viewpoint + 1; to_viewpoint < ik_pose_candidates.size(); ++to_viewpoint)
			{
				if (!this->isLineThroughObject(from_viewpoint, to_viewpoint))
					continue;
				for (size_t from_pose = 0; from_pose < ik_pose_candidates[from_viewpoint].size(); ++from_pose)
					for (size_t to_pose = 0; to_pose < ik_pose_candidates[to_viewpoint].size(); ++to_pose)
						solver.SetExtraEdgeCost({static_cast<int>(from_viewpoint), static_cast<int>(from_pose)}, {static_cast<int>(to_viewpoint), static_cast<int>(to_pose)}, through_object_charge);
			}
	}
	const std::chrono::steady_clock::time_point first_solve_start = std::chrono::steady_clock::now();
	gtsp::Tour tour = solver.Solve(order);
	this->tsp_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - first_solve_start).count();
	// Only the tour's edges get their real cost: all pose pairs are too many.
	std::string switches_per_solve;  // diagnostic log
	bool is_last_solve_checked = false;
	for (int round = 0; round < tour_settings.gtsp_penalty_rounds; ++round)
	{
		PlacementIkSolutions tour_placement = placement_ik;
		for (size_t tour_position = 0; tour_position < tour.order.size(); ++tour_position)
			tour_placement.ik_solutions[static_cast<size_t>(tour.order[tour_position])].joints = tour.poses[tour_position];
		switches_per_solve += std::to_string(this->getReconfigurationEdges(tour_placement, tour.order).size()) + " ";
		const std::vector<std::vector<Joints>> edge_paths = this->getTourEdgePaths(tour_placement, tour.order);
		bool has_new_cost = false;
		for (size_t tour_position = 1; tour_position < tour.order.size(); ++tour_position)
		{
			const size_t from_viewpoint = static_cast<size_t>(tour.order[tour_position - 1]);
			const size_t to_viewpoint = static_cast<size_t>(tour.order[tour_position]);
			const std::pair<int, int> from_key = {tour.order[tour_position - 1], FindPoseIndex(ik_pose_candidates[from_viewpoint], tour.poses[tour_position - 1])};
			const std::pair<int, int> to_key = {tour.order[tour_position], FindPoseIndex(ik_pose_candidates[to_viewpoint], tour.poses[tour_position])};
			double extra_cost = this->computePathCost(edge_paths[tour_position - 1]) - joint_travel::EdgeCost(tour.poses[tour_position - 1], tour.poses[tour_position], tour_settings.edge_weights, this->counted_joints);
			if (through_object_charge > 0.0 && this->isLineThroughObject(from_viewpoint, to_viewpoint))
				extra_cost += through_object_charge;
			has_new_cost = solver.SetExtraEdgeCost(from_key, to_key, extra_cost) || has_new_cost;
		}
		if (!has_new_cost)
		{
			is_last_solve_checked = true;
			break;
		}
		const std::chrono::steady_clock::time_point timer_start = std::chrono::steady_clock::now();
		tour = solver.Solve(tour.order);
		this->tsp_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - timer_start).count();
	}
	if (!is_last_solve_checked)
	{
		PlacementIkSolutions tour_placement = placement_ik;
		for (size_t tour_position = 0; tour_position < tour.order.size(); ++tour_position)
			tour_placement.ik_solutions[static_cast<size_t>(tour.order[tour_position])].joints = tour.poses[tour_position];
		switches_per_solve += std::to_string(this->getReconfigurationEdges(tour_placement, tour.order).size());
	}
	RCLCPP_INFO(this->node->get_logger(), "GTSP switches per solve: %s", switches_per_solve.c_str());
	// Take the tour's poses; a missed viewpoint also takes its closest-IK candidate's gap.
	for (size_t tour_position = 0; tour_position < tour.order.size(); ++tour_position)
	{
		const size_t viewpoint_index = static_cast<size_t>(tour.order[tour_position]);
		placement_ik.ik_solutions[viewpoint_index].joints = tour.poses[tour_position];
		if (placement_ik.is_reached[viewpoint_index])
			continue;
		for (const IkSolution& closest_ik_candidate : placement_ik.closest_ik_candidates[viewpoint_index])
		{
			if (closest_ik_candidate.joints != tour.poses[tour_position])
				continue;
			placement_ik.gap_sum += closest_ik_candidate.gap - placement_ik.ik_solutions[viewpoint_index].gap;
			placement_ik.ik_solutions[viewpoint_index] = closest_ik_candidate;
		}
	}
	return tour.order;
}

// Per viewpoint: its pose, closest-IK candidates, IK from neighbours and reference postures.
std::vector<std::vector<Joints>> Optimizer::collectIkPoseCandidatesPerViewpointForGtsp(PlacementIkSolutions& placement_ik)
{
	const size_t num_viewpoints = this->viewpoints.size();
	const closest_ik::SolveSettings& exact_solve_settings = this->settings.ik_settings.exact_solve_settings;
	std::vector<std::vector<Joints>> ik_pose_candidates(num_viewpoints);
	for (size_t viewpoint_index = 0; viewpoint_index < num_viewpoints; ++viewpoint_index)
	{
		const Joints& chosen_joints = placement_ik.ik_solutions[viewpoint_index].joints;
		ik_pose_candidates[viewpoint_index].push_back(chosen_joints);
		if (placement_ik.is_reached[viewpoint_index])
			continue;
		for (IkSolution& closest_ik_candidate : placement_ik.closest_ik_candidates[viewpoint_index])
		{
			closest_ik_candidate.joints = this->unwrapFullTurns(closest_ik_candidate.joints, chosen_joints);
			if (closest_ik_candidate.joints != chosen_joints)
				ik_pose_candidates[viewpoint_index].push_back(closest_ik_candidate.joints);
		}
	}
	// Where each viewpoint's own choices end, for the choice log.
	std::vector<size_t> num_own_choices(num_viewpoints);
	for (size_t viewpoint_index = 0; viewpoint_index < num_viewpoints; ++viewpoint_index)
		num_own_choices[viewpoint_index] = ik_pose_candidates[viewpoint_index].size();
	if (!this->extra_ik_starts_for_gtsp.empty())
	{
		this->placeObjectAt(placement_ik.object_position);
		const double same_pose_distance = 0.1;  // rad
		this->runInParallel(num_viewpoints, [&](moveit::core::RobotState& thread_state, size_t viewpoint_index)
		{
			if (!placement_ik.is_reached[viewpoint_index])
				return;
			const Eigen::Isometry3d target = this->getViewpointTarget(placement_ik.object_position, viewpoint_index);
			for (const Joints& extra_ik_start : this->extra_ik_starts_for_gtsp)
			{
				closest_ik::Result result = closest_ik::Solve(this->scene, thread_state, this->group, this->tool, target, extra_ik_start, exact_solve_settings);
				if (!result.exact)
					continue;
				result.q = this->unwrapFullTurns(result.q, placement_ik.ik_solutions[viewpoint_index].joints);
				const bool is_new = std::none_of(ik_pose_candidates[viewpoint_index].begin(), ik_pose_candidates[viewpoint_index].end(), [&](const Joints& ik_pose_candidate) { return joint_travel::JointDistance(ik_pose_candidate, result.q, this->counted_joints) < same_pose_distance; });
				if (is_new)
					ik_pose_candidates[viewpoint_index].push_back(result.q);
			}
		});
	}
	for (size_t viewpoint_index = 0; viewpoint_index < num_viewpoints; ++viewpoint_index)
		for (Joints& ik_pose_candidate : ik_pose_candidates[viewpoint_index])
			ik_pose_candidate = this->unwrapFullTurns(ik_pose_candidate, placement_ik.ik_solutions[viewpoint_index].joints);
	// Choices per reached viewpoint, and how many are distinct (0.1 rad apart).
	int num_reached_viewpoints = 0;
	int num_all_choices = 0;
	int num_distinct_choices = 0;
	int num_distinct_from_neighbors = 0;
	int num_distinct_from_random_starts = 0;
	for (size_t viewpoint_index = 0; viewpoint_index < num_viewpoints; ++viewpoint_index)
	{
		if (!placement_ik.is_reached[viewpoint_index])
			continue;
		++num_reached_viewpoints;
		num_all_choices += static_cast<int>(ik_pose_candidates[viewpoint_index].size());
		std::vector<Joints> distinct_choices;
		for (size_t choice_index = 0; choice_index < ik_pose_candidates[viewpoint_index].size(); ++choice_index)
		{
			const Joints& ik_pose_candidate = ik_pose_candidates[viewpoint_index][choice_index];
			if (std::any_of(distinct_choices.begin(), distinct_choices.end(), [&](const Joints& distinct_choice) { return joint_travel::JointDistance(distinct_choice, ik_pose_candidate, this->counted_joints) < 0.1; }))
				continue;
			distinct_choices.push_back(ik_pose_candidate);
			if (choice_index == 0)
				continue;
			if (choice_index < num_own_choices[viewpoint_index])
				++num_distinct_from_neighbors;
			else
				++num_distinct_from_random_starts;
		}
		num_distinct_choices += static_cast<int>(distinct_choices.size());
	}
	const double per_reached_viewpoint = 1.0 / std::max(1, num_reached_viewpoints);
	RCLCPP_INFO(this->node->get_logger(), "GTSP IK choices per reached viewpoint: %.2f, distinct %.2f = current 1 + neighbors %.2f + random starts %.2f (%d reached)", num_all_choices * per_reached_viewpoint, num_distinct_choices * per_reached_viewpoint, num_distinct_from_neighbors * per_reached_viewpoint, num_distinct_from_random_starts * per_reached_viewpoint, num_reached_viewpoints);
	return ik_pose_candidates;
}

// Each miss tries IK from its tour neighbours; a smaller gap wins.
PlacementIkSolutions Optimizer::solveMissedViewpointIkFromTourNeighbors(const PlacementIkSolutions& placement_ik, const std::vector<int>& order)
{
	PlacementIkSolutions ik_after_neighbor_solves = placement_ik;
	std::vector<size_t> miss_positions;
	for (size_t tour_position = 0; tour_position < order.size(); ++tour_position)
		if (!placement_ik.is_reached[static_cast<size_t>(order[tour_position])])
			miss_positions.push_back(tour_position);
	if (miss_positions.empty())
		return ik_after_neighbor_solves;
	this->placeObjectAt(placement_ik.object_position);
	if (!(this->neighbor_ik_cache_position == placement_ik.object_position))
	{
		this->neighbor_ik_cache.clear();
		this->neighbor_ik_cache_position = placement_ik.object_position;
	}
	// One solve per (miss, neighbour pose), previous neighbour first.
	std::vector<size_t> pair_miss_index;
	std::vector<Joints> pair_start_pose;
	for (size_t miss_index = 0; miss_index < miss_positions.size(); ++miss_index)
	{
		const size_t tour_position = miss_positions[miss_index];
		pair_miss_index.push_back(miss_index);
		pair_start_pose.push_back(tour_position == 0 ? this->home_pose : placement_ik.ik_solutions[static_cast<size_t>(order[tour_position - 1])].joints);
		if (tour_position + 1 < order.size())
		{
			pair_miss_index.push_back(miss_index);
			pair_start_pose.push_back(placement_ik.ik_solutions[static_cast<size_t>(order[tour_position + 1])].joints);
		}
	}
	std::vector<NeighborIkResult> pair_results(pair_miss_index.size());
	this->runInParallel(pair_miss_index.size(), [&](moveit::core::RobotState& thread_state, size_t pair_index)
	{
		const size_t viewpoint_index = static_cast<size_t>(order[miss_positions[pair_miss_index[pair_index]]]);
		const Joints& start_pose = pair_start_pose[pair_index];
		const std::pair<size_t, Joints> cache_key(viewpoint_index, start_pose);
		{
			std::lock_guard<std::mutex> lock(this->neighbor_ik_cache_mutex);
			const auto entry = this->neighbor_ik_cache.find(cache_key);
			if (entry != this->neighbor_ik_cache.end())
			{
				pair_results[pair_index] = entry->second;
				return;
			}
		}
		const Eigen::Isometry3d target = this->getViewpointTarget(placement_ik.object_position, viewpoint_index);
		closest_ik::Result result = closest_ik::Solve(this->scene, thread_state, this->group, this->tool, target, start_pose, this->settings.ik_settings.exact_solve_settings);
		if (!result.exact)
		{
			// No clearance push: too slow for every (miss, neighbour) pair.
			const std::vector<closest_ik::Result> closest_results = this->solveClosestIkFromStarts(thread_state, target, {start_pose}, false);
			result = closest_results.empty() ? closest_ik::Result() : closest_results.front();
		}
		NeighborIkResult neighbor_result;
		neighbor_result.found = result.found;
		neighbor_result.exact = result.exact;
		neighbor_result.solution.joints = result.q;
		if (result.found && !result.exact)
			neighbor_result.solution = this->scoreIkResult(thread_state, result);
		pair_results[pair_index] = neighbor_result;
		std::lock_guard<std::mutex> lock(this->neighbor_ik_cache_mutex);
		this->neighbor_ik_cache[cache_key] = neighbor_result;
	});
	// Per miss: a smaller gap wins; an exact pose ends the search.
	std::vector<IkSolution> closer_solutions(miss_positions.size());
	std::vector<char> found(miss_positions.size(), 0);
	std::vector<char> miss_done(miss_positions.size(), 0);
	std::vector<double> best_gap(miss_positions.size());
	for (size_t miss_index = 0; miss_index < miss_positions.size(); ++miss_index)
		best_gap[miss_index] = placement_ik.ik_solutions[static_cast<size_t>(order[miss_positions[miss_index]])].gap;
	for (size_t pair_index = 0; pair_index < pair_miss_index.size(); ++pair_index)
	{
		const size_t miss_index = pair_miss_index[pair_index];
		const NeighborIkResult& neighbor_result = pair_results[pair_index];
		if (miss_done[miss_index] || !neighbor_result.found || neighbor_result.solution.gap >= best_gap[miss_index])
			continue;
		best_gap[miss_index] = neighbor_result.solution.gap;
		closer_solutions[miss_index] = neighbor_result.solution;
		found[miss_index] = 1;
		if (neighbor_result.exact)
			miss_done[miss_index] = 1;
	}
	for (size_t miss_index = 0; miss_index < miss_positions.size(); ++miss_index)
	{
		if (!found[miss_index])
			continue;
		const size_t viewpoint_index = static_cast<size_t>(order[miss_positions[miss_index]]);
		ik_after_neighbor_solves.gap_sum += closer_solutions[miss_index].gap - ik_after_neighbor_solves.ik_solutions[viewpoint_index].gap;
		ik_after_neighbor_solves.ik_solutions[viewpoint_index] = closer_solutions[miss_index];
		if (closer_solutions[miss_index].gap <= 0.0)
		{
			ik_after_neighbor_solves.is_reached[viewpoint_index] = true;
			ik_after_neighbor_solves.num_reached += 1;
		}
	}
	return ik_after_neighbor_solves;
}

// Reached poses on followed edges take the arrival pose; returns reconfigurations.
int Optimizer::followTourAlongStraightCameraPaths(PlacementIkSolutions& placement_ik, const std::vector<int>& order)
{
	const double same_pose_tolerance = 1e-3;  // rad
	std::vector<Joints> arrival_poses;
	const std::vector<size_t> reconfiguration_edges = this->getReconfigurationEdges(placement_ik, order, &arrival_poses);
	std::vector<char> followed(order.size(), 1);
	for (size_t tour_position : reconfiguration_edges)
		followed[tour_position] = 0;
	moveit::core::RobotState path_state(*this->state);
	int num_reconfigurations = 0;
	bool start_pose_changed = false;  // the edge must be followed again from the new pose
	for (size_t tour_position = 0; tour_position < order.size(); ++tour_position)
	{
		const size_t viewpoint_index = static_cast<size_t>(order[tour_position]);
		Joints& pose = placement_ik.ik_solutions[viewpoint_index].joints;
		if (start_pose_changed)
			followed[tour_position] = this->followStraightCameraPath(path_state, tour_position == 0 ? this->home_pose : placement_ik.ik_solutions[static_cast<size_t>(order[tour_position - 1])].joints, pose, arrival_poses[tour_position]) ? 1 : 0;
		start_pose_changed = false;
		if (!followed[tour_position])
		{
			++num_reconfigurations;
			continue;
		}
		if (!placement_ik.is_reached[viewpoint_index] || GetLargestJointChange(pose, arrival_poses[tour_position]) <= same_pose_tolerance)
			continue;
		pose = arrival_poses[tour_position];
		start_pose_changed = true;
	}
	return num_reconfigurations;
}

// Tour positions whose edge the camera can't follow straight.
std::vector<size_t> Optimizer::getReconfigurationEdges(const PlacementIkSolutions& placement_ik, const std::vector<int>& order, std::vector<Joints>* arrival_poses)
{
	this->placeObjectAt(placement_ik.object_position);
	if (!(this->straight_path_cache_position == placement_ik.object_position))
	{
		this->straight_path_cache.clear();
		this->edge_path_cache.clear();
		this->straight_path_cache_position = placement_ik.object_position;
	}
	const std::chrono::steady_clock::time_point timer_start = std::chrono::steady_clock::now();
	std::vector<char> followed(order.size(), 0);  // char, not bool: written from several threads
	std::vector<Joints> end_poses(order.size());
	this->runInParallel(order.size(), [&](moveit::core::RobotState& thread_state, size_t tour_position)
	{
		const Joints& to_pose = placement_ik.ik_solutions[static_cast<size_t>(order[tour_position])].joints;
		// The move from home is not part of the path, so it is never a reconfiguration.
		if (tour_position == 0)
		{
			followed[tour_position] = 1;
			end_poses[tour_position] = to_pose;
			return;
		}
		followed[tour_position] = this->followStraightCameraPath(thread_state, tour_position == 0 ? this->home_pose : placement_ik.ik_solutions[static_cast<size_t>(order[tour_position - 1])].joints, to_pose, end_poses[tour_position]) ? 1 : 0;
	});
	std::vector<size_t> reconfiguration_edges;
	for (size_t tour_position = 0; tour_position < order.size(); ++tour_position)
		if (!followed[tour_position])
			reconfiguration_edges.push_back(tour_position);
	if (arrival_poses)
		*arrival_poses = end_poses;
	this->line_check_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - timer_start).count();
	return reconfiguration_edges;
}

// A: a GTSP choice pair follows; B: only IK from 50 random postures does; C: none found.
void Optimizer::logReconfigurationCauses(const TourSolution& solution)
{
	PlacementIkSolutions placement_ik = solution.placement_ik;
	const std::vector<int>& order = solution.order;
	const std::vector<size_t> reconfiguration_edges = this->getReconfigurationEdges(placement_ik, order);
	const std::vector<std::vector<Joints>> gtsp_choices = this->collectIkPoseCandidatesPerViewpointForGtsp(placement_ik);
	const closest_ik::SolveSettings& exact_solve_settings = this->settings.ik_settings.exact_solve_settings;
	const int num_wide_ik_starts = 50;
	const double same_pose_distance = 0.1;  // rad
	random_numbers::RandomNumberGenerator wide_ik_start_rng(12345);
	moveit::core::RobotState check_state(*this->state);
	std::vector<Joints> wide_ik_starts;
	for (int start_index = 0; start_index < num_wide_ik_starts; ++start_index)
	{
		Joints wide_ik_start;
		check_state.setToRandomPositions(this->group, wide_ik_start_rng);
		check_state.copyJointGroupPositions(this->group, wide_ik_start);
		wide_ik_starts.push_back(wide_ik_start);
	}
	auto get_wide_choices = [&](size_t viewpoint_index)
	{
		std::vector<Joints> wide_choices = gtsp_choices[viewpoint_index];
		const Eigen::Isometry3d target = this->getViewpointTarget(placement_ik.object_position, viewpoint_index);
		for (const Joints& wide_ik_start : wide_ik_starts)
		{
			closest_ik::Result result = closest_ik::Solve(this->scene, check_state, this->group, this->tool, target, wide_ik_start, exact_solve_settings);
			if (!result.exact)
				continue;
			result.q = this->unwrapFullTurns(result.q, placement_ik.ik_solutions[viewpoint_index].joints);
			if (std::none_of(wide_choices.begin(), wide_choices.end(), [&](const Joints& wide_choice) { return joint_travel::JointDistance(wide_choice, result.q, this->counted_joints) < same_pose_distance; }))
				wide_choices.push_back(result.q);
		}
		return wide_choices;
	};
	// Followable pairs, and those that also keep the edge before and after followable.
	auto count_followable_pairs = [&](size_t tour_position, const std::vector<Joints>& from_choices, const std::vector<Joints>& to_choices, int& num_keeping_neighbor_edges)
	{
		int num_followable = 0;
		num_keeping_neighbor_edges = 0;
		Joints end_pose;
		for (const Joints& from_choice : from_choices)
			for (const Joints& to_choice : to_choices)
			{
				if (!this->followStraightCameraPath(check_state, from_choice, to_choice, end_pose))
					continue;
				++num_followable;
				const bool keeps_edge_before = tour_position < 2 || this->followStraightCameraPath(check_state, placement_ik.ik_solutions[static_cast<size_t>(order[tour_position - 2])].joints, from_choice, end_pose);
				const bool keeps_edge_after = tour_position + 1 >= order.size() || this->followStraightCameraPath(check_state, to_choice, placement_ik.ik_solutions[static_cast<size_t>(order[tour_position + 1])].joints, end_pose);
				if (keeps_edge_before && keeps_edge_after)
					++num_keeping_neighbor_edges;
			}
		return num_followable;
	};
	int num_cause_a = 0, num_cause_b = 0, num_cause_c = 0, num_local_fix_a = 0, num_local_fix_b = 0;
	for (size_t tour_position : reconfiguration_edges)
	{
		const size_t from_viewpoint = static_cast<size_t>(order[tour_position - 1]);
		const size_t to_viewpoint = static_cast<size_t>(order[tour_position]);
		int num_gtsp_keeping = 0;
		const int num_gtsp_followable = count_followable_pairs(tour_position, gtsp_choices[from_viewpoint], gtsp_choices[to_viewpoint], num_gtsp_keeping);
		const std::vector<Joints> wide_from_choices = get_wide_choices(from_viewpoint);
		const std::vector<Joints> wide_to_choices = get_wide_choices(to_viewpoint);
		int num_wide_keeping = 0;
		const int num_wide_followable = count_followable_pairs(tour_position, wide_from_choices, wide_to_choices, num_wide_keeping);
		char cause = 'C';
		if (num_gtsp_followable > 0)
		{
			cause = 'A';
			++num_cause_a;
			num_local_fix_a += num_gtsp_keeping > 0 ? 1 : 0;
		}
		else if (num_wide_followable > 0)
		{
			cause = 'B';
			++num_cause_b;
			num_local_fix_b += num_wide_keeping > 0 ? 1 : 0;
		}
		else
			++num_cause_c;
		const std::string break_reason = this->traceStraightCameraPath(check_state, placement_ik.ik_solutions[from_viewpoint].joints, placement_ik.ik_solutions[to_viewpoint].joints).first;
		RCLCPP_INFO(this->node->get_logger(), "reconfiguration break at tour position %zu (viewpoint %zu -> %zu): %s", tour_position, from_viewpoint, to_viewpoint, break_reason.c_str());
		RCLCPP_INFO(this->node->get_logger(), "reconfiguration cause %c at tour position %zu (viewpoint %zu -> %zu): GTSP choices %zu x %zu, followable pairs %d (%d keep both neighbour edges); wide choices %zu x %zu, followable pairs %d (%d keep both neighbour edges)", cause, tour_position, from_viewpoint, to_viewpoint, gtsp_choices[from_viewpoint].size(), gtsp_choices[to_viewpoint].size(), num_gtsp_followable, num_gtsp_keeping, wide_from_choices.size(), wide_to_choices.size(), num_wide_followable, num_wide_keeping);
	}
	RCLCPP_INFO(this->node->get_logger(), "reconfiguration causes: %zu edges (solution says %d): A GTSP had a pair %d (%d fixable without breaking neighbour edges), B only wider IK %d (%d fixable), C none found %d", reconfiguration_edges.size(), solution.num_reconfigurations, num_cause_a, num_local_fix_a, num_cause_b, num_local_fix_b, num_cause_c);
}

// For every detour edge (its straight joint move collides): A another GTSP choice pair is collision-free, B only IK from 50 random postures gives a free pair, C none found.
void Optimizer::logDetourCauses(const TourSolution& solution)
{
	PlacementIkSolutions placement_ik = solution.placement_ik;
	const std::vector<int>& order = solution.order;
	const std::vector<size_t> detour_edges = this->getBlockedEdges(placement_ik, order);
	const std::vector<std::vector<Joints>> gtsp_choices = this->collectIkPoseCandidatesPerViewpointForGtsp(placement_ik);
	const closest_ik::SolveSettings& exact_solve_settings = this->settings.ik_settings.exact_solve_settings;
	const int num_wide_ik_starts = 50;
	const double same_pose_distance = 0.1;  // rad
	random_numbers::RandomNumberGenerator wide_ik_start_rng(12345);
	moveit::core::RobotState check_state(*this->state);
	std::vector<Joints> wide_ik_starts;
	for (int start_index = 0; start_index < num_wide_ik_starts; ++start_index)
	{
		Joints wide_ik_start;
		check_state.setToRandomPositions(this->group, wide_ik_start_rng);
		check_state.copyJointGroupPositions(this->group, wide_ik_start);
		wide_ik_starts.push_back(wide_ik_start);
	}
	auto get_wide_choices = [&](size_t viewpoint_index)
	{
		std::vector<Joints> wide_choices = gtsp_choices[viewpoint_index];
		const Eigen::Isometry3d target = this->getViewpointTarget(placement_ik.object_position, viewpoint_index);
		for (const Joints& wide_ik_start : wide_ik_starts)
		{
			closest_ik::Result result = closest_ik::Solve(this->scene, check_state, this->group, this->tool, target, wide_ik_start, exact_solve_settings);
			if (!result.exact)
				continue;
			result.q = this->unwrapFullTurns(result.q, placement_ik.ik_solutions[viewpoint_index].joints);
			if (std::none_of(wide_choices.begin(), wide_choices.end(), [&](const Joints& wide_choice) { return joint_travel::JointDistance(wide_choice, result.q, this->counted_joints) < same_pose_distance; }))
				wide_choices.push_back(result.q);
		}
		return wide_choices;
	};
	// Pairs with a collision-free joint move, and those that also keep the edge before and after free.
	auto count_free_pairs = [&](size_t tour_position, const std::vector<Joints>& from_choices, const std::vector<Joints>& to_choices, int& num_keeping_neighbor_edges)
	{
		int num_free = 0;
		num_keeping_neighbor_edges = 0;
		for (const Joints& from_choice : from_choices)
			for (const Joints& to_choice : to_choices)
			{
				if (!this->isStraightJointMoveCollisionFree(check_state, from_choice, to_choice))
					continue;
				++num_free;
				const bool keeps_edge_before = tour_position < 2 || this->isStraightJointMoveCollisionFree(check_state, placement_ik.ik_solutions[static_cast<size_t>(order[tour_position - 2])].joints, from_choice);
				const bool keeps_edge_after = tour_position + 1 >= order.size() || this->isStraightJointMoveCollisionFree(check_state, to_choice, placement_ik.ik_solutions[static_cast<size_t>(order[tour_position + 1])].joints);
				if (keeps_edge_before && keeps_edge_after)
					++num_keeping_neighbor_edges;
			}
		return num_free;
	};
	int num_cause_a = 0, num_cause_b = 0, num_cause_c = 0, num_local_fix_a = 0, num_local_fix_b = 0;
	for (size_t detour_edge : detour_edges)
	{
		const size_t tour_position = detour_edge;
		const size_t from_viewpoint = static_cast<size_t>(order[tour_position - 1]);
		const size_t to_viewpoint = static_cast<size_t>(order[tour_position]);
		int num_gtsp_keeping = 0;
		const int num_gtsp_free = count_free_pairs(tour_position, gtsp_choices[from_viewpoint], gtsp_choices[to_viewpoint], num_gtsp_keeping);
		const std::vector<Joints> wide_from_choices = get_wide_choices(from_viewpoint);
		const std::vector<Joints> wide_to_choices = get_wide_choices(to_viewpoint);
		int num_wide_keeping = 0;
		const int num_wide_free = count_free_pairs(tour_position, wide_from_choices, wide_to_choices, num_wide_keeping);
		char cause = 'C';
		if (num_gtsp_free > 0)
		{
			cause = 'A';
			++num_cause_a;
			num_local_fix_a += num_gtsp_keeping > 0 ? 1 : 0;
		}
		else if (num_wide_free > 0)
		{
			cause = 'B';
			++num_cause_b;
			num_local_fix_b += num_wide_keeping > 0 ? 1 : 0;
		}
		else
			++num_cause_c;
		RCLCPP_INFO(this->node->get_logger(), "detour cause %c at tour position %zu (viewpoint %zu -> %zu): GTSP choices %zu x %zu, collision-free pairs %d (%d keep both neighbour edges); wide choices %zu x %zu, collision-free pairs %d (%d keep both neighbour edges)", cause, tour_position, from_viewpoint, to_viewpoint, gtsp_choices[from_viewpoint].size(), gtsp_choices[to_viewpoint].size(), num_gtsp_free, num_gtsp_keeping, wide_from_choices.size(), wide_to_choices.size(), num_wide_free, num_wide_keeping);
	}
	RCLCPP_INFO(this->node->get_logger(), "detour causes: %zu edges, A GTSP had a collision-free pair %d (%d fixable without breaking neighbour edges), B only wider IK %d (%d fixable), C none found %d", detour_edges.size(), num_cause_a, num_local_fix_a, num_cause_b, num_local_fix_b, num_cause_c);
}

// Whether the camera path is followable and its end pose; path cached.
bool Optimizer::followStraightCameraPath(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose, Joints& end_pose)
{
	const std::pair<Joints, Joints> cache_key(from_pose, to_pose);
	{
		std::lock_guard<std::mutex> lock(this->straight_path_cache_mutex);
		const auto cached = this->straight_path_cache.find(cache_key);
		if (cached != this->straight_path_cache.end())
		{
			end_pose = cached->second.second;
			return cached->second.first;
		}
	}
	const auto [break_reason, path] = this->traceStraightCameraPath(state, from_pose, to_pose);
	const bool is_followed = break_reason.empty();
	// On a failure this is where the line breaks.
	end_pose = path.back();
	std::lock_guard<std::mutex> lock(this->straight_path_cache_mutex);
	this->straight_path_cache[cache_key] = {is_followed, end_pose};
	if (is_followed)
		this->edge_path_cache[cache_key] = path;
	return is_followed;
}

// Straight camera path with an even turn, full IK at every step.
// Text is why it broke (empty: followed); the path ends there.
std::pair<std::string, std::vector<Joints>> Optimizer::traceStraightCameraPath(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const
{
	return this->traceCameraPath(state, from_pose, this->getCameraPose(state, to_pose));
}

Eigen::Isometry3d Optimizer::getCameraPose(moveit::core::RobotState& state, const Joints& pose) const
{
	state.setJointGroupPositions(this->group, pose);
	state.update();
	return state.getGlobalLinkTransform(this->tool);
}

int Optimizer::computeNumCameraSteps(double camera_travel, double camera_turn) const
{
	const TourSettings& tour_settings = this->settings.tour_settings;
	return std::max(1, static_cast<int>(std::ceil(std::max(camera_travel / tour_settings.reconfiguration_check_camera_move_per_step, camera_turn / (tour_settings.reconfiguration_check_camera_turn_per_step_deg * radians_per_degree)))));
}

std::pair<std::string, std::vector<Joints>> Optimizer::traceCameraPath(moveit::core::RobotState& state, const Joints& from_pose, const Eigen::Isometry3d& to_camera) const
{
	const Eigen::Isometry3d from_camera = this->getCameraPose(state, from_pose);
	const Eigen::Quaterniond from_rotation(from_camera.rotation());
	const Eigen::Quaterniond to_rotation(to_camera.rotation());
	const double camera_travel = (to_camera.translation() - from_camera.translation()).norm();
	const int num_steps = this->computeNumCameraSteps(camera_travel, from_rotation.angularDistance(to_rotation));
	Joints pose = from_pose;
	std::vector<Joints> path = {from_pose};
	for (int step = 1; step <= num_steps; ++step)
	{
		const double share = static_cast<double>(step) / static_cast<double>(num_steps);
		Eigen::Isometry3d camera = Eigen::Isometry3d::Identity();
		camera.translation() = (1.0 - share) * from_camera.translation() + share * to_camera.translation();
		camera.linear() = from_rotation.slerp(share, to_rotation).toRotationMatrix();
		Joints next_pose = pose;
		std::string break_reason = this->solveLineStep(state, camera, next_pose);
		if (break_reason.empty())
			break_reason = this->describeBadJointStep(pose, next_pose);
		if (break_reason.empty() && !scene_geometry::IsStateValid(this->scene, &state, this->group, next_pose.data()))
			break_reason = this->describeCollision(state, next_pose);
		if (!break_reason.empty())
			return {"at " + std::to_string(static_cast<int>(100.0 * share)) + "%: " + break_reason, path};
		pose = next_pose;
		path.push_back(pose);
	}
	// End on an exact pose (with margins) when one is a small step away.
	const closest_ik::Result arrival = closest_ik::Solve(this->scene, state, this->group, this->tool, to_camera, pose, this->settings.ik_settings.exact_solve_settings);
	if (arrival.exact && this->describeBadJointStep(path[path.size() - 2], arrival.q).empty())
		path.back() = arrival.q;
	return {"", path};
}

// Full IK from the previous pose; joints at a limit hold, the others take over.
std::string Optimizer::solveLineStep(moveit::core::RobotState& state, const Eigen::Isometry3d& camera, Joints& pose) const
{
	const int max_iterations = 20;
	const closest_ik::SolveSettings& exact_solve_settings = this->settings.ik_settings.exact_solve_settings;
	std::string limited_joint_name;
	for (int iteration = 0; iteration <= max_iterations; ++iteration)
	{
		state.setJointGroupPositions(this->group, pose);
		state.update();
		const scene_geometry::Vector6d pose_error = closest_ik::GetPoseError(camera, state.getGlobalLinkTransform(this->tool), exact_solve_settings.ignore_roll);
		if (pose_error.head<3>().norm() < exact_solve_settings.exact_position_tolerance && pose_error.tail<3>().norm() < exact_solve_settings.exact_rotation_tolerance)
			return "";
		if (iteration == max_iterations)
			break;
		Eigen::MatrixXd jacobian = closest_ik::GetToolJacobian(state, this->group, this->tool, pose, exact_solve_settings.ignore_roll);
		Eigen::VectorXd joint_step = scene_geometry::DampedPinv(jacobian, this->settings.ik_settings.jacobian_damping) * pose_error;
		// Drop joints that would leave their range, then solve again with the rest.
		for (bool has_new_limit = true; has_new_limit;)
		{
			has_new_limit = false;
			for (size_t joint_index = 0; joint_index < pose.size(); ++joint_index)
			{
				const moveit::core::VariableBounds& bounds = this->getJointBounds(joint_index);
				const Eigen::Index column = static_cast<Eigen::Index>(joint_index);
				const double moved = pose[joint_index] + joint_step(column);
				if (!bounds.position_bounded_ || jacobian.col(column).isZero() || (moved >= bounds.min_position_ && moved <= bounds.max_position_))
					continue;
				jacobian.col(column).setZero();
				limited_joint_name = this->group->getActiveJointModels()[joint_index]->getName();
				has_new_limit = true;
			}
			if (has_new_limit)
				joint_step = scene_geometry::DampedPinv(jacobian, this->settings.ik_settings.jacobian_damping) * pose_error;
		}
		pose = AddToJoints(pose, joint_step);
	}
	if (!limited_joint_name.empty())
		return limited_joint_name + " passes its limit";
	return "no exact IK";
}

// Once per run: viewpoint pairs whose straight camera line hits the object.
// Camera and object poses move together, so the object's position doesn't matter.
void Optimizer::findLinesThroughObject(const Eigen::Vector3d& object_position)
{
	if (!this->is_line_through_object.empty())
		return;
	this->placeObjectAt(object_position);
	// One surface point per 3 mm box is dense enough for a 1 cm camera.
	std::map<std::array<int, 3>, std::vector<Eigen::Vector3d>> surface_grid;
	{
		planning_scene_monitor::LockedPlanningSceneRO locked(this->scene);
		const collision_detection::World::ObjectConstPtr object = locked->getWorld()->getObject("object");
		const shapes::Mesh* mesh = static_cast<const shapes::Mesh*>(object->shapes_.front().get());
		std::set<std::array<int, 3>> taken_boxes;
		for (unsigned int vertex_index = 0; vertex_index < mesh->vertex_count; ++vertex_index)
		{
			const Eigen::Vector3d point = object->global_shape_poses_.front() * Eigen::Vector3d(mesh->vertices[3 * vertex_index], mesh->vertices[3 * vertex_index + 1], mesh->vertices[3 * vertex_index + 2]);
			if (taken_boxes.insert({static_cast<int>(std::floor(point.x() / 0.003)), static_cast<int>(std::floor(point.y() / 0.003)), static_cast<int>(std::floor(point.z() / 0.003))}).second)
				surface_grid[GetGridCell(point)].push_back(point);
		}
	}
	const size_t num_viewpoints = this->viewpoints.size();
	this->is_line_through_object.assign(num_viewpoints * num_viewpoints, 0);
	this->runInParallel(num_viewpoints, [&](moveit::core::RobotState&, size_t from_viewpoint)
	{
		const Eigen::Isometry3d from_camera = this->getViewpointTarget(object_position, from_viewpoint);
		for (size_t to_viewpoint = from_viewpoint + 1; to_viewpoint < num_viewpoints; ++to_viewpoint)
		{
			const Eigen::Isometry3d to_camera = this->getViewpointTarget(object_position, to_viewpoint);
			const Eigen::Quaterniond from_rotation(from_camera.rotation());
			const Eigen::Quaterniond to_rotation(to_camera.rotation());
			const int num_steps = this->computeNumCameraSteps((to_camera.translation() - from_camera.translation()).norm(), from_rotation.angularDistance(to_rotation));
			for (int step = 1; step < num_steps; ++step)
			{
				const double share = static_cast<double>(step) / static_cast<double>(num_steps);
				Eigen::Isometry3d camera = Eigen::Isometry3d::Identity();
				camera.translation() = (1.0 - share) * from_camera.translation() + share * to_camera.translation();
				camera.linear() = from_rotation.slerp(share, to_rotation).toRotationMatrix();
				if (!IsCameraTouchingSurface(camera, surface_grid))
					continue;
				this->is_line_through_object[from_viewpoint * num_viewpoints + to_viewpoint] = 1;
				this->is_line_through_object[to_viewpoint * num_viewpoints + from_viewpoint] = 1;
				break;
			}
		}
	});
	const size_t num_blocked_pairs = static_cast<size_t>(std::count(this->is_line_through_object.begin(), this->is_line_through_object.end(), 1)) / 2;
	RCLCPP_INFO(this->node->get_logger(), "straight camera line hits the object for %zu of %zu viewpoint pairs", num_blocked_pairs, num_viewpoints * (num_viewpoints - 1) / 2);
}

bool Optimizer::isLineThroughObject(size_t from_viewpoint, size_t to_viewpoint) const
{
	return this->is_line_through_object[from_viewpoint * this->viewpoints.size() + to_viewpoint] != 0;
}

// Empty if no joint jumps or passes its limit.
std::string Optimizer::describeBadJointStep(const Joints& before, const Joints& after) const
{
	for (size_t joint_index = 0; joint_index < after.size(); ++joint_index)
	{
		const std::string joint_name = this->group->getActiveJointModels()[joint_index]->getName();
		const double jump_deg = std::abs(after[joint_index] - before[joint_index]) / radians_per_degree;
		if (jump_deg > this->settings.tour_settings.path_check_max_joint_jump_deg)
			return joint_name + " jumps " + std::to_string(static_cast<int>(jump_deg)) + " deg";
		const moveit::core::VariableBounds& bounds = this->getJointBounds(joint_index);
		if (bounds.position_bounded_ && (after[joint_index] < bounds.min_position_ || after[joint_index] > bounds.max_position_))
			return joint_name + " passes its limit";
	}
	return "";
}

std::string Optimizer::describeCollision(moveit::core::RobotState& state, const Joints& pose) const
{
	state.setJointGroupPositions(this->group, pose);
	state.update();
	collision_detection::CollisionRequest request;
	request.group_name = this->group->getName();
	request.contacts = true;
	request.max_contacts = 10;
	collision_detection::CollisionResult result;
	planning_scene_monitor::LockedPlanningSceneRO locked(this->scene);
	locked->checkCollision(request, result, state);
	if (result.contacts.empty())
		return "invalid state";
	return "collision " + result.contacts.begin()->first.first + " - " + result.contacts.begin()->first.second;
}

// Per broken camera line: why, and what room KME can push against.
void Optimizer::logReconfigurationBreaks(const TourSolution& solution, int iteration)
{
	for (size_t tour_position : this->getReconfigurationEdges(solution.placement_ik, solution.order))
	{
		const size_t from_viewpoint = static_cast<size_t>(solution.order[tour_position - 1]);
		const size_t to_viewpoint = static_cast<size_t>(solution.order[tour_position]);
		moveit::core::RobotState path_state(*this->state);
		const auto [break_reason, path] = this->traceStraightCameraPath(path_state, solution.placement_ik.ik_solutions[from_viewpoint].joints, solution.placement_ik.ik_solutions[to_viewpoint].joints);
		const std::vector<room_margins::Margin> margins = this->getMarginsOfPose(*this->state, to_viewpoint, path.back(), miss_blocking_multiple, 1.0);
		std::string tightest = "none";
		double smallest_share = std::numeric_limits<double>::infinity();
		for (const room_margins::Margin& margin : margins)
		{
			if (margin.value / margin.floor >= smallest_share)
				continue;
			smallest_share = margin.value / margin.floor;
			tightest = margin.name + " at " + std::to_string(smallest_share).substr(0, 5) + " floors";
		}
		RCLCPP_INFO(this->node->get_logger(), "iteration %d break viewpoint %zu -> %zu: %s | KME margins %zu, tightest %s", iteration, from_viewpoint, to_viewpoint, break_reason.c_str(), margins.size(), tightest.c_str());
	}
}

// Each joint goes directly to its goal; empty on a collision.
std::vector<Joints> Optimizer::traceStraightJointPath(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const
{
	const int num_steps = std::max(1, static_cast<int>(std::ceil(GetLargestJointChange(from_pose, to_pose) / (joint_path_check_step_deg * radians_per_degree))));
	std::vector<Joints> path = {from_pose};
	for (int step = 1; step <= num_steps; ++step)
	{
		const double share = static_cast<double>(step) / static_cast<double>(num_steps);
		Joints pose = from_pose;
		for (size_t joint_index = 0; joint_index < pose.size(); ++joint_index)
			pose[joint_index] += share * (to_pose[joint_index] - from_pose[joint_index]);
		if (!scene_geometry::IsStateValid(this->scene, &state, this->group, pose.data()))
			return {};
		path.push_back(pose);
	}
	return path;
}

// Camera backs off along its axis, joint move, then comes straight in.
std::vector<Joints> Optimizer::traceBackOffPath(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose, double back_off_distance) const
{
	const Eigen::Translation3d back_off(0.0, 0.0, -back_off_distance);
	const auto [leave_break_reason, leave_path] = this->traceCameraPath(state, from_pose, this->getCameraPose(state, from_pose) * back_off);
	if (!leave_break_reason.empty())
		return {};
	// Traced outward from the goal, so reversed it ends exactly there.
	const auto [approach_break_reason, approach_path] = this->traceCameraPath(state, to_pose, this->getCameraPose(state, to_pose) * back_off);
	if (!approach_break_reason.empty())
		return {};
	const std::vector<Joints> middle_path = this->traceStraightJointPath(state, leave_path.back(), approach_path.back());
	if (middle_path.empty())
		return {};
	std::vector<Joints> path = leave_path;
	path.insert(path.end(), middle_path.begin() + 1, middle_path.end());
	path.insert(path.end(), approach_path.rbegin() + 1, approach_path.rend());
	return path;
}

// Skips ahead to the farthest waypoint a straight joint move reaches.
std::vector<Joints> Optimizer::shortcutPath(moveit::core::RobotState& state, const std::vector<Joints>& path) const
{
	if (path.size() < 3)
		return path;
	std::vector<Joints> short_path = {path.front()};
	size_t from_index = 0;
	while (from_index + 1 < path.size())
	{
		size_t to_index = path.size() - 1;
		std::vector<Joints> segment;
		for (; to_index > from_index + 1; --to_index)
		{
			segment = this->traceStraightJointPath(state, path[from_index], path[to_index]);
			if (!segment.empty())
				break;
		}
		// The next waypoint is the planner's own step, kept as it is.
		if (to_index == from_index + 1)
			segment = {path[from_index], path[to_index]};
		short_path.insert(short_path.end(), segment.begin() + 1, segment.end());
		from_index = to_index;
	}
	return short_path;
}

// No straight camera path: joint move, back off, else OMPL.
std::vector<Joints> Optimizer::traceDetourWithoutPlanner(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const
{
	const std::vector<Joints> joint_path = this->traceStraightJointPath(state, from_pose, to_pose);
	if (!joint_path.empty())
		return joint_path;
	for (double back_off_distance : this->settings.tour_settings.back_off_distances)
	{
		const std::vector<Joints> back_off_path = this->traceBackOffPath(state, from_pose, to_pose, back_off_distance);
		if (!back_off_path.empty())
			return back_off_path;
	}
	return {};
}

// For an edge with no local detour: a guess on trial moves, else quick OMPL.
std::vector<Joints> Optimizer::planDetourPath(const Joints& from_pose, const Joints& to_pose)
{
	// Trial move: skip OMPL, the cost is guessed from the joint distance.
	if (this->is_guessing_detours)
	{
		this->guessed_edges.insert({from_pose, to_pose});
		return {from_pose, to_pose};
	}
	const std::chrono::steady_clock::time_point timer_start = std::chrono::steady_clock::now();
	const std::vector<Joints> ompl_path = this->planQuickOmplPath(from_pose, to_pose);
	const double ompl_try_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - timer_start).count();
	this->ompl_seconds += ompl_try_seconds;
	++this->num_ompl_tries;
	if (ompl_path.empty())
		++this->num_ompl_failures;
	else
		this->longest_ompl_success_seconds = std::max(this->longest_ompl_success_seconds, ompl_try_seconds);
	moveit::core::RobotState path_state(*this->state);
	return this->shortcutPath(path_state, ompl_path);
}

// One short OMPL attempt; empty if it fails.
std::vector<Joints> Optimizer::planQuickOmplPath(const Joints& from_pose, const Joints& to_pose)
{
	if (!this->quick_ompl_pipeline)
	{
		for (const char* logger_name : {"moveit.ompl_planning", "moveit.ros_planning", "moveit_ros"})
			if (rcutils_logging_set_logger_level(logger_name, RCUTILS_LOG_SEVERITY_ERROR) != RCUTILS_RET_OK)
				RCLCPP_WARN(this->node->get_logger(), "Failed to quiet %s logger", logger_name);
		this->quick_ompl_pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(this->model, this->node, "ompl");
		this->quick_ompl_pipeline->displayComputedMotionPlans(false);
		this->quick_ompl_pipeline->checkSolutionPaths(false);
	}
	const planning_scene::PlanningSceneConstPtr current_scene = this->scene->getPlanningScene();
	moveit::core::RobotState start_state(*this->state);
	start_state.setJointGroupPositions(this->group, from_pose);
	start_state.update();
	moveit::core::RobotState goal_state(*this->state);
	goal_state.setJointGroupPositions(this->group, to_pose);
	goal_state.update();
	if (!current_scene->isStateValid(start_state, this->group->getName()) || !current_scene->isStateValid(goal_state, this->group->getName()))
		return {};
	planning_interface::MotionPlanRequest request;
	request.group_name = this->group->getName();
	request.allowed_planning_time = this->settings.tour_settings.quick_ompl_time;
	request.num_planning_attempts = 1;
	moveit::core::robotStateToRobotStateMsg(start_state, request.start_state);
	request.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(goal_state, this->group));
	planning_interface::MotionPlanResponse response;
	if (!this->quick_ompl_pipeline->generatePlan(current_scene, request, response) || !response.trajectory_)
		return {};
	std::vector<Joints> path(response.trajectory_->getWayPointCount());
	for (size_t waypoint_index = 0; waypoint_index < path.size(); ++waypoint_index)
		response.trajectory_->getWayPoint(waypoint_index).copyJointGroupPositions(this->group, path[waypoint_index]);
	return path;
}

// The edge cost's terms, summed along the path; the failed cost if empty.
double Optimizer::computePathCost(const std::vector<Joints>& path) const
{
	if (path.empty())
		return this->settings.tour_settings.failed_edge_cost;
	const joint_travel::EdgeWeights& weights = this->settings.tour_settings.edge_weights;
	double length = 0.0;
	std::vector<double> turns(path.front().size(), 0.0);
	for (size_t waypoint_index = 1; waypoint_index < path.size(); ++waypoint_index)
	{
		length += joint_travel::JointDistance(path[waypoint_index - 1], path[waypoint_index], this->counted_joints);
		for (int joint_index : this->counted_joints)
			turns[static_cast<size_t>(joint_index)] += std::abs(path[waypoint_index][static_cast<size_t>(joint_index)] - path[waypoint_index - 1][static_cast<size_t>(joint_index)]);
	}
	double time = 0.0;
	if (weights.time > 0.0)
		time = weights.time * joint_travel::StraightMoveTime(path.front(), path.back(), weights.max_velocity, weights.max_acceleration);
	const double cost = weights.joint_distance * length + weights.max_turn * *std::max_element(turns.begin(), turns.end()) + time;
	if (this->guessed_edges.count({path.front(), path.back()}) != 0)
		return this->settings.tour_settings.detour_guess_factor * cost;
	return cost;
}

// Per edge: the straight camera path, else a quick OMPL path; empty if both fail.
// Once per descent; IK parts are summed over the threads.
void Optimizer::logReachTimes(const std::string& outcome)
{
	if (this->has_logged_reach_times)
		return;
	this->has_logged_reach_times = true;
	RCLCPP_INFO(this->node->get_logger(), "reach phase (s), %s: total %.2f, IK %.2f, reach direction %.2f, KME margins %.2f | thread s: exact IK %.2f, random starts %.2f, closest IK %.2f | closest solves %d, mean steps %.1f, at step limit %d, clearance pushes %d", outcome.c_str(), std::chrono::duration<double>(std::chrono::steady_clock::now() - this->start_time).count(), this->ik_seconds, this->reach_direction_seconds, this->miss_margin_seconds, 1e-9 * static_cast<double>(this->exact_ik_nanoseconds), 1e-9 * static_cast<double>(this->random_ik_nanoseconds), 1e-9 * static_cast<double>(this->closest_ik_nanoseconds), this->num_closest_solves.load(), static_cast<double>(this->num_closest_steps) / std::max(1, this->num_closest_solves.load()), this->num_capped_closest_solves.load(), this->num_clearance_pushes.load());
	RCLCPP_INFO(this->node->get_logger(), "IK solves ended by: start pose %d, fallback pose %d, random start %d, closest IK %d, unsolved %d", this->num_solved_by_start_pose.load(), this->num_solved_by_fallback_pose.load(), this->num_solved_by_random_start.load(), this->num_solved_by_closest_ik.load(), this->num_left_unsolved.load());
}

void Optimizer::dropGuessedEdges()
{
	for (const std::pair<Joints, Joints>& cache_key : this->guessed_edges)
		this->edge_path_cache.erase(cache_key);
	this->guessed_edges.clear();
}

std::vector<std::vector<Joints>> Optimizer::getTourEdgePaths(const PlacementIkSolutions& placement_ik, const std::vector<int>& order)
{
	// Places the object and caches every followable edge's path.
	this->getReconfigurationEdges(placement_ik, order);
	// A tour with misses is temporary: guess its detours instead of running OMPL.
	const bool was_guessing = this->is_guessing_detours;
	const bool is_temporary_tour = this->settings.method_switches.use_tour_before_reached && !this->isAllReached(placement_ik);
	if (is_temporary_tour && this->settings.tour_settings.detour_guess_factor > 0.0)
		this->is_guessing_detours = true;
	// Real tours must not reuse guessed paths.
	if (!this->is_guessing_detours)
		this->dropGuessedEdges();
	// Local detours of different edges are independent, so trace them in parallel.
	const std::chrono::steady_clock::time_point local_timer_start = std::chrono::steady_clock::now();
	std::vector<std::pair<Joints, Joints>> uncached_keys;
	for (size_t tour_position = 1; tour_position < order.size(); ++tour_position)
	{
		const std::pair<Joints, Joints> cache_key(placement_ik.ik_solutions[static_cast<size_t>(order[tour_position - 1])].joints, placement_ik.ik_solutions[static_cast<size_t>(order[tour_position])].joints);
		if (this->edge_path_cache.count(cache_key) == 0)
			uncached_keys.push_back(cache_key);
	}
	std::vector<std::vector<Joints>> local_paths(uncached_keys.size());
	this->runInParallel(uncached_keys.size(), [&](moveit::core::RobotState& thread_state, size_t key_index)
	{
		local_paths[key_index] = this->traceDetourWithoutPlanner(thread_state, uncached_keys[key_index].first, uncached_keys[key_index].second);
	});
	for (size_t key_index = 0; key_index < uncached_keys.size(); ++key_index)
		if (!local_paths[key_index].empty())
			this->edge_path_cache.emplace(uncached_keys[key_index], local_paths[key_index]);
	this->detour_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - local_timer_start).count();
	std::vector<std::vector<Joints>> edge_paths;
	for (size_t tour_position = 1; tour_position < order.size(); ++tour_position)
	{
		const std::pair<Joints, Joints> cache_key(placement_ik.ik_solutions[static_cast<size_t>(order[tour_position - 1])].joints, placement_ik.ik_solutions[static_cast<size_t>(order[tour_position])].joints);
		auto cached = this->edge_path_cache.find(cache_key);
		if (cached == this->edge_path_cache.end())
		{
			const std::chrono::steady_clock::time_point timer_start = std::chrono::steady_clock::now();
			cached = this->edge_path_cache.emplace(cache_key, this->planDetourPath(cache_key.first, cache_key.second)).first;
			this->detour_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - timer_start).count();
		}
		edge_paths.push_back(cached->second);
	}
	this->is_guessing_detours = was_guessing;
	return edge_paths;
}

// Tour positions whose straight joint move collides.
std::vector<size_t> Optimizer::getBlockedEdges(const PlacementIkSolutions& placement_ik, const std::vector<int>& order)
{
	if (order.empty())
		return {};
	this->placeObjectAt(placement_ik.object_position);
	std::vector<char> is_blocked(order.size(), 0);  // char, not bool: written from several threads
	this->runInParallel(order.size(), [&](moveit::core::RobotState& thread_state, size_t tour_position)
	{
		// The move from home is not part of the path.
		if (tour_position == 0)
			return;
		const Joints& from_pose = placement_ik.ik_solutions[static_cast<size_t>(order[tour_position - 1])].joints;
		const Joints& to_pose = placement_ik.ik_solutions[static_cast<size_t>(order[tour_position])].joints;
		is_blocked[tour_position] = this->isStraightJointMoveCollisionFree(thread_state, from_pose, to_pose) ? 0 : 1;
	});
	std::vector<size_t> blocked_edges;
	for (size_t tour_position = 0; tour_position < order.size(); ++tour_position)
		if (is_blocked[tour_position])
			blocked_edges.push_back(tour_position);
	return blocked_edges;
}

// The first pose on the straight joint move that collides; empty if the move is free.
Joints Optimizer::findFirstCollidingPoseOnJointMove(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const
{
	const double check_step = 0.02;  // rad
	const int num_checks = std::max(1, static_cast<int>(std::ceil(GetLargestJointChange(from_pose, to_pose) / check_step)));
	Joints interpolated_pose(from_pose.size());
	// From the start pose on: home is not an IK pose and may touch the object.
	for (int check_index = 0; check_index < num_checks; ++check_index)
	{
		const double fraction = static_cast<double>(check_index) / num_checks;
		for (size_t joint_index = 0; joint_index < from_pose.size(); ++joint_index)
			interpolated_pose[joint_index] = from_pose[joint_index] + fraction * (to_pose[joint_index] - from_pose[joint_index]);
		if (!scene_geometry::IsStateValid(this->scene, &state, this->group, interpolated_pose.data()))
			return interpolated_pose;
	}
	return Joints();
}

bool Optimizer::isStraightJointMoveCollisionFree(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const
{
	return this->findFirstCollidingPoseOnJointMove(state, from_pose, to_pose).empty();
}

PlacementIkSolutions Optimizer::unwrapFullTurnsAlongTour(const PlacementIkSolutions& placement_ik, const std::vector<int>& order) const
{
	PlacementIkSolutions unwrapped_ik = placement_ik;
	const Joints* previous = &this->home_pose;
	for (int viewpoint : order)
	{
		Joints& pose = unwrapped_ik.ik_solutions[static_cast<size_t>(viewpoint)].joints;
		pose = this->unwrapFullTurns(pose, *previous);
		previous = &pose;
	}
	return unwrapped_ik;
}

// Shifts full-turn joints by whole turns toward the reference.
Joints Optimizer::unwrapFullTurns(const Joints& pose, const Joints& reference) const
{
	Joints unwrapped_pose = pose;
	const size_t num_joints = this->group->getActiveJointModels().size();
	const double full_turn = 2.0 * M_PI;
	for (size_t joint_index = 0; joint_index < unwrapped_pose.size() && joint_index < num_joints && joint_index < reference.size(); ++joint_index)
	{
		const moveit::core::VariableBounds& bounds = this->getJointBounds(joint_index);
		if (bounds.position_bounded_ && bounds.max_position_ - bounds.min_position_ < full_turn)
			continue;
		const double turns = std::round((reference[joint_index] - unwrapped_pose[joint_index]) / full_turn);
		for (double shift : {turns, turns - 1.0, turns + 1.0})
		{
			const double value = unwrapped_pose[joint_index] + shift * full_turn;
			const bool inside = !bounds.position_bounded_ || (value >= bounds.min_position_ && value <= bounds.max_position_);
			if (inside && std::abs(value - reference[joint_index]) < std::abs(unwrapped_pose[joint_index] - reference[joint_index]))
				unwrapped_pose[joint_index] = value;
		}
	}
	return unwrapped_pose;
}

// ---------------------------------------------------------------- Small helpers

std::vector<Joints> Optimizer::getPosesInTourOrder(const PlacementIkSolutions& placement_ik, const std::vector<int>& order) const
{
	std::vector<Joints> tour_poses;
	for (int viewpoint : order)
		tour_poses.push_back(placement_ik.ik_solutions[static_cast<size_t>(viewpoint)].joints);
	return tour_poses;
}

// Smallest distance of any counted joint to its limit.
double Optimizer::computeSmallestJointMargin(const std::vector<Joints>& joint_poses) const
{
	double smallest_margin = std::numeric_limits<double>::infinity();
	for (const Joints& pose : joint_poses)
		for (int joint_index : this->counted_joints)
		{
			const moveit::core::VariableBounds& bounds = this->getJointBounds(static_cast<size_t>(joint_index));
			if (!bounds.position_bounded_)
				continue;
			const double value = pose[static_cast<size_t>(joint_index)];
			smallest_margin = std::min(smallest_margin, std::min(value - bounds.min_position_, bounds.max_position_ - value));
		}
	return smallest_margin;
}

const joint_travel::EdgeWeights& Optimizer::getEdgeWeights() const
{
	return this->settings.tour_settings.edge_weights;
}

const std::vector<int>& Optimizer::getCountedJoints() const
{
	return this->counted_joints;
}

std::vector<Joints> Optimizer::convertIkSolutionsToVectorOfJoints(const PlacementIkSolutions& placement_ik) const
{
	std::vector<Joints> joints;
	for (const IkSolution& pose : placement_ik.ik_solutions)
		joints.push_back(pose.joints);
	return joints;
}

const moveit::core::VariableBounds& Optimizer::getJointBounds(size_t joint_index) const
{
	return this->group->getActiveJointModels()[joint_index]->getVariableBounds()[0];
}

std::vector<size_t> Optimizer::getReachedViewpointIndices(const PlacementIkSolutions& placement_ik) const
{
	std::vector<size_t> viewpoint_indices;
	for (size_t viewpoint_index = 0; viewpoint_index < this->viewpoints.size(); ++viewpoint_index)
		if (placement_ik.is_reached[viewpoint_index])
			viewpoint_indices.push_back(viewpoint_index);
	return viewpoint_indices;
}

std::vector<size_t> Optimizer::getMissedViewpointIndices(const PlacementIkSolutions& placement_ik) const
{
	std::vector<size_t> viewpoint_indices;
	for (size_t viewpoint_index = 0; viewpoint_index < this->viewpoints.size(); ++viewpoint_index)
		if (!placement_ik.is_reached[viewpoint_index])
			viewpoint_indices.push_back(viewpoint_index);
	return viewpoint_indices;
}

Eigen::Isometry3d Optimizer::getViewpointTarget(const Eigen::Vector3d& object_position, size_t viewpoint_index) const
{
	return scene_geometry::Translation(object_position) * this->viewpoints[viewpoint_index];
}

void Optimizer::placeObjectAt(const Eigen::Vector3d& object_position)
{
	scene_geometry::MoveObject(this->scene, scene_geometry::MakeIsometry(object_position, this->object_rotation));
}

Eigen::Vector3d Optimizer::clampToSearchBox(const Eigen::Vector3d& position) const
{
	return position.cwiseMax(this->settings.descent_limits.search_box_lower_bound).cwiseMin(this->settings.descent_limits.search_box_upper_bound);
}

bool Optimizer::isAllReached(const PlacementIkSolutions& placement_ik) const
{
	return placement_ik.num_reached == static_cast<int>(this->viewpoints.size());
}

// Splits items over threads, each with its own robot state copy.
void Optimizer::runInParallel(size_t num_items, const std::function<void(moveit::core::RobotState& thread_state, size_t item_index)>& work) const
{
	const size_t num_workers = std::max<size_t>(1, std::min<size_t>(this->num_threads, num_items));
	std::vector<std::thread> threads;
	for (size_t worker_index = 0; worker_index < num_workers; ++worker_index)
		threads.emplace_back([&, worker_index]()
		{
			moveit::core::RobotState thread_state(*this->state);
			for (size_t item_index = worker_index; item_index < num_items; item_index += num_workers)
				work(thread_state, item_index);
		});
	for (std::thread& thread : threads)
		thread.join();
}

// ---------------------------------------------------------------- Logging and markers

void Optimizer::logTourSolution(const std::string& label, const TourSolution& solution) const
{
	RCLCPP_INFO(this->node->get_logger(), "%s: abs (%.4f, %.4f, %.4f) m  reached %d/%zu  gap sum %.4f m  reconfigurations %d  blocked edges %d  failed edges %d  tour length %.1f deg  smallest margin %.2f deg  cost %.2f", label.c_str(), solution.placement_ik.object_position.x(), solution.placement_ik.object_position.y(), solution.placement_ik.object_position.z(), solution.placement_ik.num_reached, this->viewpoints.size(), solution.placement_ik.gap_sum, solution.num_reconfigurations, solution.num_blocked_edges, solution.num_failed_edges, solution.tour_length * degrees_per_radian, solution.smallest_joint_margin * degrees_per_radian, solution.total_cost);
}

// Per missed viewpoint: its gap and what blocks it.
void Optimizer::logMissedViewpoints(const PlacementIkSolutions& placement_ik)
{
	this->placeObjectAt(placement_ik.object_position);
	const double limit_band = 0.02;  // rad
	const double arm_clearance = this->settings.ik_settings.exact_solve_settings.exact_margin;  // m, the exact-IK rule
	const double contact_band = 0.002;  // m of room under which a pair blocks
	const size_t num_joints = this->group->getActiveJointModels().size();
	for (size_t viewpoint_index : this->getMissedViewpointIndices(placement_ik))
	{
		const IkSolution& pose = placement_ik.ik_solutions[viewpoint_index];
		std::string blockers;
		for (size_t joint_index = 0; joint_index < num_joints && joint_index < pose.joints.size(); ++joint_index)
		{
			const moveit::core::VariableBounds& bounds = this->getJointBounds(joint_index);
			const double value = pose.joints[joint_index];
			if (bounds.position_bounded_ && (value - bounds.min_position_ < limit_band || bounds.max_position_ - value < limit_band))
				blockers += " " + this->group->getActiveJointModels()[joint_index]->getName() + " at limit;";
		}
		this->state->setJointGroupPositions(this->group, pose.joints);
		this->state->update();
		const closest_ik::ClosePairs close_pairs = closest_ik::FindClosePairs(this->scene, *this->state, this->group, closest_ik::CloseRequest(*this->state, this->group, arm_clearance + contact_band), arm_clearance + contact_band);
		for (size_t pair_index = 0; pair_index < close_pairs.names.size(); ++pair_index)
		{
			double clearance = arm_clearance;
			if (closest_ik::PairHasAnyLink(close_pairs.names[pair_index], this->camera_links))
				clearance = 0.0;
			if (close_pairs.dists[pair_index] - clearance < contact_band)
				blockers += " " + close_pairs.names[pair_index] + " " + std::to_string(static_cast<int>(std::round(close_pairs.dists[pair_index] * 1000.0))) + " mm;";
		}
		const bool valid = scene_geometry::IsStateValid(this->scene, this->state.get(), this->group, pose.joints.data());
		RCLCPP_INFO(this->node->get_logger(), "  missed viewpoint %zu: gap %.2f mm (position %.2f mm, angle %.3f deg, clearance short %.2f mm, closest pose %s), blocked by:%s", viewpoint_index, 1000.0 * pose.gap, 1000.0 * pose.position_error.norm(), pose.angle_error * degrees_per_radian, 1000.0 * pose.clearance_shortfall, valid ? "valid" : "INVALID", blockers.empty() ? " nothing (reach)" : blockers.c_str());
	}
}

void Optimizer::publishProgressMarkers(const PlacementIkSolutions& placement_ik, const std::vector<int>& order, const Eigen::Vector3d& object_direction)
{
	if (!this->progress_display.publisher)
		return;
	const rclcpp::Time stamp = this->node->now();
	const Eigen::Isometry3d object_transform = scene_geometry::Translation(placement_ik.object_position);
	visualization_msgs::msg::MarkerArray markers;
	// The first publish clears what an earlier run left.
	if (this->published_marker_keys.empty())
	{
		visualization_msgs::msg::Marker clear;
		clear.action = visualization_msgs::msg::Marker::DELETEALL;
		markers.markers.push_back(clear);
	}

	visualization_msgs::msg::Marker mesh = marker_utils::MakeMarker("object_placement_current", visualization_msgs::msg::Marker::MESH_RESOURCE, stamp);
	mesh.mesh_resource = "file://" + this->progress_display.mesh_path;
	mesh.mesh_use_embedded_materials = false;
	mesh.pose = scene_geometry::ToPoseMsg(scene_geometry::MakeIsometry(placement_ik.object_position, this->object_rotation));
	mesh.scale.x = mesh.scale.y = mesh.scale.z = this->progress_display.mesh_scale;
	mesh.color = marker_utils::Rgba(1.0f, 0.85f, 0.0f, 0.6f);
	markers.markers.push_back(mesh);
	for (const visualization_msgs::msg::Marker& turntable_marker : GetTurntableMarkers(this->scene, scene_geometry::MakeIsometry(placement_ik.object_position, this->object_rotation), stamp))
		markers.markers.push_back(turntable_marker);

	visualization_msgs::msg::Marker viewpoint_markers = marker_utils::MakeMarker("object_placement_viewpoints", visualization_msgs::msg::Marker::SPHERE_LIST, stamp);
	viewpoint_markers.scale.x = viewpoint_markers.scale.y = viewpoint_markers.scale.z = 0.01;
	viewpoint_markers.color = marker_utils::Rgba(1.0f, 1.0f, 1.0f, 1.0f);
	for (size_t viewpoint_index = 0; viewpoint_index < this->viewpoints.size(); ++viewpoint_index)
	{
		viewpoint_markers.points.push_back(scene_geometry::ToPoint((object_transform * this->viewpoints[viewpoint_index]).translation()));
		viewpoint_markers.colors.push_back(placement_ik.is_reached[viewpoint_index] ? marker_utils::Rgba(0.1f, 0.9f, 0.1f, 1.0f) : marker_utils::Rgba(0.9f, 0.1f, 0.1f, 1.0f));
	}
	markers.markers.push_back(viewpoint_markers);

	// Trail as cylinders: line markers vanish from some viewing angles.
	visualization_msgs::msg::Marker trail_spheres = marker_utils::MakeMarker("object_placement_history", visualization_msgs::msg::Marker::SPHERE_LIST, stamp);
	trail_spheres.scale.x = trail_spheres.scale.y = trail_spheres.scale.z = 0.012;
	trail_spheres.color = marker_utils::Rgba(1.0f, 1.0f, 1.0f, 1.0f);
	for (size_t trail_index = 0; trail_index < this->object_trail.size(); ++trail_index)
	{
		trail_spheres.points.push_back(scene_geometry::ToPoint(this->object_trail[trail_index]));
		const double length = trail_index == 0 ? 0.0 : (this->object_trail[trail_index] - this->object_trail[trail_index - 1]).norm();
		if (length < 1e-6)
			continue;
		visualization_msgs::msg::Marker segment = marker_utils::MakeMarker("object_placement_trail", visualization_msgs::msg::Marker::CYLINDER, stamp, static_cast<int>(trail_index));
		Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
		pose.translation() = 0.5 * (this->object_trail[trail_index] + this->object_trail[trail_index - 1]);
		pose.linear() = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), this->object_trail[trail_index] - this->object_trail[trail_index - 1]).toRotationMatrix();
		segment.pose = scene_geometry::ToPoseMsg(pose);
		segment.scale.x = segment.scale.y = 0.005;
		segment.scale.z = length;
		segment.color = marker_utils::Rgba(1.0f, 1.0f, 1.0f, 1.0f);
		markers.markers.push_back(segment);
	}
	markers.markers.push_back(trail_spheres);

	if (object_direction.norm() > 1e-9)
	{
		visualization_msgs::msg::Marker arrow = marker_utils::MakeMarker("object_placement_descent_dir", visualization_msgs::msg::Marker::ARROW, stamp);
		arrow.scale.x = 0.006;
		arrow.scale.y = 0.014;
		arrow.color = marker_utils::Rgba(0.1f, 0.5f, 1.0f, 0.95f);
		arrow.points = {scene_geometry::ToPoint(placement_ik.object_position), scene_geometry::ToPoint(placement_ik.object_position + 0.15 * object_direction.normalized())};
		markers.markers.push_back(arrow);
	}

	// Tool path from home through each pose (misses at their closest pose).
	visualization_msgs::msg::Marker tool_path = marker_utils::MakeMarker("object_placement_tool_path", visualization_msgs::msg::Marker::LINE_STRIP, stamp);
	tool_path.scale.x = 0.003;
	tool_path.color = marker_utils::Rgba(0.2f, 0.6f, 1.0f, 0.9f);
	moveit::core::RobotState marker_state(*this->state);
	std::vector<Joints> path_poses = this->getPosesInTourOrder(placement_ik, order);
	path_poses.insert(path_poses.begin(), this->home_pose);
	for (const Joints& pose : path_poses)
	{
		marker_state.setJointGroupPositions(this->group, pose);
		marker_state.update();
		tool_path.points.push_back(scene_geometry::ToPoint(marker_state.getGlobalLinkTransform(this->tool).translation()));
	}
	if (this->progress_display.show_tool_path && tool_path.points.size() > 1)
		markers.markers.push_back(tool_path);

	visualization_msgs::msg::Marker miss_gap_lines = marker_utils::MakeMarker("object_placement_miss_gap", visualization_msgs::msg::Marker::LINE_LIST, stamp);
	miss_gap_lines.scale.x = 0.003;
	miss_gap_lines.color = marker_utils::Rgba(1.0f, 0.2f, 1.0f, 1.0f);
	visualization_msgs::msg::MarkerArray missed_arm_markers;
	for (size_t viewpoint_index : this->getMissedViewpointIndices(placement_ik))
	{
		marker_state.setJointGroupPositions(this->group, placement_ik.ik_solutions[viewpoint_index].joints);
		marker_state.update();
		marker_state.getRobotMarkers(missed_arm_markers, this->model->getLinkModelNamesWithCollisionGeometry(), marker_utils::Rgba(0.9f, 0.2f, 0.2f, 0.35f), "object_placement_miss_ik", rclcpp::Duration(0, 0));
		miss_gap_lines.points.push_back(scene_geometry::ToPoint(marker_state.getGlobalLinkTransform(this->tool).translation()));
		miss_gap_lines.points.push_back(scene_geometry::ToPoint((object_transform * this->viewpoints[viewpoint_index]).translation()));
	}
	if (!miss_gap_lines.points.empty())
		markers.markers.push_back(miss_gap_lines);
	for (visualization_msgs::msg::Marker& arm : missed_arm_markers.markers)
	{
		arm.header.frame_id = "world";
		arm.header.stamp = stamp;
		markers.markers.push_back(arm);
	}

	// Delete markers the last publish had and this one doesn't.
	std::set<std::pair<std::string, int>> keys;
	for (const visualization_msgs::msg::Marker& marker : markers.markers)
		if (marker.action == visualization_msgs::msg::Marker::ADD)
			keys.insert({marker.ns, marker.id});
	for (const std::pair<std::string, int>& key : this->published_marker_keys)
		if (keys.count(key) == 0)
		{
			visualization_msgs::msg::Marker stale = marker_utils::MakeMarker(key.first, visualization_msgs::msg::Marker::SPHERE, stamp, key.second);
			stale.action = visualization_msgs::msg::Marker::DELETE;
			markers.markers.push_back(stale);
		}
	this->published_marker_keys = std::move(keys);
	this->progress_display.publisher->publish(markers);
}

}  // namespace object_gtsp_co_optimize
