#pragma once
// Object placement and coverage tour, optimized together in one descent.
// Each iteration: reach step and KME, pose slides, then CPD.

#include <array>
#include <atomic>
#include <set>
#include <map>
#include <mutex>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <cstdint>
#include <tuple>
#include <utility>
#include <functional>
#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "object_placement_planning/closest_ik.hpp"
#include "object_placement_planning/joint_travel.hpp"
#include "object_placement_planning/room_margins.hpp"

namespace object_gtsp_co_optimize
{

using Joints = std::vector<double>;

// One IK solution for a viewpoint; the error fields are zero when exact.
struct IkSolution
{
	Joints joints;
	double gap = 0.0;                                          // m, position + scaled angle + clearance shortfall
	Eigen::Vector3d position_error = Eigen::Vector3d::Zero();  // m, viewpoint minus camera
	double angle_error = 0.0;                                  // rad
	double clearance_shortfall = 0.0;                          // m
};

// Every viewpoint's IK solution at one object placement.
struct PlacementIkSolutions
{
	int num_reached = 0;
	double gap_sum = 0.0;                                        // m, over the missed viewpoints
	std::vector<char> is_reached;                                // per viewpoint; char, not bool, for thread safety
	std::vector<IkSolution> ik_solutions;                        // per viewpoint, the solution in use
	Eigen::Vector3d object_position = Eigen::Vector3d::Zero();   // abs, m
	std::vector<std::vector<IkSolution>> closest_ik_candidates;  // per missed viewpoint, within max_gap_above_best_closest_ik_pose of the best
};

// A missed viewpoint's IK solved from one neighbour's pose.
struct NeighborIkResult
{
	bool found = false;
	bool exact = false;
	IkSolution solution;
};

// A placement, its viewpoint order and their cost.
struct TourSolution
{
	double total_cost = 0.0;             // tour length + gap and reconfiguration penalties
	double tour_length = 0.0;            // sum of edge costs, from the first viewpoint
	int num_blocked_edges = 0;           // edges whose straight joint move collides
	int num_reconfigurations = 0;        // edges the camera can't follow on a straight path
	int num_failed_edges = 0;            // no camera path and OMPL failed
	double smallest_joint_margin = 0.0;  // rad, over the reached poses
	std::vector<int> order;
	PlacementIkSolutions placement_ik;
	std::vector<std::vector<Joints>> edge_paths;  // per edge in tour order, the path run; empty = failed
	std::vector<char> edge_used_ompl;             // per edge: no straight camera path
};

// Most reached, then lowest cost.
bool HasMoreReachedOrLowerCost(const TourSolution& candidate, const TourSolution& incumbent);

// Most reached, fewest failed edges, fewest reconfigurations, then lowest cost.
bool HasFewerReconfigurations(const TourSolution& candidate, const TourSolution& incumbent);

// Search box and run limits.
struct DescentLimits
{
	Eigen::Vector3d search_box_lower_bound = Eigen::Vector3d::Zero();  // abs, m
	Eigen::Vector3d search_box_upper_bound = Eigen::Vector3d::Zero();  // abs, m
	double time_budget = 300.0;  // s
	int max_iterations = 200;
	int stop_after_iterations = 0;  // all reached: stop if little gain over this many iterations (0 = off)
	double stop_min_gain = 0.01;  // share of the cost that counts as gain
	int stop_reach_after_iterations = 0;  // with misses: stop if none newly reached over this many iterations (0 = off)
};

// Method parts that can be switched off for ablations.
struct MethodSwitches
{
	bool use_kme = true;  // KME on misses, then on reconfigurations
	bool use_cpd = true;  // object moves that lower the tour cost
	bool freeze_object_when_reached = false;
	bool freeze_object = false;  // the object never moves: only arm poses and the tour improve (baselines' path stage)
	bool use_slide = true;  // pose slides along self-motion
	bool use_reconfiguration_slide = false;  // 7-DOF: the object-moving step also swings the elbow at the ends of reconfiguration edges
	bool use_room_frees_jumps = false;  // joint-jump breaks also give margins, with stretch always included
	bool use_jump_turn_margin = false;  // the joint turn a jumping camera step needs is a margin
	bool use_room_tries_when_tight = false;  // the reconfiguration room step tries a move even if reached margins block it
	bool use_tour_before_reached = false;  // GTSP also solves while viewpoints are missed, at their closest poses
	bool use_room_before_reached = false;  // the reconfiguration room step also runs while viewpoints are missed
	bool use_cpd_before_reached = false;  // the tour step also runs while viewpoints are missed
	bool use_reach_frees_broken_edges = false;  // the reach step also frees the broken edges between reached viewpoints
	bool use_no_reversal = false;  // reach and room moves drop the part of their direction that points against the last kept move
};

// Cost terms and the KME keep rule.
struct CostWeights
{
	double gap_penalty = 100.0;  // per m of missed gap
	double allowed_reach_loss = 0.15;  // percentage of reached viewpoints a KME move may lose
	double through_object_charge = 3.0;  // rad added to an edge whose straight line hits the object
};

// Object step and pose slide sizes.
struct StepSizes
{
	double min_step = 0.001;  // m
	double initial_step = 0.02;  // m
	double cpd_max_step = 0.02;  // m
	double min_slide_gain = 0.05;  // cost drop a slide must beat
	int max_line_search_tries = 4;  // halvings per step
	double initial_slide_scale_deg = 17.18873;  // first-try scale on the normalized pose slides
	double slide_joint_margin_deg = 2.86479;  // kept from each joint limit
};

struct IkSettings
{
	int random_ik_seed = 42;
	double jacobian_damping = 1e-3;
	int exact_ik_random_attempts = 10;  // exact IK from random starts when the current pose fails
	double max_gap_above_best_closest_ik_pose = 0.005;  // TODO: check if this is needed
	double max_closest_ik_gap_to_retry_exact_ik = 0.05;  // m; closer closest poses get an exact IK try
	closest_ik::SolveSettings exact_solve_settings;
	closest_ik::SolveSettings closest_solve_settings;
};

// Edge cost, GTSP and the straight camera path check.
struct TourSettings
{
	int two_opt_rounds = 5;
	int gtsp_penalty_rounds = 2;  // GTSP re-solves with the tour's edges at their real cost
	int num_extra_ik_starts_for_gtsp = 4;  // random IK starts whose exact IK adds GTSP candidates
	double path_check_max_joint_jump_deg = 11.45916;  // larger is a flip
	double reconfiguration_check_camera_move_per_step = 0.01;  // m of camera travel per step
	double reconfiguration_check_camera_turn_per_step_deg = 2.00535;  // camera turn per step
	joint_travel::EdgeWeights edge_weights;  // joint speed limits are filled in by the optimizer
	double detour_guess_factor = 1.5;  // trial moves: guessed OMPL length over joint distance, 0 = off
	double quick_ompl_time = 0.5;  // s, the last try for an edge
	std::vector<double> back_off_distances = {0.05, 0.1, 0.2};  // m, camera back-off tries
	double failed_edge_cost = 100.0;  // edge cost when every path fails
};

struct Settings
{
	StepSizes step_sizes;
	IkSettings ik_settings;
	CostWeights cost_weights;
	TourSettings tour_settings;
	DescentLimits descent_limits;
	MethodSwitches method_switches;
};

// Live RViz markers of the descent; a null publisher draws nothing.
struct ProgressDisplay
{
	std::string mesh_path;
	double mesh_scale = 0.01;
	bool show_tool_path = false;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher;
};

class Optimizer
{
public:
	// viewpoints are relative to the object position.
	Optimizer(rclcpp::Node::SharedPtr node, moveit::core::RobotModelConstPtr model, planning_scene_monitor::PlanningSceneMonitorPtr scene, const std::string& group_name, std::vector<Eigen::Isometry3d> viewpoints, const Eigen::Matrix3d& object_rotation, Joints home_pose, Settings settings, ProgressDisplay progress_display);

	// The one descent from start (abs, clamped to the search box).
	TourSolution runDescent(const Eigen::Vector3d& start);
	// The fewest-reconfiguration tour scored so far; empty order before any.
	const TourSolution& getFewestReconfigurationsSolution() const;
	// Diagnostic log: per reconfiguration, did the GTSP choices or wider IK hold a followable pose pair.
	void logReconfigurationCauses(const TourSolution& solution);
	void logDetourCauses(const TourSolution& solution);

	const std::vector<int>& getCountedJoints() const;
	const joint_travel::EdgeWeights& getEdgeWeights() const;
	double computeSmallestJointMargin(const std::vector<Joints>& joint_poses) const;
	std::vector<Joints> getPosesInTourOrder(const PlacementIkSolutions& placement_ik, const std::vector<int>& order) const;
	// IK for every viewpoint, then the order and poses improved and scored.
	TourSolution solveTourAtPosition(const Eigen::Vector3d& object_position, const std::vector<Joints>& start_poses, const std::vector<Joints>& fallback_start_poses, const std::vector<int>& order);
	void publishProgressMarkers(const PlacementIkSolutions& placement_ik, const std::vector<int>& order, const Eigen::Vector3d& object_direction);

private:
	// Descent steps
	bool runKmeReachStep(TourSolution& solution, int iteration);
	bool runCpdStep(TourSolution& solution, int iteration);
	double computeCpdStepSize(const TourSolution& solution, const Eigen::Vector3d& direction);

	bool moveTowardMisses(TourSolution& solution, Eigen::Vector3d& kept_direction, int iteration);
	bool expandMarginsOfMisses(TourSolution& solution, double object_step_size, const Eigen::Vector3d& kept_reach_direction, int iteration);
	bool expandMarginsOfReconfigurations(TourSolution& solution, int iteration);
	bool isKmeMoveKept(const TourSolution& before, const PlacementIkSolutions& placement_ik_after, const std::vector<int>& order_after, bool is_followed, bool has_gain);
	bool runPoseSlideStep(TourSolution& solution, int iteration);
	bool runReconfigurationSlideStep(TourSolution& solution, int iteration);
	bool retryIkOfMisses(TourSolution& solution, int iteration);
	
	// Tour scoring at a fixed object position
	TourSolution improveTourForPlacement(const PlacementIkSolutions& placement_ik, const std::vector<int>& order);
	TourSolution refinePosesAndScore(const TourSolution& solution);
	TourSolution runGtspAndScore(const TourSolution& solution);

	// Step directions
	Eigen::Vector3d computeMoveTowardMisses(const PlacementIkSolutions& placement_ik) const;
	Eigen::Vector3d computeKmeDirection(const PlacementIkSolutions& placement_ik, const std::vector<room_margins::Margin>& margins, double object_step_size, bool& reached_viewpoint_margins_protected);
	Eigen::Vector3d computeCpdDirection(const TourSolution& solution);
	std::vector<Eigen::VectorXd> computePoseSlidesDownTourLength(const TourSolution& solution);
	std::vector<Eigen::VectorXd> computeTourLengthGradientPerViewpoint(const PlacementIkSolutions& placement_ik, const std::vector<int>& order) const;
	std::vector<Joints> slideArmPoses(const PlacementIkSolutions& placement_ik, const std::vector<Eigen::VectorXd>& slides, double slide_scale) const;
	Eigen::Vector3d removePartsTighteningMargins(const Eigen::Vector3d& move, const std::vector<room_margins::Margin>& margins) const;

	// KME margins
	std::vector<room_margins::Margin> getMarginsOfPose(moveit::core::RobotState& state, size_t viewpoint_index, const Joints& joints, double blocking_multiple, double angle_weight, bool always_include_stretch = false);
	std::vector<room_margins::Margin> getMarginsOfViewpoints(const PlacementIkSolutions& placement_ik, const std::vector<size_t>& viewpoint_indices, double blocking_multiple);
	std::vector<room_margins::Margin> getMarginsOfCarriedPoses(const PlacementIkSolutions& placement_ik, const std::vector<size_t>& viewpoint_indices, const Eigen::Vector3d& object_move, double blocking_multiple);
	std::vector<room_margins::Margin> getMarginsOfReconfigurations(const TourSolution& solution, double blocking_multiple);
	void logJump(size_t to_viewpoint, const std::string& break_reason, const Joints& from_pose, const Joints& to_pose, const std::vector<Joints>& path);
	// Viewpoint, arm pose before a jump, and the camera pose of the next step.
	using JumpStep = std::tuple<size_t, Joints, Eigen::Isometry3d>;
	std::vector<JumpStep> getJumpStepsOfReconfigurations(const TourSolution& solution);
	Eigen::Isometry3d getNextCameraPose(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose, const std::vector<Joints>& path) const;
	double computeNextStepTurn(moveit::core::RobotState& state, const Joints& pose, const Eigen::Isometry3d& next_camera, const Eigen::Vector3d& object_move);
	std::vector<room_margins::Margin> getMarginsOfJumpSteps(const std::vector<JumpStep>& jump_steps, const Eigen::Vector3d& object_move);
	std::vector<std::pair<size_t, Joints>> getBreakPosesOfReconfigurations(const TourSolution& solution);
	std::vector<room_margins::Margin> getMarginsOfBreakPoses(const std::vector<std::pair<size_t, Joints>>& break_poses, double blocking_multiple);
	std::vector<room_margins::Margin> getMarginsOfCarriedBreakPoses(const PlacementIkSolutions& placement_ik, const std::vector<std::pair<size_t, Joints>>& break_poses, const Eigen::Vector3d& object_move, double blocking_multiple);
	Eigen::Vector3d computeReconfigurationMove(const PlacementIkSolutions& placement_ik, const std::vector<room_margins::Margin>& margins, double object_step_size);
	double computeBrokenLineProgress(const TourSolution& solution);
	Joints carryPose(moveit::core::RobotState& state, const Joints& joints, const Eigen::Vector3d& object_move, double angle_weight);
	Eigen::MatrixXd getJointRatePerObjectMove(moveit::core::RobotState& state, const Joints& joints, double damping, double angle_weight) const;
	double getCarryAngleWeight(const PlacementIkSolutions& placement_ik, size_t viewpoint_index) const;
	std::vector<Joints> carryPoses(const PlacementIkSolutions& placement_ik, const Eigen::Vector3d& object_move);

	// IK
	PlacementIkSolutions solveIkForAllViewpoints(const Eigen::Vector3d& object_position, const std::vector<Joints>& start_poses, const std::vector<Joints>& fallback_start_poses, const PlacementIkSolutions* kept_misses = nullptr);
	std::vector<closest_ik::Result> solveClosestIkFromStarts(moveit::core::RobotState& state, const Eigen::Isometry3d& target, const std::vector<Joints>& starts, bool push_for_clearance);
	closest_ik::Result pushArmToExactClearance(moveit::core::RobotState& state, const Eigen::Isometry3d& target, const closest_ik::Result& closest_result) const;
	std::vector<IkSolution> keepSolutionsNearBestGap(moveit::core::RobotState& state, const std::vector<closest_ik::Result>& closest_results) const;
	IkSolution scoreIkResult(moveit::core::RobotState& state, const closest_ik::Result& result) const;
	double computeClearanceShortfall(moveit::core::RobotState& state, const Joints& joints) const;
	uint32_t getRandomIkSeed(const Eigen::Vector3d& object_position, size_t viewpoint_index) const;

	// Viewpoint order and edges
	PlacementIkSolutions solveMissedViewpointIkFromTourNeighbors(const PlacementIkSolutions& placement_ik, const std::vector<int>& order);
	std::vector<int> reorderTourWithGtsp(PlacementIkSolutions& placement_ik, const std::vector<int>& order);
	int followTourAlongStraightCameraPaths(PlacementIkSolutions& placement_ik, const std::vector<int>& order);
	std::vector<std::vector<Joints>> collectIkPoseCandidatesPerViewpointForGtsp(PlacementIkSolutions& placement_ik);
	std::vector<size_t> getReconfigurationEdges(const PlacementIkSolutions& placement_ik, const std::vector<int>& order, std::vector<Joints>* arrival_poses = nullptr);
	std::vector<size_t> getBlockedEdges(const PlacementIkSolutions& placement_ik, const std::vector<int>& order);
	std::vector<std::vector<Joints>> getTourEdgePaths(const PlacementIkSolutions& placement_ik, const std::vector<int>& order);
	double computePathCost(const std::vector<Joints>& path) const;
	void dropGuessedEdges();
	void logReachTimes(const std::string& outcome);
	std::pair<std::string, std::vector<Joints>> traceStraightCameraPath(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const;
	std::vector<Joints> planQuickOmplPath(const Joints& from_pose, const Joints& to_pose);
	Eigen::Isometry3d getCameraPose(moveit::core::RobotState& state, const Joints& pose) const;
	std::pair<std::string, std::vector<Joints>> traceCameraPath(moveit::core::RobotState& state, const Joints& from_pose, const Eigen::Isometry3d& to_camera) const;
	void findLinesThroughObject(const Eigen::Vector3d& object_position);
	bool isLineThroughObject(size_t from_viewpoint, size_t to_viewpoint) const;
	std::string describeBadJointStep(const Joints& before, const Joints& after) const;
	std::string solveLineStep(moveit::core::RobotState& state, const Eigen::Isometry3d& camera, Joints& pose) const;
	std::string describeCollision(moveit::core::RobotState& state, const Joints& pose) const;
	void logReconfigurationBreaks(const TourSolution& solution, int iteration);
	int computeNumCameraSteps(double camera_travel, double camera_turn) const;
	std::vector<Joints> traceStraightJointPath(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const;
	std::vector<Joints> traceBackOffPath(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose, double back_off_distance) const;
	std::vector<Joints> shortcutPath(moveit::core::RobotState& state, const std::vector<Joints>& path) const;
	std::vector<Joints> traceDetourWithoutPlanner(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const;
	std::vector<Joints> planDetourPath(const Joints& from_pose, const Joints& to_pose);
	bool followStraightCameraPath(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose, Joints& end_pose);
	bool isStraightJointMoveCollisionFree(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const;
	Joints findFirstCollidingPoseOnJointMove(moveit::core::RobotState& state, const Joints& from_pose, const Joints& to_pose) const;
	PlacementIkSolutions unwrapFullTurnsAlongTour(const PlacementIkSolutions& placement_ik, const std::vector<int>& order) const;
	Joints unwrapFullTurns(const Joints& pose, const Joints& reference) const;

	// Small helpers
	void placeObjectAt(const Eigen::Vector3d& object_position);
	bool isAllReached(const PlacementIkSolutions& placement_ik) const;
	Eigen::Vector3d clampToSearchBox(const Eigen::Vector3d& position) const;
	const moveit::core::VariableBounds& getJointBounds(size_t joint_index) const;
	std::vector<Joints> convertIkSolutionsToVectorOfJoints(const PlacementIkSolutions& placement_ik) const;
	std::vector<size_t> getReachedViewpointIndices(const PlacementIkSolutions& placement_ik) const;
	std::vector<size_t> getMissedViewpointIndices(const PlacementIkSolutions& placement_ik) const;
	Eigen::Isometry3d getViewpointTarget(const Eigen::Vector3d& object_position, size_t viewpoint_index) const;
	void runInParallel(size_t num_items, const std::function<void(moveit::core::RobotState& thread_state, size_t item_index)>& work) const;

	rclcpp::Node::SharedPtr node;
	moveit::core::RobotModelConstPtr model;
	std::unique_ptr<moveit::core::RobotState> state;
	planning_scene_monitor::PlanningSceneMonitorPtr scene;
	const moveit::core::JointModelGroup* group = nullptr;
	const moveit::core::LinkModel* tool = nullptr;
	std::set<std::string> camera_links;  // excluded from the arm clearance
	std::vector<char> is_line_through_object;  // viewpoint pair matrix, filled once

	Joints home_pose;
	Settings settings;
	std::vector<int> counted_joints;  // joints in the tour length; the camera spin is left out
	std::vector<Joints> extra_ik_starts_for_gtsp;
	std::vector<Eigen::Isometry3d> viewpoints;  // relative to the object position
	Eigen::Matrix3d object_rotation = Eigen::Matrix3d::Identity();
	
	// Caches valid at one object position; cleared when it moves.
	unsigned int num_threads = 1;
	std::mutex neighbor_ik_cache_mutex;
	std::mutex straight_path_cache_mutex;
	std::chrono::steady_clock::time_point start_time;
	std::map<std::pair<size_t, Joints>, NeighborIkResult> neighbor_ik_cache;  // (viewpoint, start pose) -> result
	std::map<std::pair<Joints, Joints>, std::pair<bool, Joints>> straight_path_cache;  // (from, to) -> (followed, end pose)
	bool is_guessing_detours = false;  // set only while a trial move is scored
	std::set<std::pair<Joints, Joints>> guessed_edges;  // cached without OMPL
	std::map<std::pair<Joints, Joints>, std::vector<Joints>> edge_path_cache;  // (from, to) -> path; empty = failed
	planning_pipeline::PlanningPipelinePtr quick_ompl_pipeline;  // made on first use
	Eigen::Vector3d neighbor_ik_cache_position = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
	Eigen::Vector3d straight_path_cache_position = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

	TourSolution fewest_reconfigurations_solution;  // kept aside; the search never uses it
	TourSolution best_scored_solution;  // best state before KME on reconfigurations, which can lose viewpoints
	ProgressDisplay progress_display;
	std::vector<Eigen::Vector3d> object_trail;  // object positions so far
	Eigen::Vector3d last_kept_move_direction = Eigen::Vector3d::Zero();  // unit; zero before the first kept move of a descent
	int ik_retry_count = 0;  // new random IK starts at an unchanged position (frozen object)
	// Time spent per part of this descent, s.
	double ik_seconds = 0.0;
	double reach_direction_seconds = 0.0;
	double miss_margin_seconds = 0.0;
	std::atomic<long long> exact_ik_nanoseconds{0};  // added to from several threads
	std::atomic<long long> random_ik_nanoseconds{0};
	std::atomic<long long> closest_ik_nanoseconds{0};
	// Which try ended each viewpoint's IK solve.
	std::atomic<int> num_solved_by_start_pose{0};
	std::atomic<int> num_solved_by_fallback_pose{0};
	std::atomic<int> num_solved_by_random_start{0};
	std::atomic<int> num_solved_by_closest_ik{0};
	std::atomic<int> num_left_unsolved{0};
	std::atomic<int> num_closest_solves{0};
	std::atomic<int> num_closest_steps{0};
	std::atomic<int> num_capped_closest_solves{0};  // used every allowed step
	std::atomic<int> num_clearance_pushes{0};
	bool has_logged_reach_times = false;
	double tsp_seconds = 0.0;
	double line_check_seconds = 0.0;
	double detour_seconds = 0.0;
	double ompl_seconds = 0.0;
	double longest_ompl_success_seconds = 0.0;
	int num_ompl_tries = 0;
	int num_ompl_failures = 0;
	std::set<std::pair<std::string, int>> published_marker_keys;

	// Logging
	void logMissedViewpoints(const PlacementIkSolutions& placement_ik);
	void logTourSolution(const std::string& label, const TourSolution& solution) const;
	void recordObjectMove(const TourSolution& solution, const Eigen::Vector3d& direction);
	Eigen::Vector3d trimAgainstLastKeptMove(const Eigen::Vector3d& direction) const;
};

}  // namespace object_gtsp_co_optimize
