#pragma once
// Collision-aware IK: exact if the target is reachable, else the nearest collision-free pose.

#include <limits>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/collision_detection/collision_common.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_state/robot_state.h>
#include <random_numbers/random_numbers.h>

#include "object_placement_planning/scene_geometry.hpp"

namespace closest_ik
{

// Close link pairs: distance, its joint gradient, its object-position slope, and "link - link".
struct ClosePairs
{
	std::vector<Eigen::RowVectorXd> gradients;
	std::vector<double> dists;
	std::vector<Eigen::Vector3d> object_slopes;  // zero unless one side is the object
	std::vector<std::string> names;
};

// Pairs closer than margin in one distance result, with their gradients.
ClosePairs ClosePairGradients(const collision_detection::DistanceResult& distance_result, const moveit::core::RobotState& state, const moveit::core::JointModelGroup* group, double margin);

// Distance request for the group's links, reporting pairs within threshold.
collision_detection::DistanceRequest CloseRequest(const moveit::core::RobotState& state, const moveit::core::JointModelGroup* group, double threshold);

// Self and world distances, skipping pairs the scene always allows.
std::pair<collision_detection::DistanceResult, collision_detection::DistanceResult> Distances(const planning_scene_monitor::PlanningSceneMonitorPtr& scene, const moveit::core::RobotState& state, const collision_detection::DistanceRequest& request);

// Self and world pairs closer than margin, with their gradients.
ClosePairs FindClosePairs(const planning_scene_monitor::PlanningSceneMonitorPtr& scene, const moveit::core::RobotState& state, const moveit::core::JointModelGroup* group, const collision_detection::DistanceRequest& request, double margin);

// Links rigid with the tool, plus what hangs off them.
std::set<std::string> ToolSideLinks(const moveit::core::LinkModel* tool);

// The tool side without its wrist link.
std::set<std::string> GetCameraLinks(const moveit::core::LinkModel* tool);

// 6 x dof tool Jacobian, [linear; angular] in the base frame. Sets `state` to the joints.
Eigen::MatrixXd GetToolJacobian(moveit::core::RobotState& state, const moveit::core::JointModelGroup* group, const moveit::core::LinkModel* tool, const std::vector<double>& joints);

// True if either side of a "link - link" pair name is in links.
bool PairHasAnyLink(const std::string& pair_name, const std::set<std::string>& links);

// True if a thin rod from tool to target hits nothing.
bool ClearPathToTarget(const planning_scene_monitor::PlanningSceneMonitorPtr& scene, moveit::core::RobotState& state, const moveit::core::LinkModel* tool, const Eigen::Vector3d& target, const std::set<std::string>& tool_side);

struct SolveSettings
{
	double margin = 0.02;  // m kept from collisions in the closest stage
	double rot_scale = 0.1;  // m per rad in the gap
	// Closest stage: squared pose error, collision shortfall and joint room.
	int weighted_iters = 20;
	double joint_room_weight = 1e-4;  // per joint, x s^2 / (1 - s^2)
	bool exact_only = false;  // skip the closest stage
	int exact_iters = 100;
	double exact_margin = 0.0;  // m an exact pose keeps from collisions; 0 = collision-free only
	double exact_stretch_margin = 0.0;  // smallest tool-Jacobian singular value an exact pose keeps; 0 = none
	double exact_position_tolerance = 1e-4;  // m
	double exact_rotation_tolerance = 1e-3;  // rad
};

struct Result
{
	bool found = false;
	bool exact = false;
	scene_geometry::Vector6d pose_error = scene_geometry::Vector6d::Zero();
	double gap = std::numeric_limits<double>::max();
	std::vector<double> q;  // empty if nothing found
	double weighted_cost = std::numeric_limits<double>::max();  // closest stage only
	int num_steps = 0;  // closest stage steps taken
};

// Exact IK if reachable, else the closest collision-free pose.
Result Solve(const planning_scene_monitor::PlanningSceneMonitorPtr& scene, moveit::core::RobotState& state, const moveit::core::JointModelGroup* group, const moveit::core::LinkModel* tool, const Eigen::Isometry3d& target, const std::vector<double>& start, const SolveSettings& options);


// IK with repeatable random starts. One RNG for all random starts, reseeded before each solve: the same spot gets the
// same luck, so runs repeat and nearby spots compare fairly (MoveIt's own RNGs seed from the clock).
random_numbers::RandomNumberGenerator& SeededRng();

void ReseedRng(int seed);

// attempts > 0: that many single KDL attempts (first from the current state, the rest random), a fixed amount of work
// so a seed repeats regardless of CPU speed. attempts <= 0: one time-limited call.
bool ExactIk(
	moveit::core::RobotState& state, const moveit::core::JointModelGroup* group, const geometry_msgs::msg::Pose& target,
	int attempts, double timeout, const moveit::core::GroupStateValidityCallbackFn& validity);

// The same with its own RNG for the random starts, so threads don't share one.
bool ExactIk(
	moveit::core::RobotState& state, const moveit::core::JointModelGroup* group, const geometry_msgs::msg::Pose& target,
	int attempts, double timeout, const moveit::core::GroupStateValidityCallbackFn& validity, random_numbers::RandomNumberGenerator& rng);

}  // namespace closest_ik
