#pragma once

#include <array>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "object_placement_planning/joint_travel.hpp"
#include "object_placement_planning/viewpoint_types.hpp"

// Self-contained PlanningSceneMonitor, not synced with any external move_group, with the object
// mesh registered as a collision object -- lets reachability be checked without panda_arm.launch.py.
planning_scene_monitor::PlanningSceneMonitorPtr BuildLocalCollisionScene(
	const rclcpp::Node::SharedPtr& node,
	const std::string& mesh_path,
	double mesh_scale,
	const Eigen::Vector3d& object_translation_world,
	const Eigen::Matrix3d& object_rotation_world);

// IK per candidate with a collision-validity callback (self-collision or the registered object).
// Parallelized: each thread owns a local RobotState.
std::vector<ViewpointCandidate> ComputeReachabilityWithCollisionCheck(
	std::vector<ViewpointCandidate> candidates,
	const moveit::core::RobotModelConstPtr& robot_model,
	const std::string& group_name,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor,
	const Eigen::Vector3d& object_translation_world,
	const Eigen::Matrix3d& object_rotation_world,
	const Eigen::Isometry3d& t_tcp_camera,
	double ik_timeout);

// Keeps only reachable candidates -- reachable already implies collision-free, since the validity
// callback rejected colliding solutions.
std::vector<ViewpointCandidate> FilterByReachability(std::vector<ViewpointCandidate> candidates);

// Adds up to max_solutions_per_candidate-1 more distinct valid IK solutions per candidate (beyond
// the existing joint_solution), via randomized-restart retries. Mutates in place through `candidates`
// -- call only on an already-narrowed subset (e.g. after selection), not the full reachable pool,
// since most reachable candidates never get used and retries aren't free.
void CollectAlternateJointSolutions(
	const std::vector<const ViewpointCandidate*>& candidates,
	const moveit::core::RobotModelConstPtr& robot_model,
	const std::string& group_name,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor,
	const Eigen::Vector3d& object_translation_world,
	const Eigen::Matrix3d& object_rotation_world,
	const Eigen::Isometry3d& t_tcp_camera,
	double ik_timeout,
	int max_solutions_per_candidate);

// Fraction of total mesh area covered by the union of the given candidates' visible_mask.
double ComputeAreaVisibility(const MeshData& mesh, const std::vector<const ViewpointCandidate*>& selected);

// Real travel cost matrix; index 0 is home, i+1 is candidates[i]. -1.0 means infeasible. Kept
// unweighted so joint_distance_weight can change without recomputing.
struct TravelCostMatrix
{
	std::vector<std::vector<double>> cartesian_distance;  // meters, summed tool0 position deltas
	std::vector<std::vector<double>> joint_distance;		// radians, summed joint-space deltas
	// Largest single-joint |delta| between the pair's endpoints, radians -- unlike joint_distance
	// (a combined L2 norm), this specifically flags one joint doing an outsized swing even when
	// the combined movement looks moderate. Always a real value (endpoint-only, no planning needed).
	std::vector<std::vector<double>> max_joint_deviation;
};

// Real OMPL-planned travel cost for every candidate pair, both Cartesian and joint-space, computed
// once and reused as lookups by whichever ordering algorithm runs. O(n^2), parallelized across
// threads (see .cpp).
TravelCostMatrix ComputeEndEffectorTravelDistanceMatrix(
	const rclcpp::Node::SharedPtr& node,
	const moveit::core::RobotModelConstPtr& robot_model,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor,
	const std::vector<ViewpointCandidate>& candidates,
	const std::vector<double>& start_reference_joints,
	const std::string& group_name,
	double planning_time);

// Orders selected viewpoints via nearest-neighbor + 2-opt using real travel_cost_matrix costs.
// candidates must be the same vector the matrix was built from. max_joint_deviation_weight
// (default 0, no effect unless set) additionally penalizes any single joint swinging a lot on one
// leg, which joint_distance_weight (a combined L2 norm) doesn't specifically flag.
std::vector<const ViewpointCandidate*> NearestNeighborOrderMatrix(
	const std::vector<ViewpointCandidate>& candidates,
	std::vector<const ViewpointCandidate*> selected,
	const TravelCostMatrix& travel_cost_matrix,
	double joint_distance_weight,
	double max_joint_deviation_weight = 0.0);

// 2-opt local search over an ordered tour, reversing segments that shorten total weighted
// travel_cost_matrix cost, until no reversal improves it further.
std::vector<const ViewpointCandidate*> TwoOptImproveMatrix(
	const std::vector<ViewpointCandidate>& candidates,
	std::vector<const ViewpointCandidate*> ordered,
	const TravelCostMatrix& travel_cost_matrix,
	double joint_distance_weight,
	double max_joint_deviation_weight = 0.0);

// Prints per-leg cartesian/joint/max-joint-deviation cost breakdown and totals -- lets the weights
// be tuned against real magnitudes, regardless of which algorithm produced the order.
void PrintTourCostBreakdown(
	const std::vector<ViewpointCandidate>& candidates,
	const std::vector<const ViewpointCandidate*>& selected,
	const TravelCostMatrix& travel_cost_matrix,
	double joint_distance_weight,
	double max_joint_deviation_weight = 0.0);

// One planned tour leg. Re-plans fresh (travel_cost_matrix's own trajectories were discarded) so
// execution runs an actually-planned trajectory. ok is false if re-planning failed.
struct TourTrajectory
{
	bool ok = false;
	moveit_msgs::msg::RobotTrajectory trajectory;
};

// Real joint travel of a tour: plans each leg from start_reference_joints through waypoint_joints in order,
// num_planning_attempts tries per leg, and returns each leg's shortest planned joint path (sum of ||dq||
// along the waypoints); -1 for a leg that failed to plan. count_last_joint false leaves the last joint out.
std::vector<double> PlanTourJointPathLengths(
	const rclcpp::Node::SharedPtr& node,
	const moveit::core::RobotModelConstPtr& robot_model,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor,
	const std::vector<std::vector<double>>& waypoint_joints,
	const std::vector<double>& start_reference_joints,
	const std::string& group_name,
	double planning_time,
	int num_planning_attempts,
	bool count_last_joint = true);

// Each group joint's speed and acceleration limits from the model (joint_limits.yaml) into weights.
void SetJointSpeedLimits(const moveit::core::RobotModelConstPtr& robot_model, const std::string& group_name, joint_travel::EdgeWeights& weights);

// Execution time of each tour edge, the arm stopping at every pose: a straight joint-space move if collision-free, else
// the fastest of num_planning_attempts OMPL paths timed with TOTG, both under the joint speed and acceleration limits.
// -1 for an edge that failed.
std::vector<double> PlanTourEdgeTimes(
	const rclcpp::Node::SharedPtr& node,
	const moveit::core::RobotModelConstPtr& robot_model,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor,
	const std::vector<std::vector<double>>& waypoint_joints,
	const std::vector<double>& start_reference_joints,
	const std::string& group_name,
	double planning_time,
	int num_planning_attempts);

// Joint path length of each tour edge, as PlanTourEdgeTimes plans them: the straight move if collision-free, else the
// shortest of num_planning_attempts OMPL paths. count_last_joint false leaves the last joint out. -1 for an edge that failed.
std::vector<double> PlanTourEdgeLengths(
	const rclcpp::Node::SharedPtr& node,
	const moveit::core::RobotModelConstPtr& robot_model,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor,
	const std::vector<std::vector<double>>& waypoint_joints,
	const std::vector<double>& start_reference_joints,
	const std::string& group_name,
	double planning_time,
	int num_planning_attempts,
	bool count_last_joint = true);

// The same per-edge planning as PlanTourEdgeLengths (straight joint move if collision-free, else the shortest OMPL path), with how far the link
// strays on that path from the straight line between its first and last pose. Per edge: joint path length (rad), largest distance from the line (m),
// largest angle from the smooth turn (rad), 1 if OMPL planned the edge. All -1 for an edge that failed.
std::vector<std::array<double, 4>> PlanTourEdgesWithCameraDeviation(
	const rclcpp::Node::SharedPtr& node,
	const moveit::core::RobotModelConstPtr& robot_model,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor,
	const std::vector<std::vector<double>>& waypoint_joints,
	const std::vector<double>& start_reference_joints,
	const std::string& group_name,
	const std::string& link_name,
	double planning_time,
	int num_planning_attempts,
	bool count_last_joint = true);


// Per tour edge (pose i to i + 1): 1 if the end-effector cannot follow the straight Cartesian line, else 0, by the same MoveIt check
// as CountStraightLineReconfigurations. Every entry is -1 if the group has no IK solver.
std::vector<int> FindStraightLineReconfigurationEdges(
	const moveit::core::RobotModelConstPtr& robot_model,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor, const std::string& group_name,
	const std::string& link_name, const std::vector<std::vector<double>>& tour_poses, double max_move_per_step,
	double max_turn_per_step, double max_joint_jump);

// Independent reconfiguration count: tour edges whose end-effector cannot follow the straight Cartesian line (with an even
// turn) from the previous pose to the next pose's tool frame, by MoveIt's computeCartesianPath (collision-checked, any joint
// change above max_joint_jump fails). The move from home is not an edge. -1 if the group has no IK solver.
int CountStraightLineReconfigurations(
	const moveit::core::RobotModelConstPtr& robot_model,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor, const std::string& group_name,
	const std::string& link_name, const std::vector<std::vector<double>>& tour_poses, double max_move_per_step,
	double max_turn_per_step, double max_joint_jump);

// Plans each consecutive leg of selected from start_reference_joints, retrying num_planning_attempts
// times per leg and keeping the shortest -- affordable since it's only selected.size() calls.
std::vector<TourTrajectory> PlanFinalTourTrajectories(
	const rclcpp::Node::SharedPtr& node,
	const moveit::core::RobotModelConstPtr& robot_model,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor,
	const std::vector<const ViewpointCandidate*>& selected,
	const std::vector<double>& start_reference_joints,
	const std::string& group_name,
	double planning_time,
	int num_planning_attempts);

// Drives the real robot through selected: re-plans exact legs, moves to start_reference_joints,
// executes each leg (publishing a current-target marker first). Aborts on first failure.
void ExecuteTourOnRobot(
	const rclcpp::Node::SharedPtr& node,
	const moveit::core::RobotModelConstPtr& robot_model,
	const planning_scene_monitor::PlanningSceneMonitorPtr& planning_scene_monitor,
	const moveit::planning_interface::MoveGroupInterfacePtr& move_group,
	const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr& marker_pub,
	const std::vector<const ViewpointCandidate*>& selected,
	const std::vector<double>& start_reference_joints,
	const std::string& group_name,
	double execution_planning_time,
	int execution_planning_attempts);
