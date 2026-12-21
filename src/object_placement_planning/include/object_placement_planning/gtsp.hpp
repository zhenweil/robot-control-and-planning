#pragma once
// Tour over viewpoints as a GTSP: each viewpoint has several IK poses, and the tour visits every reachable viewpoint
// once using one of its poses. An open path from a start pose (no return).

#include <map>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "object_placement_planning/joint_travel.hpp"

namespace gtsp
{

struct Tour
{
	double cost = 0.0;
	std::vector<int> order;	 // viewpoint ids in visit order
	std::vector<joint_travel::Joints> poses;  // chosen pose per visit, as given to the solver

};

// One visit: a viewpoint and which of its IK poses.
struct Stop
{
	int viewpoint = -1;
	int pose = -1;
};

class Solver
{
public:
	// viewpoint_ik_poses: IK poses per viewpoint; empty = unreachable, left out of the tour. start_pose: the arm's pose before the
	// first viewpoint and after the last one; both moves count in the tour cost. two_opt_rounds: rounds of (segment reversals, then best pose per position). Every joint counts
	// as travel until SetTravelJoints.
	Solver(
		std::vector<std::vector<joint_travel::Joints>> viewpoint_ik_poses, const joint_travel::Joints& start_pose,
		joint_travel::EdgeWeights edge, int two_opt_rounds = 5);

	// Indices of the joints that count as travel; empty = all.
	void SetTravelJoints(const std::vector<int>& indices);

	// Tool position of every IK pose (same shape as viewpoint_ik_poses) and of the start pose. Every edge then also costs
	// edge.tool_distance per meter of tool travel.
	void SetToolPositions(std::vector<std::vector<Eigen::Vector3d>> candidate_positions, const Eigen::Vector3d& start_position);

	// Extra cost on the edge between two poses, either direction; true if it changed. A pose is (viewpoint,
	// index in its IK poses); the start pose is (-1, -1).
	bool SetExtraEdgeCost(std::pair<int, int> from, std::pair<int, int> to, double cost);

	// Order and poses: nearest neighbour, then 2-opt. initial_order (e.g. the previous tour's): when it lists exactly
	// the reachable viewpoints, 2-opt also runs from it and the cheaper tour is kept. Deterministic.
	Tour Solve(const std::vector<int>& initial_order = {}) const;

	// Keeps the given viewpoint order and picks the IK pose per viewpoint with the least total travel. Unreachable
	// viewpoints are removed; reachable ones not in the order are added where they add the least joint motion.
	Tour SolveFixedOrder(const std::vector<int>& order) const;

private:
	// Cost of the move into `to`; from = nullptr means from the start pose.
	double EdgeCost(const Stop* from, const Stop& to) const;
	// Cost of the move from the last stop back to the start pose.
	double ReturnCost(const Stop& last) const;
	// Extra cost set by SetExtraEdgeCost between two poses (either order), else 0.
	double GetExtraEdgeCost(std::pair<int, int> from, std::pair<int, int> to) const;
	// Tool travel cost between two poses; the start pose is (-1, -1). Zero without tool positions.
	double GetToolCost(std::pair<int, int> from, std::pair<int, int> to) const;
	double TourCost(const std::vector<Stop>& stops) const;
	std::vector<Stop> NearestNeighborTour() const;
	// Rounds of segment reversals, then each stop's best pose with its neighbours held fixed.
	std::vector<Stop> TwoOpt(std::vector<Stop> stops) const;
	// `order` with each reachable viewpoint it lacks inserted where its first pose adds the least joint motion.
	std::vector<int> WithMissingInserted(std::vector<int> order) const;

	int two_opt_rounds;
	joint_travel::EdgeWeights edge;
	joint_travel::Joints start_pose;
	std::vector<int> travel_joints;  // indices of the joints that count as travel
	std::vector<std::vector<joint_travel::Joints>> viewpoint_ik_poses;
	std::vector<std::vector<Eigen::Vector3d>> candidate_tool_positions;
	Eigen::Vector3d start_tool_position = Eigen::Vector3d::Zero();
	std::map<std::pair<std::pair<int, int>, std::pair<int, int>>, double> extra_edge_costs;  // keyed with the smaller end first
};

}  // namespace gtsp
