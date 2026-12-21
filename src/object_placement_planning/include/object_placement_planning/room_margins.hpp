#pragma once
// Kinematic margins of arm poses and the object moves that raise them (KME).

#include <string>
#include <vector>

#include <Eigen/Dense>

namespace room_margins
{

// One margin of a pose, with slopes over object position and joints.
struct Margin
{
	int viewpoint_index = -1;
	std::string name;
	double value = 0.0;
	double floor = 0.0;  // the margin's unit (its safe distance)
	Eigen::Vector3d slope = Eigen::Vector3d::Zero();
	Eigen::VectorXd joint_slope;
};

// Reached viewpoints' margins at one spot, plus per viewpoint its joints and dq/d(position).
struct ArmModel
{
	std::vector<Margin> margins;
	std::vector<std::vector<double>> q;
	std::vector<Eigen::MatrixXd> dq_dp;
};

// Margins that ran out on a move, and why.
struct Shortage
{
	std::vector<Margin> margins;
	std::string why;
};

std::vector<Margin> MarginsOf(const ArmModel& model, int viewpoint_index);

// How far the object can move along a direction before a margin runs low.
double RoomAlong(const std::vector<Margin>& margins, const Eigen::Vector3d& direction);

// Predicted reach gaps over gap_length, plus squared shortfalls of margins under their floors.
double ComputeMoveCost(const std::vector<Eigen::Vector3d>& position_errors, const std::vector<Margin>& margins, double gap_length, const Eigen::Vector3d& move);

// Object move within radius with the lowest cost; zero if none lowers it.
Eigen::Vector3d FindLowestCostMove(const std::vector<Eigen::Vector3d>& position_errors, const std::vector<Margin>& margins, double gap_length, double radius);

}  // namespace room_margins
