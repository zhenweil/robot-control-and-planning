#pragma once
// Kinematic margins of arm poses and the object moves that raise them (KME).

#include <string>
#include <vector>

#include <Eigen/Dense>

namespace room_margins
{

// One margin of a pose, with slopes over object move (x, y, z, yaw arc) and joints.
struct Margin
{
	int viewpoint_index = -1;
	std::string name;
	double value = 0.0;
	double floor = 0.0;  // the margin's unit (its safe distance)
	Eigen::Vector4d slope = Eigen::Vector4d::Zero();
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

// Smallest margin, in floors.
double Tightest(const std::vector<Margin>& margins);

// Smooth minimum width in floors: a margin this far above the smallest weighs e^-1.
constexpr double smooth_minimum_width = 1.0;

// Smooth minimum of the margins in floors; infinite if empty.
double SmoothMinimum(const std::vector<Margin>& margins);

// Move within radius that most raises the smooth minimum, keeping kept_margins; zero if none.
Eigen::Vector4d MostRoomMove(const std::vector<Margin>& margins, double radius, const std::vector<Margin>& kept_margins);

// Unit direction that most raises the smooth minimum to first order; zero if none.
Eigen::Vector4d MostRoomDirection(const std::vector<Margin>& margins, double radius);

}  // namespace room_margins
