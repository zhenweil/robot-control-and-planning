#pragma once
// Kinematic margins of arm poses and the object move that raises them (KME).

#include <vector>

#include <Eigen/Dense>

namespace room_margins
{

// One margin of an arm pose.
struct Margin
{
	double value = 0.0;
	double unit = 0.0;  // makes joint, stretch and collision margins comparable
	Eigen::Vector3d slope = Eigen::Vector3d::Zero();  // change per object move
};

// Gradient of -log(sum exp(-m)) over all margins: the worst weigh most.
Eigen::Vector3d ComputeKmeGradient(const std::vector<Margin>& margins);

}  // namespace room_margins
