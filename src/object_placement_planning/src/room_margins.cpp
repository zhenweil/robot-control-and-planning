#include "object_placement_planning/room_margins.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace room_margins
{

std::vector<Margin> MarginsOf(const ArmModel& model, int viewpoint_index)
{
	std::vector<Margin> viewpoint_margins;
	for (const Margin& margin : model.margins)
		if (margin.viewpoint_index == viewpoint_index)
			viewpoint_margins.push_back(margin);
	return viewpoint_margins;
}

double RoomAlong(const std::vector<Margin>& margins, const Eigen::Vector3d& direction)
{
	double room = std::numeric_limits<double>::infinity();
	for (const Margin& margin : margins)
	{
		const double rate = margin.slope.dot(direction);
		if (rate < -1e-9)
			room = std::min(room, std::max(0.0, margin.value - std::min(margin.floor, 0.5 * margin.value)) / -rate);
	}
	return room;
}

double ComputeMoveCost(const std::vector<Eigen::Vector3d>& position_errors, const std::vector<Margin>& margins, double gap_length, const Eigen::Vector3d& move)
{
	double cost = 0.0;
	for (const Eigen::Vector3d& position_error : position_errors)
		cost += (position_error + move).norm() / gap_length;
	for (const Margin& margin : margins)
	{
		const double shortfall = std::max(0.0, 1.0 - (margin.value + margin.slope.dot(move)) / margin.floor);
		cost += shortfall * shortfall;
	}
	return cost;
}

Eigen::Vector3d FindLowestCostMove(const std::vector<Eigen::Vector3d>& position_errors, const std::vector<Margin>& margins, double gap_length, double radius)
{
	// Projected gradient descent inside the ball of the given radius.
	Eigen::Vector3d move = Eigen::Vector3d::Zero();
	Eigen::Vector3d best_move = Eigen::Vector3d::Zero();
	double best_cost = ComputeMoveCost(position_errors, margins, gap_length, best_move);
	for (int iteration = 0; iteration < 100; ++iteration)
	{
		Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
		for (const Eigen::Vector3d& position_error : position_errors)
		{
			const Eigen::Vector3d predicted_error = position_error + move;
			if (predicted_error.norm() > 1e-12)
				gradient += predicted_error.normalized() / gap_length;
		}
		for (const Margin& margin : margins)
		{
			const double shortfall = std::max(0.0, 1.0 - (margin.value + margin.slope.dot(move)) / margin.floor);
			gradient -= 2.0 * shortfall / margin.floor * margin.slope;
		}
		if (gradient.norm() < 1e-9)
			break;
		move -= 0.5 * radius / (1.0 + 0.1 * iteration) * gradient.normalized();
		if (move.norm() > radius)
			move *= radius / move.norm();
		// The fixed step lengths can overshoot, so keep the best.
		const double cost = ComputeMoveCost(position_errors, margins, gap_length, move);
		if (cost < best_cost)
		{
			best_cost = cost;
			best_move = move;
		}
	}
	if (best_move.norm() < 1e-3 * radius)
		return Eigen::Vector3d::Zero();
	return best_move;
}

}  // namespace room_margins
