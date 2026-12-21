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

Eigen::Vector3d ComputeMoveCostGradient(const std::vector<Eigen::Vector3d>& position_errors, const std::vector<Margin>& margins, double gap_length)
{
	Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
	for (const Eigen::Vector3d& position_error : position_errors)
		if (position_error.norm() > 1e-12)
			gradient += position_error.normalized() / gap_length;
	for (const Margin& margin : margins)
	{
		const double shortfall = std::max(0.0, 1.0 - margin.value / margin.floor);
		gradient -= 2.0 * shortfall / margin.floor * margin.slope;
	}
	return gradient;
}

}  // namespace room_margins
