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
		const double rate = margin.slope.head<3>().dot(direction);
		if (rate < -1e-9)
			room = std::min(room, std::max(0.0, margin.value - std::min(margin.floor, 0.5 * margin.value)) / -rate);
	}
	return room;
}

double Tightest(const std::vector<Margin>& margins)
{
	double tightest = std::numeric_limits<double>::infinity();
	for (const Margin& margin : margins)
		tightest = std::min(tightest, margin.value / margin.floor);
	return tightest;
}

double SmoothMinimum(const std::vector<Margin>& margins)
{
	const double tightest = Tightest(margins);
	if (margins.empty())
		return tightest;
	double weight_sum = 0.0;
	for (const Margin& margin : margins)
		weight_sum += std::exp(-(margin.value / margin.floor - tightest) / smooth_minimum_width);
	return tightest - smooth_minimum_width * std::log(weight_sum);
}

Eigen::Vector4d MostRoomMove(const std::vector<Margin>& margins, double radius, const std::vector<Margin>& kept_margins)
{
	// Smooth minimum gradient at object move `move`, margins in floors.
	auto get_smooth_minimum_gradient = [&](const Eigen::Vector4d& move)
	{
		std::vector<double> floors_left(margins.size());
		double tightest = std::numeric_limits<double>::infinity();
		for (size_t margin_index = 0; margin_index < margins.size(); ++margin_index)
		{
			floors_left[margin_index] = (margins[margin_index].value + margins[margin_index].slope.dot(move)) / margins[margin_index].floor;
			tightest = std::min(tightest, floors_left[margin_index]);
		}
		Eigen::Vector4d gradient = Eigen::Vector4d::Zero();
		double weight_sum = 0.0;
		for (size_t margin_index = 0; margin_index < margins.size(); ++margin_index)
		{
			const double weight = std::exp(-(floors_left[margin_index] - tightest) / smooth_minimum_width);
			gradient += weight * margins[margin_index].slope / margins[margin_index].floor;
			weight_sum += weight;
		}
		return weight_sum > 0.0 ? Eigen::Vector4d(gradient / weight_sum) : gradient;
	};
	// TODO: check if one gradient at zero move (no loop) gives the same KME results.
	// Projected gradient ascent inside the ball of the given radius.
	Eigen::Vector4d move = Eigen::Vector4d::Zero();
	for (int iteration = 0; iteration < 100; ++iteration)
	{
		const Eigen::Vector4d gradient = get_smooth_minimum_gradient(move);
		if (gradient.norm() < 1e-9)
			break;
		move += 0.5 * radius / (1.0 + 0.1 * iteration) * gradient.normalized();
		// Kept margins stay at their floor, or where they are if below.
		for (int round = 0; round < 20; ++round)
		{
			bool is_changed = false;
			for (const Margin& kept : kept_margins)
			{
				const double shortfall = std::min(kept.value, kept.floor) - (kept.value + kept.slope.dot(move));
				if (shortfall <= 1e-9 || kept.slope.squaredNorm() < 1e-24)
					continue;
				move += shortfall / kept.slope.squaredNorm() * kept.slope;
				is_changed = true;
			}
			if (!is_changed)
				break;
		}
		if (move.norm() > radius)
			move *= radius / move.norm();
	}
	// Still short means no move keeps them all.
	for (const Margin& kept : kept_margins)
		if (kept.value + kept.slope.dot(move) < std::min(kept.value, kept.floor) - 0.05 * kept.floor)
			return Eigen::Vector4d::Zero();
	if (move.norm() < 1e-3 * radius)
		return Eigen::Vector4d::Zero();
	return move;
}

Eigen::Vector4d MostRoomDirection(const std::vector<Margin>& margins, double radius)
{
	const Eigen::Vector4d move = MostRoomMove(margins, radius, {});
	if (move.isZero())
		return Eigen::Vector4d::Zero();
	return move.normalized();
}

}  // namespace room_margins
