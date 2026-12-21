#include "object_placement_planning/room_margins.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace room_margins
{

Eigen::Vector3d ComputeKmeGradient(const std::vector<Margin>& margins)
{
	// Weights relative to the smallest margin, so exp cannot overflow.
	double smallest = std::numeric_limits<double>::infinity();
	for (const Margin& margin : margins)
		smallest = std::min(smallest, margin.value / margin.unit);
	Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
	double weight_sum = 0.0;
	for (const Margin& margin : margins)
	{
		const double weight = std::exp(smallest - margin.value / margin.unit);
		gradient += weight * margin.slope / margin.unit;
		weight_sum += weight;
	}
	if (weight_sum <= 0.0)
		return gradient;
	return gradient / weight_sum;
}

}  // namespace room_margins
