#include "object_placement_planning/restart_spot_chooser.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>

namespace object_gtsp_co_optimize
{

constexpr double spot_key_resolution = 1e-6;  // m
constexpr int num_candidates = 400;

RestartSpotChooser::RestartSpotChooser(const Eigen::Vector3d& lower_bound, const Eigen::Vector3d& upper_bound, unsigned int random_seed)
	: lower_bound(lower_bound), upper_bound(upper_bound), random_generator(random_seed)
{
}

// Candidate score: rank of tried spots (weight 1 / distance squared) plus the distance to the nearest tried spot over the box diagonal.
Eigen::Vector3d RestartSpotChooser::chooseSpot(const std::vector<TourSolution>& history)
{
	const std::vector<Eigen::Vector3d> spots_best_first = this->getDistinctSpotsBestFirst(history);
	if (spots_best_first.empty())
		return this->drawUniformSpot();
	const size_t history_size = spots_best_first.size();
	const double box_diagonal = (this->upper_bound - this->lower_bound).norm();
	Eigen::Vector3d best_spot = this->drawUniformSpot();
	double best_value = -std::numeric_limits<double>::max();
	for (int candidate_index = 0; candidate_index < num_candidates; ++candidate_index)
	{
		const Eigen::Vector3d candidate = this->drawUniformSpot();
		double weight_sum = 0.0;
		double weighted_rank_sum = 0.0;
		double nearest_squared_distance = std::numeric_limits<double>::max();
		double rank_on_spot = -1.0;
		for (size_t index = 0; index < history_size; ++index)
		{
			const double rank_score = static_cast<double>(history_size - index) / static_cast<double>(history_size);
			const double squared_distance = (spots_best_first[index] - candidate).squaredNorm();
			if (squared_distance == 0.0)
				rank_on_spot = rank_score;
			nearest_squared_distance = std::min(nearest_squared_distance, squared_distance);
			weight_sum += 1.0 / squared_distance;
			weighted_rank_sum += rank_score / squared_distance;
		}
		double quality = weighted_rank_sum / weight_sum;
		if (rank_on_spot >= 0.0)
			quality = rank_on_spot;
		const double value = quality + std::sqrt(nearest_squared_distance) / box_diagonal;
		if (value > best_value)
		{
			best_value = value;
			best_spot = candidate;
		}
	}
	return best_spot;
}

// Every scored step once, the best by the descent's own ranking first.
std::vector<Eigen::Vector3d> RestartSpotChooser::getDistinctSpotsBestFirst(const std::vector<TourSolution>& history) const
{
	std::vector<const TourSolution*> ranked;
	ranked.reserve(history.size());
	for (const TourSolution& sample : history)
		ranked.push_back(&sample);
	std::stable_sort(ranked.begin(), ranked.end(), [](const TourSolution* first, const TourSolution* second) { return IsBetterSolution(*first, *second); });
	std::set<std::tuple<long long, long long, long long>> seen_keys;
	std::vector<Eigen::Vector3d> spots;
	for (const TourSolution* sample : ranked)
	{
		const Eigen::Vector3d& spot = sample->placement_ik.object_position;
		const std::tuple<long long, long long, long long> key(std::llround(spot.x() / spot_key_resolution), std::llround(spot.y() / spot_key_resolution), std::llround(spot.z() / spot_key_resolution));
		if (seen_keys.insert(key).second)
			spots.push_back(spot);
	}
	return spots;
}

Eigen::Vector3d RestartSpotChooser::drawUniformSpot()
{
	std::uniform_real_distribution<double> draw_x(this->lower_bound.x(), this->upper_bound.x());
	std::uniform_real_distribution<double> draw_y(this->lower_bound.y(), this->upper_bound.y());
	std::uniform_real_distribution<double> draw_z(this->lower_bound.z(), this->upper_bound.z());
	return Eigen::Vector3d(draw_x(this->random_generator), draw_y(this->random_generator), draw_z(this->random_generator));
}

Eigen::Vector3d RestartSpotChooser::drawUniformSpot()
{
	std::uniform_real_distribution<double> draw_x(this->lower_bound.x(), this->upper_bound.x());
	std::uniform_real_distribution<double> draw_y(this->lower_bound.y(), this->upper_bound.y());
	std::uniform_real_distribution<double> draw_z(this->lower_bound.z(), this->upper_bound.z());
	return Eigen::Vector3d(draw_x(this->random_generator), draw_y(this->random_generator), draw_z(this->random_generator));
}

}  // namespace object_gtsp_co_optimize
