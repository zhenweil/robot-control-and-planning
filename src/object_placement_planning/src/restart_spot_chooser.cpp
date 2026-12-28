#include "object_placement_planning/restart_spot_chooser.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <tuple>

namespace object_gtsp_co_optimize
{

constexpr double spot_key_resolution = 1e-6;  // m
constexpr int num_candidates = 400;
constexpr double kernel_bandwidth = 0.05;  // m, how far a tried spot informs its neighbours
constexpr double prior_score = 0.5;
constexpr size_t num_best_spots = 3;
constexpr double local_spread = 0.05;  // m, standard deviation around a best spot

RestartSpotChooser::RestartSpotChooser(const Eigen::Vector3d& lower_bound, const Eigen::Vector3d& upper_bound, unsigned int random_seed)
	: lower_bound(lower_bound), upper_bound(upper_bound), random_generator(random_seed)
{
}

bool RestartSpotChooser::shouldUseHistory(int num_finished_descents)
{
	const double finished = static_cast<double>(num_finished_descents);
	std::uniform_real_distribution<double> coin(0.0, 1.0);
	return coin(this->random_generator) < std::min(this->max_history_share, finished / (finished + this->warmup_descents));
}

void RestartSpotChooser::setWarmup(double warmup_descents, size_t smallest_history)
{
	this->warmup_descents = warmup_descents;
	this->smallest_history = smallest_history;
}

void RestartSpotChooser::setRequiredReached(int required_reached)
{
	this->required_reached = required_reached;
}

void RestartSpotChooser::setMaxHistoryShare(double max_history_share)
{
	this->max_history_share = max_history_share;
}

// Candidate score: kernel-weighted rank of nearby tried spots plus the distance to the nearest tried spot over the box diagonal.
Eigen::Vector3d RestartSpotChooser::chooseSpot(const std::vector<TourSolution>& history)
{
	const std::vector<Eigen::Vector3d> spots_best_first = this->getDistinctSpotsBestFirst(history);
	if (spots_best_first.size() < this->smallest_history)
		return this->drawUniformSpot();
	const size_t history_size = spots_best_first.size();
	const double inverse_two_variance = 1.0 / (2.0 * kernel_bandwidth * kernel_bandwidth);
	const double box_diagonal = (this->upper_bound - this->lower_bound).norm();
	Eigen::Vector3d best_spot = this->drawUniformSpot();
	double best_value = -std::numeric_limits<double>::max();
	for (int candidate_index = 0; candidate_index < num_candidates; ++candidate_index)
	{
		const Eigen::Vector3d candidate = this->drawUniformSpot();
		double weight_sum = 0.0;
		double weighted_rank_sum = 0.0;
		double nearest_squared_distance = std::numeric_limits<double>::max();
		for (size_t index = 0; index < history_size; ++index)
		{
			const double rank_score = 1.0 - static_cast<double>(index) / static_cast<double>(history_size - 1);
			const double squared_distance = (spots_best_first[index] - candidate).squaredNorm();
			nearest_squared_distance = std::min(nearest_squared_distance, squared_distance);
			const double weight = std::exp(-squared_distance * inverse_two_variance);
			weight_sum += weight;
			weighted_rank_sum += weight * rank_score;
		}
		const double quality = (prior_score + weighted_rank_sum) / (1.0 + weight_sum);
		const double value = quality + std::sqrt(nearest_squared_distance) / box_diagonal;
		if (value > best_value)
		{
			best_value = value;
			best_spot = candidate;
		}
	}
	return best_spot;
}

// Only spots that reached every viewpoint count as best spots; partial reaches are a trap when full reach is rare.
Eigen::Vector3d RestartSpotChooser::chooseSpotNearBest(const std::vector<TourSolution>& history)
{
	std::vector<TourSolution> fully_reached;
	for (const TourSolution& sample : history)
		if (sample.placement_ik.num_reached >= this->required_reached)
			fully_reached.push_back(sample);
	const std::vector<Eigen::Vector3d> spots_best_first = this->getDistinctSpotsBestFirst(fully_reached);
	if (spots_best_first.size() < this->smallest_history)
		return this->drawUniformSpot();
	std::uniform_int_distribution<size_t> draw_index(0, std::min(num_best_spots, spots_best_first.size()) - 1);
	std::normal_distribution<double> draw_offset(0.0, local_spread);
	const Eigen::Vector3d center = spots_best_first[draw_index(this->random_generator)];
	const Eigen::Vector3d offset(draw_offset(this->random_generator), draw_offset(this->random_generator), draw_offset(this->random_generator));
	return (center + offset).cwiseMax(this->lower_bound).cwiseMin(this->upper_bound);
}

Eigen::Vector3d RestartSpotChooser::chooseSpotAdaptive(const std::vector<TourSolution>& history)
{
	const bool has_full_reach = std::any_of(history.begin(), history.end(), [&](const TourSolution& sample) { return sample.placement_ik.num_reached >= this->required_reached; });
	const std::vector<Eigen::Vector3d> spots_best_first = this->getDistinctSpotsBestFirst(history);
	if (!has_full_reach || spots_best_first.size() < 2)
		return this->drawUniformSpot();
	std::vector<double> weights(spots_best_first.size());
	for (size_t index = 0; index < weights.size(); ++index)
		weights[index] = 1.0 / static_cast<double>((index + 1) * (index + 1));
	const double weight_sum = std::accumulate(weights.begin(), weights.end(), 0.0);
	double weight_square_sum = 0.0;
	Eigen::Vector3d mean = Eigen::Vector3d::Zero();
	for (size_t index = 0; index < weights.size(); ++index)
	{
		weight_square_sum += weights[index] * weights[index];
		mean += weights[index] * spots_best_first[index];
	}
	mean /= weight_sum;
	Eigen::Vector3d variance = Eigen::Vector3d::Zero();
	for (size_t index = 0; index < weights.size(); ++index)
		variance += weights[index] * (spots_best_first[index] - mean).cwiseAbs2();
	variance /= weight_sum;
	const double effective_count = weight_sum * weight_sum / weight_square_sum;
	const Eigen::Vector3d bandwidth = 1.06 * variance.cwiseSqrt() * std::pow(effective_count, -0.2);
	std::discrete_distribution<size_t> draw_center(weights.begin(), weights.end());
	const Eigen::Vector3d center = spots_best_first[draw_center(this->random_generator)];
	std::normal_distribution<double> standard_normal(0.0, 1.0);
	const Eigen::Vector3d offset(bandwidth.x() * standard_normal(this->random_generator), bandwidth.y() * standard_normal(this->random_generator), bandwidth.z() * standard_normal(this->random_generator));
	return (center + offset).cwiseMax(this->lower_bound).cwiseMin(this->upper_bound);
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

}  // namespace object_gtsp_co_optimize
