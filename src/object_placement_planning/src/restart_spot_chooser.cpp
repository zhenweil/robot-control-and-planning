#include "object_placement_planning/restart_spot_chooser.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>

namespace object_gtsp_co_optimize
{

constexpr double spot_key_resolution = 1e-6;  // m
constexpr int max_gaussian_draw_attempts = 20;
constexpr size_t smallest_elite_count = 5;
constexpr size_t smallest_kernel_history = 3;
constexpr double prior_score = 0.5;

RestartSpotChooser::RestartSpotChooser(const RestartStatisticsSettings& settings, const std::string& mode, const Eigen::Vector3d& lower_bound, const Eigen::Vector3d& upper_bound, unsigned int random_seed)
	: settings(settings), mode(mode), lower_bound(lower_bound), upper_bound(upper_bound), random_generator(random_seed)
{
}

bool RestartSpotChooser::shouldUseStatistics(int num_finished_descents)
{
	const double finished = static_cast<double>(num_finished_descents);
	const double probability = finished / (finished + this->settings.warmup_descents);
	std::uniform_real_distribution<double> coin(0.0, 1.0);
	return coin(this->random_generator) < probability;
}

Eigen::Vector3d RestartSpotChooser::chooseSpot(const std::vector<TourSolution>& history)
{
	const std::vector<Eigen::Vector3d> spots_best_first = this->getDistinctSpotsBestFirst(history);
	if (this->mode == "elite_gaussian")
		return this->drawFromEliteGaussian(spots_best_first);
	return this->drawFromKernelSurrogate(spots_best_first);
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

// A Gaussian fitted to the best distinct spots, a little wider than they are.
Eigen::Vector3d RestartSpotChooser::drawFromEliteGaussian(const std::vector<Eigen::Vector3d>& spots_best_first)
{
	if (spots_best_first.size() < smallest_elite_count)
		return this->drawUniformSpot();
	const size_t wanted_count = static_cast<size_t>(std::ceil(this->settings.elite_fraction * static_cast<double>(spots_best_first.size())));
	const size_t elite_count = std::min(spots_best_first.size(), std::max(smallest_elite_count, wanted_count));
	Eigen::Vector3d mean = Eigen::Vector3d::Zero();
	for (size_t index = 0; index < elite_count; ++index)
		mean += spots_best_first[index];
	mean /= static_cast<double>(elite_count);
	Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
	for (size_t index = 0; index < elite_count; ++index)
		covariance += (spots_best_first[index] - mean) * (spots_best_first[index] - mean).transpose();
	covariance /= static_cast<double>(elite_count);
	covariance += this->settings.minimum_sigma * this->settings.minimum_sigma * Eigen::Matrix3d::Identity();
	covariance *= this->settings.inflation * this->settings.inflation;
	const Eigen::Matrix3d factor = Eigen::LLT<Eigen::Matrix3d>(covariance).matrixL();
	std::normal_distribution<double> standard_normal(0.0, 1.0);
	Eigen::Vector3d spot = mean;
	for (int attempt = 0; attempt < max_gaussian_draw_attempts; ++attempt)
	{
		const Eigen::Vector3d noise(standard_normal(this->random_generator), standard_normal(this->random_generator), standard_normal(this->random_generator));
		spot = mean + factor * noise;
		if ((spot.array() >= this->lower_bound.array()).all() && (spot.array() <= this->upper_bound.array()).all())
			return spot;
	}
	return spot.cwiseMax(this->lower_bound).cwiseMin(this->upper_bound);
}

// Random spots scored by the kernel-weighted rank of nearby history plus the distance to the nearest tried spot; the best is taken.
Eigen::Vector3d RestartSpotChooser::drawFromKernelSurrogate(const std::vector<Eigen::Vector3d>& spots_best_first)
{
	if (spots_best_first.size() < smallest_kernel_history)
		return this->drawUniformSpot();
	const size_t history_size = spots_best_first.size();
	std::vector<double> rank_scores(history_size);
	for (size_t index = 0; index < history_size; ++index)
		rank_scores[index] = 1.0 - static_cast<double>(index) / static_cast<double>(history_size - 1);
	const double inverse_two_variance = 1.0 / (2.0 * this->settings.kernel_bandwidth * this->settings.kernel_bandwidth);
	const double box_diagonal = (this->upper_bound - this->lower_bound).norm();
	Eigen::Vector3d best_spot = this->drawUniformSpot();
	double best_value = -std::numeric_limits<double>::max();
	for (int candidate_index = 0; candidate_index < this->settings.num_candidates; ++candidate_index)
	{
		const Eigen::Vector3d candidate = this->drawUniformSpot();
		double weight_sum = 0.0;
		double weighted_score_sum = 0.0;
		double nearest_squared_distance = std::numeric_limits<double>::max();
		for (size_t index = 0; index < history_size; ++index)
		{
			const double squared_distance = (spots_best_first[index] - candidate).squaredNorm();
			nearest_squared_distance = std::min(nearest_squared_distance, squared_distance);
			const double weight = std::exp(-squared_distance * inverse_two_variance);
			weight_sum += weight;
			weighted_score_sum += weight * rank_scores[index];
		}
		const double predicted_score = (prior_score + weighted_score_sum) / (1.0 + weight_sum);
		const double exploration_bonus = std::sqrt(nearest_squared_distance) / box_diagonal;
		const double value = predicted_score + exploration_bonus;
		if (value > best_value)
		{
			best_value = value;
			best_spot = candidate;
		}
	}
	return best_spot;
}

}  // namespace object_gtsp_co_optimize
