#pragma once
// Chooses KME restart spots from the history of scored steps: mostly random while the history is short, more by statistics as it grows.

#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "object_placement_planning/object_gtsp_co_optimizer.hpp"

namespace object_gtsp_co_optimize
{

struct RestartStatisticsSettings
{
	double warmup_descents = 4.0;       // the statistics are used with probability n / (n + warmup) after n descents
	double elite_fraction = 0.2;        // elite_gaussian: share of the best distinct spots the Gaussian is fitted to
	double inflation = 1.5;             // elite_gaussian: the fitted spread is multiplied by this
	double minimum_sigma = 0.01;        // m, elite_gaussian: smallest spread along any axis
	double kernel_bandwidth = 0.05;     // m, kernel_ucb: how far a scored spot informs its neighbours
	int num_candidates = 400;           // kernel_ucb: random spots scored by the surrogate
	double exploration_weight = 0.6;    // kernel_ucb: bonus for spots with little history
};

class RestartSpotChooser
{
public:
	RestartSpotChooser(const RestartStatisticsSettings& settings, const std::string& mode, const Eigen::Vector3d& lower_bound, const Eigen::Vector3d& upper_bound, unsigned int random_seed);

	// True when the next restart should follow the statistics, not a uniform draw.
	bool shouldUseStatistics(int num_finished_descents);
	// The next spot from the history; a uniform spot while the history is too short.
	Eigen::Vector3d chooseSpot(const std::vector<TourSolution>& history);

private:
	std::vector<Eigen::Vector3d> getDistinctSpotsBestFirst(const std::vector<TourSolution>& history) const;
	Eigen::Vector3d drawUniformSpot();
	Eigen::Vector3d drawFromEliteGaussian(const std::vector<Eigen::Vector3d>& spots_best_first);
	Eigen::Vector3d drawFromKernelSurrogate(const std::vector<Eigen::Vector3d>& spots_best_first);

	RestartStatisticsSettings settings;
	std::string mode;
	Eigen::Vector3d lower_bound;
	Eigen::Vector3d upper_bound;
	std::mt19937 random_generator;
};

}  // namespace object_gtsp_co_optimize
