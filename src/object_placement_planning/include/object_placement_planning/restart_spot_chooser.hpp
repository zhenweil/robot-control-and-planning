#pragma once
// Chooses KME restart spots by scoring random candidates against the history of every scored step.

#include <random>
#include <vector>

#include <Eigen/Dense>

#include "object_placement_planning/object_gtsp_co_optimizer.hpp"

namespace object_gtsp_co_optimize
{

class RestartSpotChooser
{
public:
	RestartSpotChooser(const Eigen::Vector3d& lower_bound, const Eigen::Vector3d& upper_bound, unsigned int random_seed);

	// True with probability n / (n + 4) after n finished descents: the more history, the more it is followed.
	bool shouldUseHistory(int num_finished_descents);
	// The best-scoring random candidate; a uniform spot while the history is empty.
	Eigen::Vector3d chooseSpot(const std::vector<TourSolution>& history);

private:
	std::vector<Eigen::Vector3d> getDistinctSpotsBestFirst(const std::vector<TourSolution>& history) const;
	Eigen::Vector3d drawUniformSpot();

	Eigen::Vector3d lower_bound;
	Eigen::Vector3d upper_bound;
	std::mt19937 random_generator;
};

}  // namespace object_gtsp_co_optimize
