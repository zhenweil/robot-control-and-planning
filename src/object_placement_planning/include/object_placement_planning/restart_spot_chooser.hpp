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
	// Caps the share of restarts that follow the history (default 1: no cap).
	void setMaxHistoryShare(double max_history_share);
	// Faster guidance: follow the history after fewer descents and with a smaller history.
	void setWarmup(double warmup_descents, size_t smallest_history);
	void setRequiredReached(int required_reached);
	// The best-scoring random candidate; a uniform spot while the history is empty.
	Eigen::Vector3d chooseSpot(const std::vector<TourSolution>& history);
	// A spot drawn around one of the three best distinct spots so far; a uniform spot while the history is short.
	Eigen::Vector3d chooseSpotNearBest(const std::vector<TourSolution>& history);

	// Every distinct scored spot is a center, weighted 1/rank squared; the spread is the weighted spread of the history (Silverman). Uniform until a spot reached every viewpoint.
	Eigen::Vector3d chooseSpotAdaptive(const std::vector<TourSolution>& history);

private:
	std::vector<Eigen::Vector3d> getDistinctSpotsBestFirst(const std::vector<TourSolution>& history) const;
	Eigen::Vector3d drawUniformSpot();

	Eigen::Vector3d lower_bound;
	Eigen::Vector3d upper_bound;
	std::mt19937 random_generator;
	double max_history_share = 1.0;
	double warmup_descents = 4.0;
	size_t smallest_history = 3;
	int required_reached = 0;
};

}  // namespace object_gtsp_co_optimize
