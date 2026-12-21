#include "object_placement_planning/gtsp.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace gtsp
{

Solver::Solver(
	std::vector<std::vector<joint_travel::Joints>> viewpoint_ik_poses, const joint_travel::Joints& start_pose,
	joint_travel::EdgeWeights edge, int two_opt_rounds)
	: two_opt_rounds(std::max(1, two_opt_rounds)), edge(edge), start_pose(start_pose),
	  travel_joints(joint_travel::AllJoints(static_cast<int>(start_pose.size()))),
	  viewpoint_ik_poses(std::move(viewpoint_ik_poses))
{
}

void Solver::SetTravelJoints(const std::vector<int>& indices)
{
	this->travel_joints = indices.empty() ? joint_travel::AllJoints(static_cast<int>(this->start_pose.size())) : indices;
}

void Solver::SetToolPositions(std::vector<std::vector<Eigen::Vector3d>> candidate_positions, const Eigen::Vector3d& start_position)
{
	this->candidate_tool_positions = std::move(candidate_positions);
	this->start_tool_position = start_position;
}

bool Solver::SetExtraEdgeCost(std::pair<int, int> from, std::pair<int, int> to, double cost)
{
	const bool is_changed = std::abs(this->GetExtraEdgeCost(from, to) - cost) > 1e-6;
	this->extra_edge_costs[{std::min(from, to), std::max(from, to)}] = cost;
	return is_changed;
}

double Solver::GetExtraEdgeCost(std::pair<int, int> from, std::pair<int, int> to) const
{
	if (this->extra_edge_costs.empty())
		return 0.0;
	const auto found = this->extra_edge_costs.find({std::min(from, to), std::max(from, to)});
	return found == this->extra_edge_costs.end() ? 0.0 : found->second;
}

double Solver::GetToolCost(std::pair<int, int> from, std::pair<int, int> to) const
{
	if (this->edge.tool_distance <= 0.0 || this->candidate_tool_positions.empty())
		return 0.0;
	const Eigen::Vector3d& from_position = from.first < 0 ? this->start_tool_position : this->candidate_tool_positions[static_cast<size_t>(from.first)][static_cast<size_t>(from.second)];
	const Eigen::Vector3d& to_position = to.first < 0 ? this->start_tool_position : this->candidate_tool_positions[static_cast<size_t>(to.first)][static_cast<size_t>(to.second)];
	return this->edge.tool_distance * (to_position - from_position).norm();
}

Tour Solver::Solve(const std::vector<int>& initial_order) const
{
	Tour tour;
	std::vector<Stop> best = this->TwoOpt(this->NearestNeighborTour());
	if (best.empty())
		return tour;
	const bool initial_fits = initial_order.size() == best.size() &&
		std::all_of(initial_order.begin(), initial_order.end(), [&](int v) {
			return v >= 0 && v < static_cast<int>(this->viewpoint_ik_poses.size()) &&
				!this->viewpoint_ik_poses[static_cast<size_t>(v)].empty();
		});
	if (initial_fits)
	{
		std::vector<Stop> from_initial;
		for (int v : initial_order)
			from_initial.push_back({v, 0});
		from_initial = this->TwoOpt(std::move(from_initial));
		if (this->TourCost(from_initial) < this->TourCost(best))
			best = std::move(from_initial);
	}
	for (const Stop& stop : best)
	{
		tour.order.push_back(stop.viewpoint);
		tour.poses.push_back(this->viewpoint_ik_poses[static_cast<size_t>(stop.viewpoint)][static_cast<size_t>(stop.pose)]);
	}
	tour.cost = this->TourCost(best);
	return tour;
}

Tour Solver::SolveFixedOrder(const std::vector<int>& order_in) const
{
	std::vector<int> reachable;
	for (int v : order_in)
		if (!this->viewpoint_ik_poses[static_cast<size_t>(v)].empty())
			reachable.push_back(v);
	Tour tour;
	tour.order = this->WithMissingInserted(std::move(reachable));
	const std::vector<int>& order = tour.order;
	if (order.empty())
		return tour;

	// best[k][j]: cheapest order[0..k] ending in pose j of order[k]
	const std::vector<std::vector<joint_travel::Joints>>& poses = this->viewpoint_ik_poses;
	std::vector<std::vector<double>> best(order.size());
	std::vector<std::vector<int>> parent(order.size());
	for (size_t k = 0; k < order.size(); ++k)
	{
		const size_t v = static_cast<size_t>(order[k]);
		best[k].assign(poses[v].size(), std::numeric_limits<double>::max());
		parent[k].assign(poses[v].size(), -1);
		for (size_t j = 0; j < poses[v].size(); ++j)
		{
			if (k == 0)
			{
				best[k][j] = this->EdgeCost(nullptr, {order[k], static_cast<int>(j)});
				continue;
			}
			const size_t u = static_cast<size_t>(order[k - 1]);
			for (size_t i = 0; i < poses[u].size(); ++i)
			{
				const double c =
					best[k - 1][i] + joint_travel::EdgeCost(poses[u][i], poses[v][j], this->edge, this->travel_joints) + this->GetExtraEdgeCost({static_cast<int>(u), static_cast<int>(i)}, {static_cast<int>(v), static_cast<int>(j)}) + this->GetToolCost({static_cast<int>(u), static_cast<int>(i)}, {static_cast<int>(v), static_cast<int>(j)});
				if (c < best[k][j])
				{
					best[k][j] = c;
					parent[k][j] = static_cast<int>(i);
				}
			}
		}
	}
	tour.poses.resize(order.size());
	// The tour returns to the start pose after its last viewpoint.
	int j = -1;
	tour.cost = std::numeric_limits<double>::max();
	for (size_t last_pose = 0; last_pose < best.back().size(); ++last_pose)
	{
		const double cost_with_return = best.back()[last_pose] + this->ReturnCost({order.back(), static_cast<int>(last_pose)});
		if (cost_with_return < tour.cost)
		{
			tour.cost = cost_with_return;
			j = static_cast<int>(last_pose);
		}
	}
	for (size_t k = order.size(); k-- > 0;)
	{
		tour.poses[k] = poses[static_cast<size_t>(order[k])][static_cast<size_t>(j)];
		j = parent[k][static_cast<size_t>(j)];
	}
	return tour;
}

double Solver::EdgeCost(const Stop* from, const Stop& to) const
{
	const joint_travel::Joints& to_pose =
		this->viewpoint_ik_poses[static_cast<size_t>(to.viewpoint)][static_cast<size_t>(to.pose)];
	// The first move leaves the start pose.
	if (!from)
		return joint_travel::EdgeCost(this->start_pose, to_pose, this->edge, this->travel_joints) + this->GetExtraEdgeCost({-1, -1}, {to.viewpoint, to.pose}) + this->GetToolCost({-1, -1}, {to.viewpoint, to.pose});
	const joint_travel::Joints& from_pose = this->viewpoint_ik_poses[static_cast<size_t>(from->viewpoint)][static_cast<size_t>(from->pose)];
	return joint_travel::EdgeCost(from_pose, to_pose, this->edge, this->travel_joints) + this->GetExtraEdgeCost({from->viewpoint, from->pose}, {to.viewpoint, to.pose}) + this->GetToolCost({from->viewpoint, from->pose}, {to.viewpoint, to.pose});
}

double Solver::ReturnCost(const Stop& last) const
{
	const joint_travel::Joints& last_pose = this->viewpoint_ik_poses[static_cast<size_t>(last.viewpoint)][static_cast<size_t>(last.pose)];
	return joint_travel::EdgeCost(last_pose, this->start_pose, this->edge, this->travel_joints) + this->GetExtraEdgeCost({last.viewpoint, last.pose}, {-1, -1}) + this->GetToolCost({last.viewpoint, last.pose}, {-1, -1});
}

double Solver::TourCost(const std::vector<Stop>& stops) const
{
	if (stops.empty())
		return 0.0;
	double total = this->ReturnCost(stops.back());
	for (size_t k = 0; k < stops.size(); ++k)
		total += this->EdgeCost(k == 0 ? nullptr : &stops[k - 1], stops[k]);
	return total;
}

std::vector<Stop> Solver::NearestNeighborTour() const
{
	const size_t n = this->viewpoint_ik_poses.size();
	size_t num_reachable = 0;
	for (const auto& poses : this->viewpoint_ik_poses)
		num_reachable += poses.empty() ? 0 : 1;
	std::vector<bool> visited(n, false);
	std::vector<Stop> stops;
	while (stops.size() < num_reachable)
	{
		double best = std::numeric_limits<double>::max();
		Stop pick;
		bool picked = false;
		for (size_t v = 0; v < n; ++v)
			if (!visited[v])
				for (size_t j = 0; j < this->viewpoint_ik_poses[v].size(); ++j)
				{
					const Stop cand{static_cast<int>(v), static_cast<int>(j)};
					// The first stop is the one nearest the start pose.
					const double cost = stops.empty() ? joint_travel::EdgeCost(this->start_pose, this->viewpoint_ik_poses[v][j], this->edge, this->travel_joints) + this->GetToolCost({-1, -1}, {static_cast<int>(v), static_cast<int>(j)}) : this->EdgeCost(&stops.back(), cand);
					if (!picked || cost < best)
					{
						best = cost;
						pick = cand;
						picked = true;
					}
				}
		visited[static_cast<size_t>(pick.viewpoint)] = true;
		stops.push_back(pick);
	}
	return stops;
}

std::vector<Stop> Solver::TwoOpt(std::vector<Stop> stops) const
{
	if (stops.size() < 2)
		return stops;
	auto edge_after = [&](size_t pos, const Stop& stop) {
		return this->EdgeCost(pos == 0 ? nullptr : &stops[pos - 1], stop);
	};
	for (int round = 0; round < this->two_opt_rounds; ++round)
	{
		bool improved = false;
		for (bool reversed = stops.size() >= 3; reversed;)
		{
			reversed = false;
			for (size_t i = 0; i + 1 < stops.size(); ++i)
				for (size_t j = i + 1; j < stops.size(); ++j)
				{
					double old_cost = edge_after(i, stops[i]);
					double new_cost = edge_after(i, stops[j]);
					if (j + 1 < stops.size())
					{
						old_cost += this->EdgeCost(&stops[j], stops[j + 1]);
						new_cost += this->EdgeCost(&stops[i], stops[j + 1]);
					}
					else
					{
						old_cost += this->ReturnCost(stops[j]);
						new_cost += this->ReturnCost(stops[i]);
					}
					// Edges inside the segment run the other way after the reversal.
					for (size_t position = i; position < j; ++position)
					{
						old_cost += this->EdgeCost(&stops[position], stops[position + 1]);
						new_cost += this->EdgeCost(&stops[position + 1], stops[position]);
					}
					if (new_cost < old_cost - 1e-9)
					{
						std::reverse(
							stops.begin() + static_cast<std::ptrdiff_t>(i), stops.begin() + static_cast<std::ptrdiff_t>(j) + 1);
						reversed = improved = true;
					}
				}
		}
		for (size_t pos = 0; pos < stops.size(); ++pos)
		{
			const int v = stops[pos].viewpoint;
			double best_cost = std::numeric_limits<double>::max();
			int best_pose = stops[pos].pose;
			for (size_t j = 0; j < this->viewpoint_ik_poses[static_cast<size_t>(v)].size(); ++j)
			{
				const Stop cand{v, static_cast<int>(j)};
				double cost = edge_after(pos, cand);
				if (pos + 1 < stops.size())
					cost += this->EdgeCost(&cand, stops[pos + 1]);
				else
					cost += this->ReturnCost(cand);
				if (cost < best_cost)
				{
					best_cost = cost;
					best_pose = static_cast<int>(j);
				}
			}
			if (best_pose != stops[pos].pose)
			{
				stops[pos].pose = best_pose;
				improved = true;
			}
		}
		if (!improved)
			break;
	}
	return stops;
}

std::vector<int> Solver::WithMissingInserted(std::vector<int> order) const
{
	const std::vector<std::vector<joint_travel::Joints>>& poses = this->viewpoint_ik_poses;
	const std::vector<int>& joints = this->travel_joints;
	// Tool travel when the tool positions are known, else joint distance; always each viewpoint's first pose.
	const bool uses_tool_distance = this->edge.tool_distance > 0.0 && !this->candidate_tool_positions.empty();
	const auto get_distance = [&](std::pair<int, int> from, std::pair<int, int> to)
	{
		if (uses_tool_distance)
			return this->GetToolCost(from, to);
		const joint_travel::Joints& from_pose = from.first < 0 ? this->start_pose : poses[static_cast<size_t>(from.first)].front();
		const joint_travel::Joints& to_pose = to.first < 0 ? this->start_pose : poses[static_cast<size_t>(to.first)].front();
		return joint_travel::JointDistance(from_pose, to_pose, joints);
	};
	for (size_t v = 0; v < poses.size(); ++v)
	{
		if (poses[v].empty() || std::find(order.begin(), order.end(), static_cast<int>(v)) != order.end())
			continue;
		const std::pair<int, int> inserted_pose{static_cast<int>(v), 0};
		size_t best_pos = order.size();
		double best_detour = std::numeric_limits<double>::max();
		for (size_t pos = 0; pos <= order.size(); ++pos)
		{
			const std::pair<int, int> before_pose = pos == 0 ? std::pair<int, int>{-1, -1} : std::pair<int, int>{order[pos - 1], 0};
			double detour = get_distance(before_pose, inserted_pose);
			if (pos < order.size())
			{
				const std::pair<int, int> after_pose{order[pos], 0};
				detour += get_distance(inserted_pose, after_pose) - get_distance(before_pose, after_pose);
			}
			if (detour < best_detour)
			{
				best_detour = detour;
				best_pos = pos;
			}
		}
		order.insert(order.begin() + static_cast<std::ptrdiff_t>(best_pos), static_cast<int>(v));
	}
	return order;
}

}  // namespace gtsp
