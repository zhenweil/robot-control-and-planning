// Replans saved detour edges (the tour edges whose straight joint move collides) with several OMPL planners and time limits and prints
// the joint path length of each, to see whether another planner makes shorter detours than the one the tours are planned with.

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <geometric_shapes/mesh_operations.h>
#include <geometric_shapes/shapes.h>
#include <json/json.h>
#include <moveit/collision_detection/collision_common.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <random_numbers/random_numbers.h>
#include <rclcpp/rclcpp.hpp>

#include "object_placement_planning/closest_ik.hpp"
#include "object_placement_planning/object_gtsp_co_optimize_setup.hpp"
#include "object_placement_planning/real_cost_planning.hpp"
#include "object_placement_planning/scene_geometry.hpp"
#include "object_placement_planning/viewpoint_io.hpp"

namespace
{

using Joints = std::vector<double>;

// One way of planning an edge: the planner (empty = the group's default), the time per attempt and the number of attempts.
struct PlannerConfiguration
{
	std::string label;
	std::string planner_id;
	double planning_time;
	int num_attempts;
};

// Joint path length of a trajectory, the last joint (the camera spin) left out, as the tour lengths count it.
double MeasurePathLength(const robot_trajectory::RobotTrajectoryPtr& trajectory)
{
	const moveit::core::JointModelGroup* group = trajectory->getGroup();
	double length = 0.0;
	Joints previous;
	trajectory->getWayPoint(0).copyJointGroupPositions(group, previous);
	for (size_t waypoint_index = 1; waypoint_index < trajectory->getWayPointCount(); ++waypoint_index)
	{
		Joints current;
		trajectory->getWayPoint(waypoint_index).copyJointGroupPositions(group, current);
		double squared_step = 0.0;
		for (size_t joint_index = 0; joint_index + 1 < current.size(); ++joint_index)
			squared_step += (current[joint_index] - previous[joint_index]) * (current[joint_index] - previous[joint_index]);
		length += std::sqrt(squared_step);
		previous = current;
	}
	return length;
}

}  // namespace

class DetourPlannerComparisonNode : public rclcpp::Node
{
public:
	DetourPlannerComparisonNode()
		: Node("detour_planner_comparison", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
	{
	}

	void run()
	{
		const std::string group_name = this->getParameter<std::string>("group_name", "manipulator");
		const std::string mesh_path = this->getParameter<std::string>("mesh_path", "");
		const double mesh_scale = this->getParameter<double>("mesh_scale", 0.01);
		const std::string edges_file = this->getParameter<std::string>("edges_file", "");
		const std::string output_file = this->getParameter<std::string>("comparison_output", "/tmp/detour_planner_comparison.json");
		const double long_time = this->getParameter<double>("comparison_long_time", 5.0);
		const int max_edges = static_cast<int>(this->getParameter<int64_t>("comparison_max_edges", 1000));
		const Eigen::Vector3d nominal = ToVector3(this->getParameter<std::vector<double>>("object_translation_world", {0.5, 0.0, 0.15}), Eigen::Vector3d(0.5, 0.0, 0.15));
		const Eigen::Matrix3d rotation = RotationFromRpyDeg(this->getParameter<std::vector<double>>("object_rotation_rpy_deg", {0.0, 0.0, 0.0}));

		Json::Value edges;
		std::ifstream(edges_file) >> edges;
		const std::vector<PlannerConfiguration> configurations = {
			{"RRTConnect 3 x 0.5 s (the tours now)", "", 0.5, 3},
			{"RRTConnect 3 x long", "", long_time, 3},
			{"RRTstar 1 x long", "RRTstarkConfigDefault", long_time, 1},
			{"BiTRRT 1 x long", "BiTRRTkConfigDefault", long_time, 1},
			{"PRMstar 1 x long", "PRMstarkConfigDefault", long_time, 1},
			{"LazyPRMstar 1 x long", "LazyPRMstarkConfigDefault", long_time, 1},
		};

		robot_model_loader::RobotModelLoader loader(this->shared_from_this(), "robot_description");
		const moveit::core::RobotModelConstPtr model = loader.getModel();
		const moveit::core::JointModelGroup* group = model->getJointModelGroup(group_name);
		const planning_scene_monitor::PlanningSceneMonitorPtr scene = BuildLocalCollisionScene(this->shared_from_this(), mesh_path, mesh_scale, nominal, rotation);
		object_gtsp_co_optimize::AddMountingSurface(scene);
		object_gtsp_co_optimize::AddTurntable(scene, mesh_path, mesh_scale);
		if (this->getParameter<bool>("diagnose_edges", false))
		{
			this->diagnoseEdges(edges, model, group, group_name, scene, rotation, output_file);
			rclcpp::shutdown();
			return;
		}
		if (this->getParameter<bool>("plan_with_chomp", false))
		{
			this->planEdgesWithChomp(edges, model, group, group_name, scene, rotation, output_file);
			rclcpp::shutdown();
			return;
		}
		if (this->getParameter<bool>("plan_with_clearance_poses", false))
		{
			this->planEdgesWithClearancePoses(edges, model, group, group_name, scene, mesh_path, mesh_scale, rotation, output_file);
			rclcpp::shutdown();
			return;
		}
		if (this->getParameter<bool>("plan_with_middle_pose", false))
		{
			this->planEdgesWithMiddlePose(edges, model, group, group_name, scene, rotation, output_file);
			rclcpp::shutdown();
			return;
		}
		planning_pipeline::PlanningPipeline pipeline(model, this->shared_from_this(), "ompl");
		pipeline.displayComputedMotionPlans(false);
		pipeline.checkSolutionPaths(false);
		RCLCPP_INFO(this->get_logger(), "%u edges, %zu planner configurations, long time %.1f s", edges.size(), configurations.size(), long_time);

		Json::Value output;
		std::vector<std::vector<double>> lengths(configurations.size());
		for (Json::ArrayIndex edge_index = 0; edge_index < edges.size() && static_cast<int>(edge_index) < max_edges && rclcpp::ok(); ++edge_index)
		{
			const Json::Value& edge = edges[edge_index];
			const Eigen::Vector3d object_position(edge["object"][0].asDouble(), edge["object"][1].asDouble(), edge["object"][2].asDouble());
			scene_geometry::MoveObject(scene, scene_geometry::MakeIsometry(object_position, rotation));
			const planning_scene::PlanningSceneConstPtr planning_scene = scene->getPlanningScene();
			moveit::core::RobotState start_state(model);
			start_state.setToDefaultValues();
			moveit::core::RobotState goal_state(start_state);
			Joints start_joints, goal_joints;
			for (const Json::Value& value : edge["start"])
				start_joints.push_back(value.asDouble());
			for (const Json::Value& value : edge["goal"])
				goal_joints.push_back(value.asDouble());
			start_state.setJointGroupPositions(group, start_joints);
			goal_state.setJointGroupPositions(group, goal_joints);
			start_state.update();
			goal_state.update();
			Json::Value edge_output;
			edge_output["reference_length_rad"] = edge["reference_length"];
			std::string line;
			for (size_t configuration_index = 0; configuration_index < configurations.size(); ++configuration_index)
			{
				const PlannerConfiguration& configuration = configurations[configuration_index];
				planning_interface::MotionPlanRequest request;
				request.group_name = group_name;
				request.planner_id = configuration.planner_id;
				request.allowed_planning_time = configuration.planning_time;
				request.num_planning_attempts = 1;
				moveit::core::robotStateToRobotStateMsg(start_state, request.start_state);
				request.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(goal_state, group));
				double best_length = -1.0;
				for (int attempt = 0; attempt < configuration.num_attempts; ++attempt)
				{
					planning_interface::MotionPlanResponse response;
					if (!pipeline.generatePlan(planning_scene, request, response) || !response.trajectory_)
						continue;
					const double length = MeasurePathLength(response.trajectory_);
					if (best_length < 0.0 || length < best_length)
						best_length = length;
				}
				lengths[configuration_index].push_back(best_length);
				edge_output["lengths_rad"].append(best_length);
				line += " | " + std::to_string(best_length).substr(0, 5);
			}
			output["edges"].append(edge_output);
			RCLCPP_INFO(this->get_logger(), "edge %u: sweep %.2f rad%s", edge_index, edge["reference_length"].asDouble(), line.c_str());
		}

		// Mean over the edges that the current planner and the configuration both planned.
		for (size_t configuration_index = 0; configuration_index < configurations.size(); ++configuration_index)
		{
			double total = 0.0, total_current = 0.0;
			int num_both = 0, num_planned = 0;
			for (size_t edge_index = 0; edge_index < lengths[configuration_index].size(); ++edge_index)
			{
				const double length = lengths[configuration_index][edge_index];
				num_planned += length >= 0.0 ? 1 : 0;
				if (length < 0.0 || lengths[0][edge_index] < 0.0)
					continue;
				total += length;
				total_current += lengths[0][edge_index];
				++num_both;
			}
			RCLCPP_INFO(this->get_logger(), "%-40s planned %d of %zu edges; on the %d edges the tours' planner also planned: mean %.2f rad against %.2f rad now (%+.0f%%)", configurations[configuration_index].label.c_str(), num_planned, lengths[configuration_index].size(), num_both, num_both ? total / num_both : 0.0, num_both ? total_current / num_both : 0.0, num_both && total_current > 0.0 ? 100.0 * (total / total_current - 1.0) : 0.0);
		}
		std::ofstream(output_file) << output;
		RCLCPP_INFO(this->get_logger(), "Done.");
	}

private:
	// Plans each saved edge with CHOMP, checks the path against the scene and writes its waypoints.
	void planEdgesWithChomp(const Json::Value& edges, const moveit::core::RobotModelConstPtr& model, const moveit::core::JointModelGroup* group, const std::string& group_name, const planning_scene_monitor::PlanningSceneMonitorPtr& scene, const Eigen::Matrix3d& rotation, const std::string& output_file)
	{
		const double check_step = 0.02;  // rad
		planning_pipeline::PlanningPipeline pipeline(model, this->shared_from_this(), "chomp");
		pipeline.displayComputedMotionPlans(false);
		pipeline.checkSolutionPaths(false);
		Json::Value output;
		for (Json::ArrayIndex edge_index = 0; edge_index < edges.size() && rclcpp::ok(); ++edge_index)
		{
			const Json::Value& edge = edges[edge_index];
			const Eigen::Vector3d object_position(edge["object"][0].asDouble(), edge["object"][1].asDouble(), edge["object"][2].asDouble());
			scene_geometry::MoveObject(scene, scene_geometry::MakeIsometry(object_position, rotation));
			Joints start_joints, goal_joints;
			for (const Json::Value& value : edge["start"])
				start_joints.push_back(value.asDouble());
			for (const Json::Value& value : edge["goal"])
				goal_joints.push_back(value.asDouble());
			moveit::core::RobotState start_state(model);
			start_state.setToDefaultValues();
			moveit::core::RobotState goal_state(start_state);
			start_state.setJointGroupPositions(group, start_joints);
			goal_state.setJointGroupPositions(group, goal_joints);
			start_state.update();
			goal_state.update();
			planning_interface::MotionPlanRequest request;
			request.group_name = group_name;
			request.allowed_planning_time = 20.0;
			request.num_planning_attempts = 1;
			moveit::core::robotStateToRobotStateMsg(start_state, request.start_state);
			request.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(goal_state, group));
			planning_interface::MotionPlanResponse response;
			const bool is_planned = pipeline.generatePlan(scene->getPlanningScene(), request, response) && response.trajectory_;
			Json::Value edge_output;
			edge_output["reference_length_rad"] = edge["reference_length"];
			edge_output["planned"] = is_planned;
			if (!is_planned)
			{
				output["edges"].append(edge_output);
				RCLCPP_INFO(this->get_logger(), "edge %u: CHOMP found no path (reference %.2f rad)", edge_index, edge["reference_length"].asDouble());
				continue;
			}
			// Own collision check: walk every segment in small joint steps.
			int num_colliding = 0;
			moveit::core::RobotState checked_state(start_state);
			Joints previous = start_joints;
			for (size_t waypoint_index = 0; waypoint_index < response.trajectory_->getWayPointCount(); ++waypoint_index)
			{
				Joints current;
				response.trajectory_->getWayPoint(waypoint_index).copyJointGroupPositions(group, current);
				double largest_change = 0.0;
				for (size_t joint_index = 0; joint_index < current.size(); ++joint_index)
					largest_change = std::max(largest_change, std::abs(current[joint_index] - previous[joint_index]));
				const int num_checks = std::max(1, static_cast<int>(std::ceil(largest_change / check_step)));
				for (int check_index = 1; check_index <= num_checks; ++check_index)
				{
					Joints pose = previous;
					for (size_t joint_index = 0; joint_index < pose.size(); ++joint_index)
						pose[joint_index] += (current[joint_index] - previous[joint_index]) * check_index / num_checks;
					checked_state.setJointGroupPositions(group, pose);
					checked_state.update();
					if (!planning_scene_monitor::LockedPlanningSceneRO(scene)->isStateValid(checked_state, group_name))
						++num_colliding;
				}
				Json::Value waypoint_output(Json::arrayValue);
				for (double value : current)
					waypoint_output.append(value);
				edge_output["path"].append(waypoint_output);
				previous = current;
			}
			const double length = MeasurePathLength(response.trajectory_);
			edge_output["length_rad"] = length;
			edge_output["num_colliding_checks"] = num_colliding;
			output["edges"].append(edge_output);
			RCLCPP_INFO(this->get_logger(), "edge %u: CHOMP %.2f rad (reference %.2f), %s", edge_index, length, edge["reference_length"].asDouble(), num_colliding == 0 ? "collision free" : "STILL COLLIDES");
		}
		std::ofstream(output_file) << output;
		RCLCPP_INFO(this->get_logger(), "Done.");
	}

	// Joint moves through camera poses above, below, left and right of the object, looking at its center.
	void planEdgesWithClearancePoses(const Json::Value& edges, const moveit::core::RobotModelConstPtr& model, const moveit::core::JointModelGroup* group, const std::string& group_name, const planning_scene_monitor::PlanningSceneMonitorPtr& scene, const std::string& mesh_path, double mesh_scale, const Eigen::Matrix3d& rotation, const std::string& output_file)
	{
		const double check_step = 0.02;  // rad
		const double same_pose_tolerance = 0.05;  // rad
		const int num_ik_starts = 30;
		const double clearance_gap = this->getParameter<double>("clearance_gap", 0.10);  // m from the object's box to the camera
		const bool is_tool_forward = this->getParameter<bool>("clearance_tool_forward", false);  // camera looks along +x, not at the object
		closest_ik::SolveSettings solve_settings = object_gtsp_co_optimize::ReadSettings(*this).ik_settings.exact_solve_settings;
		solve_settings.ignore_roll = true;
		solve_settings.exact_only = true;
		if (solve_settings.exact_margin <= 0.0)
			solve_settings.exact_margin = 0.01;
		// The object's box, relative to the object position.
		const std::unique_ptr<shapes::Mesh> mesh(shapes::createMeshFromResource("file://" + mesh_path, Eigen::Vector3d(mesh_scale, mesh_scale, mesh_scale)));
		Eigen::AlignedBox3d object_box;
		for (unsigned int vertex_index = 0; vertex_index < mesh->vertex_count; ++vertex_index)
			object_box.extend(rotation * Eigen::Vector3d(mesh->vertices[3 * vertex_index], mesh->vertices[3 * vertex_index + 1], mesh->vertices[3 * vertex_index + 2]));
		const std::vector<std::pair<std::string, Eigen::Vector3d>> sides = {{"above", Eigen::Vector3d::UnitZ()}, {"below", -Eigen::Vector3d::UnitZ()}, {"left", Eigen::Vector3d::UnitY()}, {"right", -Eigen::Vector3d::UnitY()}};
		moveit::core::RobotState state(model);
		state.setToDefaultValues();
		const moveit::core::LinkModel* tool = model->getLinkModel("tool0");
		const auto is_move_free = [&](const Joints& from, const Joints& to)
		{
			double largest_change = 0.0;
			for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
				largest_change = std::max(largest_change, std::abs(to[joint_index] - from[joint_index]));
			const int num_checks = std::max(1, static_cast<int>(std::ceil(largest_change / check_step)));
			for (int check_index = 1; check_index <= num_checks; ++check_index)
			{
				Joints pose = from;
				for (size_t joint_index = 0; joint_index < pose.size(); ++joint_index)
					pose[joint_index] += (to[joint_index] - from[joint_index]) * check_index / num_checks;
				state.setJointGroupPositions(group, pose);
				state.update();
				if (!planning_scene_monitor::LockedPlanningSceneRO(scene)->isStateValid(state, group_name))
					return false;
			}
			return true;
		};
		const auto measure_move = [](const Joints& from, const Joints& to)
		{
			double squared = 0.0;
			for (size_t joint_index = 0; joint_index + 1 < from.size(); ++joint_index)
				squared += (to[joint_index] - from[joint_index]) * (to[joint_index] - from[joint_index]);
			return std::sqrt(squared);
		};
		struct Candidate
		{
			std::string side;
			Joints joints;
			bool is_free_from_start = false;
			bool is_free_to_goal = false;
		};
		Json::Value output;
		for (Json::ArrayIndex edge_index = 0; edge_index < edges.size() && rclcpp::ok(); ++edge_index)
		{
			const Json::Value& edge = edges[edge_index];
			const Eigen::Vector3d object_position(edge["object"][0].asDouble(), edge["object"][1].asDouble(), edge["object"][2].asDouble());
			scene_geometry::MoveObject(scene, scene_geometry::MakeIsometry(object_position, rotation));
			Joints start_joints, goal_joints;
			for (const Json::Value& value : edge["start"])
				start_joints.push_back(value.asDouble());
			for (const Json::Value& value : edge["goal"])
				goal_joints.push_back(value.asDouble());
			std::vector<Joints> route;
			if (is_move_free(start_joints, goal_joints))
				route = {start_joints, goal_joints};
			std::string route_name = route.empty() ? "" : "straight";
			std::vector<Candidate> candidates;
			const Eigen::Vector3d center = object_position + object_box.center();
			for (size_t side_index = 0; side_index < sides.size() && route.empty(); ++side_index)
			{
				const Eigen::Vector3d& direction = sides[side_index].second;
				const double distance = 0.5 * direction.cwiseAbs().dot(object_box.sizes()) + clearance_gap;
				Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
				target.translation() = center + distance * direction;
				const Eigen::Vector3d view_direction = is_tool_forward ? Eigen::Vector3d(Eigen::Vector3d::UnitX()) : Eigen::Vector3d(-direction);
				target.linear() = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), view_direction).toRotationMatrix();
				// Fixed seed: the same edge always gets the same IK starts.
				random_numbers::RandomNumberGenerator start_rng(1);
				int num_solutions = 0;
				for (int start_index = 0; start_index < num_ik_starts; ++start_index)
				{
					Joints ik_start = start_index == 0 ? start_joints : goal_joints;
					if (start_index > 1)
					{
						state.setToRandomPositions(group, start_rng);
						state.copyJointGroupPositions(group, ik_start);
					}
					const closest_ik::Result result = closest_ik::Solve(scene, state, group, tool, target, ik_start, solve_settings);
					if (!result.exact)
						continue;
					// Take the full turn of each joint nearest the start pose.
					Joints joints = result.q;
					for (size_t joint_index = 0; joint_index < joints.size(); ++joint_index)
					{
						const moveit::core::VariableBounds& bounds = group->getActiveJointModels()[joint_index]->getVariableBounds().front();
						const double turned = joints[joint_index] - 2.0 * M_PI * std::round((joints[joint_index] - start_joints[joint_index]) / (2.0 * M_PI));
						if (!bounds.position_bounded_ || (turned >= bounds.min_position_ && turned <= bounds.max_position_))
							joints[joint_index] = turned;
					}
					const bool is_repeat = std::any_of(candidates.begin(), candidates.end(), [&](const Candidate& candidate) { return candidate.side == sides[side_index].first && measure_move(candidate.joints, joints) < same_pose_tolerance; });
					if (is_repeat)
						continue;
					candidates.push_back({sides[side_index].first, joints, is_move_free(start_joints, joints), is_move_free(joints, goal_joints)});
					++num_solutions;
				}
				const int num_from_start = static_cast<int>(std::count_if(candidates.begin(), candidates.end(), [&](const Candidate& candidate) { return candidate.side == sides[side_index].first && candidate.is_free_from_start; }));
				const int num_to_goal = static_cast<int>(std::count_if(candidates.begin(), candidates.end(), [&](const Candidate& candidate) { return candidate.side == sides[side_index].first && candidate.is_free_to_goal; }));
				RCLCPP_INFO(this->get_logger(), "edge %u %s: %d arm poses, %d reachable from start, %d reach the goal", edge_index, sides[side_index].first.c_str(), num_solutions, num_from_start, num_to_goal);
			}
			// Shortest route through one clearance pose.
			double best_length = std::numeric_limits<double>::max();
			for (const Candidate& candidate : candidates)
			{
				const double length = measure_move(start_joints, candidate.joints) + measure_move(candidate.joints, goal_joints);
				if (!candidate.is_free_from_start || !candidate.is_free_to_goal || length >= best_length)
					continue;
				best_length = length;
				route = {start_joints, candidate.joints, goal_joints};
				route_name = candidate.side;
			}
			// Else through two.
			const bool needs_two = route.empty();
			for (size_t first_index = 0; first_index < candidates.size() && needs_two; ++first_index)
				for (const Candidate& second : candidates)
				{
					const Candidate& first = candidates[first_index];
					if (!first.is_free_from_start || !second.is_free_to_goal)
						continue;
					const double length = measure_move(start_joints, first.joints) + measure_move(first.joints, second.joints) + measure_move(second.joints, goal_joints);
					if (length >= best_length || !is_move_free(first.joints, second.joints))
						continue;
					best_length = length;
					route = {start_joints, first.joints, second.joints, goal_joints};
					route_name = first.side + ", " + second.side;
				}
			Json::Value edge_output;
			edge_output["reference_length_rad"] = edge["reference_length"];
			edge_output["planned"] = !route.empty();
			double length = 0.0;
			for (size_t pose_index = 1; pose_index < route.size(); ++pose_index)
				length += measure_move(route[pose_index - 1], route[pose_index]);
			for (const Joints& pose : route)
			{
				Json::Value waypoint_output(Json::arrayValue);
				for (double value : pose)
					waypoint_output.append(value);
				edge_output["path"].append(waypoint_output);
			}
			edge_output["length_rad"] = length;
			edge_output["route"] = route_name;
			output["edges"].append(edge_output);
			if (route.empty())
				RCLCPP_INFO(this->get_logger(), "edge %u: no route through the clearance poses (reference %.2f rad)", edge_index, edge["reference_length"].asDouble());
			else
				RCLCPP_INFO(this->get_logger(), "edge %u: %.2f rad via %s (reference %.2f), collision free", edge_index, length, route_name.c_str(), edge["reference_length"].asDouble());
		}
		std::ofstream(output_file) << output;
		RCLCPP_INFO(this->get_logger(), "Done.");
	}

	// Joint moves start -> middle -> goal; the middle pose is pushed along the distance gradients of the colliding poses.
	void planEdgesWithMiddlePose(const Json::Value& edges, const moveit::core::RobotModelConstPtr& model, const moveit::core::JointModelGroup* group, const std::string& group_name, const planning_scene_monitor::PlanningSceneMonitorPtr& scene, const Eigen::Matrix3d& rotation, const std::string& output_file)
	{
		const double check_step = 0.02;  // rad
		const double push_step = 0.05;  // rad per iteration
		const double safe_distance = 0.01;  // m
		const int max_iterations = 200;
		moveit::core::RobotState state(model);
		state.setToDefaultValues();
		const collision_detection::DistanceRequest distance_request = closest_ik::CloseRequest(state, group, safe_distance);
		Json::Value output;
		for (Json::ArrayIndex edge_index = 0; edge_index < edges.size() && rclcpp::ok(); ++edge_index)
		{
			const Json::Value& edge = edges[edge_index];
			const Eigen::Vector3d object_position(edge["object"][0].asDouble(), edge["object"][1].asDouble(), edge["object"][2].asDouble());
			scene_geometry::MoveObject(scene, scene_geometry::MakeIsometry(object_position, rotation));
			Joints start_joints, goal_joints;
			for (const Json::Value& value : edge["start"])
				start_joints.push_back(value.asDouble());
			for (const Json::Value& value : edge["goal"])
				goal_joints.push_back(value.asDouble());
			Joints middle_joints = start_joints;
			for (size_t joint_index = 0; joint_index < middle_joints.size(); ++joint_index)
				middle_joints[joint_index] = 0.5 * (start_joints[joint_index] + goal_joints[joint_index]);
			std::vector<Joints> path;
			int num_colliding = 0;
			int iteration = 0;
			for (; iteration <= max_iterations; ++iteration)
			{
				path.assign(1, start_joints);
				num_colliding = 0;
				Eigen::VectorXd push = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(start_joints.size()));
				for (int segment = 0; segment < 2; ++segment)
				{
					const Joints& from = segment == 0 ? start_joints : middle_joints;
					const Joints& to = segment == 0 ? middle_joints : goal_joints;
					double largest_change = 0.0;
					for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
						largest_change = std::max(largest_change, std::abs(to[joint_index] - from[joint_index]));
					const int num_checks = std::max(1, static_cast<int>(std::ceil(largest_change / check_step)));
					for (int check_index = 1; check_index <= num_checks; ++check_index)
					{
						const double fraction = static_cast<double>(check_index) / num_checks;
						Joints pose = from;
						for (size_t joint_index = 0; joint_index < pose.size(); ++joint_index)
							pose[joint_index] += fraction * (to[joint_index] - from[joint_index]);
						path.push_back(pose);
						state.setJointGroupPositions(group, pose);
						state.update();
						if (planning_scene_monitor::LockedPlanningSceneRO(scene)->isStateValid(state, group_name))
							continue;
						++num_colliding;
						// How much this pose moves when the middle pose moves.
						const double middle_share = segment == 0 ? fraction : 1.0 - fraction;
						const closest_ik::ClosePairs close_pairs = closest_ik::FindClosePairs(scene, state, group, distance_request, safe_distance);
						for (size_t pair_index = 0; pair_index < close_pairs.dists.size(); ++pair_index)
							if (close_pairs.dists[pair_index] < safe_distance)
								push += middle_share * (safe_distance - close_pairs.dists[pair_index]) * close_pairs.gradients[pair_index].transpose();
					}
				}
				if (num_colliding == 0 || push.norm() < 1e-12 || iteration == max_iterations)
					break;
				push.normalize();
				for (size_t joint_index = 0; joint_index < middle_joints.size(); ++joint_index)
				{
					const moveit::core::VariableBounds& bounds = group->getActiveJointModels()[joint_index]->getVariableBounds().front();
					middle_joints[joint_index] += push_step * push(static_cast<Eigen::Index>(joint_index));
					if (bounds.position_bounded_)
						middle_joints[joint_index] = std::clamp(middle_joints[joint_index], bounds.min_position_, bounds.max_position_);
				}
			}
			double length = 0.0;
			for (size_t waypoint_index = 1; waypoint_index < path.size(); ++waypoint_index)
			{
				double squared_step = 0.0;
				for (size_t joint_index = 0; joint_index + 1 < path[waypoint_index].size(); ++joint_index)
					squared_step += (path[waypoint_index][joint_index] - path[waypoint_index - 1][joint_index]) * (path[waypoint_index][joint_index] - path[waypoint_index - 1][joint_index]);
				length += std::sqrt(squared_step);
			}
			Json::Value edge_output;
			edge_output["reference_length_rad"] = edge["reference_length"];
			edge_output["length_rad"] = length;
			edge_output["num_colliding_checks"] = num_colliding;
			edge_output["iterations"] = iteration;
			for (const Joints& pose : path)
			{
				Json::Value waypoint_output(Json::arrayValue);
				for (double value : pose)
					waypoint_output.append(value);
				edge_output["path"].append(waypoint_output);
			}
			output["edges"].append(edge_output);
			RCLCPP_INFO(this->get_logger(), "edge %u: middle pose %.2f rad (reference %.2f), %d iterations, %s", edge_index, length, edge["reference_length"].asDouble(), iteration, num_colliding == 0 ? "collision free" : "STILL COLLIDES");
		}
		std::ofstream(output_file) << output;
		RCLCPP_INFO(this->get_logger(), "Done.");
	}

	// For each saved edge: where the straight joint move first collides, with what, whether it is free without the object, and the path through home.
	void diagnoseEdges(const Json::Value& edges, const moveit::core::RobotModelConstPtr& model, const moveit::core::JointModelGroup* group, const std::string& group_name, const planning_scene_monitor::PlanningSceneMonitorPtr& scene, const Eigen::Matrix3d& rotation, const std::string& output_file)
	{
		const Joints home_joints = this->getParameter<std::vector<double>>("initial_joints", std::vector<double>());
		moveit::core::RobotState state(model);
		state.setToDefaultValues();
		struct Walk
		{
			bool free = true;
			double first_fraction = -1.0;
			int num_colliding = 0;
			int num_checks = 0;
			std::set<std::string> pairs;
		};
		const auto walk = [&](const Joints& from, const Joints& to)
		{
			Walk result;
			double largest_change = 0.0;
			for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
				largest_change = std::max(largest_change, std::abs(to[joint_index] - from[joint_index]));
			result.num_checks = std::max(1, static_cast<int>(std::ceil(largest_change / 0.02)));
			Joints pose(from.size());
			for (int check_index = 0; check_index < result.num_checks; ++check_index)
			{
				const double fraction = static_cast<double>(check_index) / result.num_checks;
				for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
					pose[joint_index] = from[joint_index] + fraction * (to[joint_index] - from[joint_index]);
				state.setJointGroupPositions(group, pose.data());
				state.update();
				planning_scene_monitor::LockedPlanningSceneRO locked(scene);
				if (locked->isStateValid(state, group_name))
					continue;
				++result.num_colliding;
				if (result.free)
				{
					result.free = false;
					result.first_fraction = fraction;
				}
				collision_detection::CollisionRequest request;
				request.group_name = group_name;
				request.contacts = true;
				request.max_contacts = 50;
				request.max_contacts_per_pair = 1;
				collision_detection::CollisionResult response;
				locked->checkCollision(request, response, state);
				if (response.contacts.empty())
					result.pairs.insert("joint limit or constraint");
				for (const auto& contact : response.contacts)
					result.pairs.insert(contact.first.first + " - " + contact.first.second);
			}
			return result;
		};
		const auto distance = [](const Joints& a, const Joints& b)
		{
			double squared = 0.0;
			for (size_t joint_index = 0; joint_index + 1 < a.size(); ++joint_index)
				squared += (a[joint_index] - b[joint_index]) * (a[joint_index] - b[joint_index]);
			return std::sqrt(squared);
		};
		// Joints 1-3 (base) and 4-end (wrist) moved in separate straight stages; the wrist stage keeps the camera off the forearm.
		const size_t first_wrist_joint = 3;
		const auto make_waypoints = [&](int kind, const Joints& from, const Joints& to)
		{
			Joints stage_one = from, stage_two = from;
			for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
			{
				const bool is_wrist = joint_index >= first_wrist_joint;
				if (kind == 0)  // wrist first, then base
					stage_one[joint_index] = is_wrist ? to[joint_index] : from[joint_index];
				if (kind == 1)  // base first, then wrist
					stage_one[joint_index] = is_wrist ? from[joint_index] : to[joint_index];
				if (kind == 2)  // wrist to home, base, wrist to the goal
				{
					stage_one[joint_index] = is_wrist ? home_joints[joint_index] : from[joint_index];
					stage_two[joint_index] = is_wrist ? home_joints[joint_index] : to[joint_index];
				}
			}
			if (kind == 2)
				return std::vector<Joints>{from, stage_one, stage_two, to};
			return std::vector<Joints>{from, stage_one, to};
		};
		const char* stage_names[3] = {"wrist first", "base first", "wrist to home, base, wrist to goal"};
		int num_stage_free[3] = {0, 0, 0}, num_any_stage_free = 0;
		double sum_best_stage_length = 0.0, sum_reference_when_any_free = 0.0, sum_best_of_both = 0.0;
		Json::Value output;
		std::map<std::string, int> pair_counts;
		int num_free_without_object = 0, num_via_home_free = 0, num_edges = 0, num_still_blocked_by_ground_or_self = 0;
		double sum_reference = 0.0, sum_direct = 0.0, sum_via_home = 0.0, sum_via_home_free_only = 0.0, sum_reference_when_free = 0.0;
		for (Json::ArrayIndex edge_index = 0; edge_index < edges.size(); ++edge_index)
		{
			const Json::Value& edge = edges[edge_index];
			const Eigen::Vector3d object_position(edge["object"][0].asDouble(), edge["object"][1].asDouble(), edge["object"][2].asDouble());
			Joints start_joints, goal_joints;
			for (const Json::Value& value : edge["start"])
				start_joints.push_back(value.asDouble());
			for (const Json::Value& value : edge["goal"])
				goal_joints.push_back(value.asDouble());
			scene_geometry::MoveObject(scene, scene_geometry::MakeIsometry(object_position, rotation));
			const Walk direct = walk(start_joints, goal_joints);
			Walk to_home, from_home;
			if (home_joints.size() == start_joints.size())
			{
				to_home = walk(start_joints, home_joints);
				from_home = walk(home_joints, goal_joints);
			}
			const bool via_home_free = to_home.free && from_home.free && home_joints.size() == start_joints.size();
			double best_stage_length = -1.0;
			std::string stage_text;
			for (int kind = 0; kind < 3 && home_joints.size() == start_joints.size(); ++kind)
			{
				const std::vector<Joints> waypoints = make_waypoints(kind, start_joints, goal_joints);
				bool all_free = true;
				double length = 0.0;
				for (size_t segment = 0; segment + 1 < waypoints.size() && all_free; ++segment)
				{
					all_free = walk(waypoints[segment], waypoints[segment + 1]).free;
					length += distance(waypoints[segment], waypoints[segment + 1]);
				}
				if (!all_free)
					continue;
				++num_stage_free[kind];
				if (best_stage_length < 0.0 || length < best_stage_length)
					best_stage_length = length;
				stage_text += std::string(stage_names[kind]) + " " + std::to_string(length).substr(0, 4) + "; ";
			}
			if (best_stage_length >= 0.0)
			{
				++num_any_stage_free;
				sum_best_stage_length += best_stage_length;
				sum_reference_when_any_free += edge["reference_length"].asDouble();
			}
			sum_best_of_both += best_stage_length >= 0.0 ? std::min(best_stage_length, edge["reference_length"].asDouble()) : edge["reference_length"].asDouble();
			scene_geometry::MoveObject(scene, scene_geometry::MakeIsometry(Eigen::Vector3d(5.0, 5.0, 5.0), rotation));
			const Walk without_object = walk(start_joints, goal_joints);
			++num_edges;
			const double reference = edge["reference_length"].asDouble();
			const double direct_length = distance(start_joints, goal_joints);
			const double via_home_length = home_joints.size() == start_joints.size() ? distance(start_joints, home_joints) + distance(home_joints, goal_joints) : -1.0;
			sum_reference += reference;
			sum_direct += direct_length;
			if (via_home_free)
			{
				++num_via_home_free;
				sum_via_home_free_only += via_home_length;
				sum_reference_when_free += reference;
			}
			sum_via_home += via_home_length;
			if (without_object.free)
				++num_free_without_object;
			else
				++num_still_blocked_by_ground_or_self;
			for (const std::string& pair : direct.pairs)
				++pair_counts[pair];
			std::string pairs_text;
			for (const std::string& pair : direct.pairs)
				pairs_text += pair + "; ";
			Json::Value edge_output;
			edge_output["reference_length_rad"] = reference;
			edge_output["straight_distance_rad"] = direct_length;
			edge_output["via_home_length_rad"] = via_home_length;
			edge_output["first_collision_fraction"] = direct.first_fraction;
			edge_output["share_of_move_colliding"] = static_cast<double>(direct.num_colliding) / direct.num_checks;
			edge_output["contact_pairs"] = pairs_text;
			edge_output["via_home_free"] = via_home_free;
			edge_output["free_without_object"] = without_object.free;
			edge_output["staged_paths_free"] = stage_text;
			edge_output["best_staged_length_rad"] = best_stage_length;
			output["edges"].append(edge_output);
			RCLCPP_INFO(this->get_logger(), "edge %u: OMPL %.1f rad, straight %.1f, via home %.1f (%s) | straight move collides from %.0f%% on, %.0f%% of it colliding | with: %s | free without the object: %s | staged paths free: %s", edge_index, reference, direct_length, via_home_length, via_home_free ? "free" : "blocked", 100.0 * direct.first_fraction, 100.0 * direct.num_colliding / direct.num_checks, pairs_text.c_str(), without_object.free ? "yes" : "no", stage_text.c_str());
		}
		RCLCPP_INFO(this->get_logger(), "SUMMARY %d edges: straight move free once the object and turntable are removed: %d; still blocked without them (ground or the arm itself): %d", num_edges, num_free_without_object, num_still_blocked_by_ground_or_self);
		for (const auto& entry : pair_counts)
			RCLCPP_INFO(this->get_logger(), "SUMMARY contact pair %s: in %d of %d edges", entry.first.c_str(), entry.second, num_edges);
		RCLCPP_INFO(this->get_logger(), "SUMMARY path through home: free on %d of %d edges; on those edges mean length %.1f rad against OMPL %.1f rad (all edges: straight %.1f, OMPL %.1f)", num_via_home_free, num_edges, num_via_home_free ? sum_via_home_free_only / num_via_home_free : 0.0, num_via_home_free ? sum_reference_when_free / num_via_home_free : 0.0, sum_direct / std::max(1, num_edges), sum_reference / std::max(1, num_edges));
		for (int kind = 0; kind < 3; ++kind)
			RCLCPP_INFO(this->get_logger(), "SUMMARY staged path '%s': free on %d of %d edges", stage_names[kind], num_stage_free[kind], num_edges);
		RCLCPP_INFO(this->get_logger(), "SUMMARY at least one staged path free on %d of %d edges; on those edges the shortest staged path is %.1f rad on average against OMPL %.1f rad; mean over all edges if each uses the shorter of the two: %.1f rad against OMPL %.1f rad", num_any_stage_free, num_edges, num_any_stage_free ? sum_best_stage_length / num_any_stage_free : 0.0, num_any_stage_free ? sum_reference_when_any_free / num_any_stage_free : 0.0, sum_best_of_both / std::max(1, num_edges), sum_reference / std::max(1, num_edges));
		std::ofstream(output_file) << output;
		RCLCPP_INFO(this->get_logger(), "Done.");
	}

	template <typename T>
	T getParameter(const std::string& name, const T& fallback)
	{
		if (!this->has_parameter(name))
			this->declare_parameter(name, fallback);
		return this->get_parameter(name).get_value<T>();
	}
};

int main(int argc, char* argv[])
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<DetourPlannerComparisonNode>();
	std::thread spin([node]() { rclcpp::spin(node); });
	node->run();
	rclcpp::shutdown();
	spin.join();
	return 0;
}
