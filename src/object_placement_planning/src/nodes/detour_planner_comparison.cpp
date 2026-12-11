// Replans saved detour edges (the tour edges whose straight joint move collides) with several OMPL planners and time limits and prints
// the joint path length of each, to see whether another planner makes shorter detours than the one the tours are planned with.

#include <algorithm>
#include <cmath>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <json/json.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <rclcpp/rclcpp.hpp>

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
