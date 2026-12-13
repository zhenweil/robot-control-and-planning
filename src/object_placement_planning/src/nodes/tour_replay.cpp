// Replays a saved tour in MoveIt for visual debugging: plans each edge like the final tour check does (the straight joint move if it is free, else OMPL),
// animates it in RViz by publishing joint states (replay_mode display, needs only robot_state_publisher and RViz), or executes it through move_group (replay_mode execute).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <json/json.h>
#include <moveit/collision_detection/collision_common.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rclcpp/rclcpp.hpp>

#include "object_placement_planning/marker_utils.hpp"
#include "object_placement_planning/object_gtsp_co_optimize_setup.hpp"
#include "object_placement_planning/real_cost_planning.hpp"
#include "object_placement_planning/scene_geometry.hpp"
#include "object_placement_planning/viewpoint_io.hpp"

namespace
{

using Joints = std::vector<double>;

// Joint path length of a trajectory, the last joint (the camera spin) left out, as the tour lengths count it.
double GetPathLength(const robot_trajectory::RobotTrajectoryPtr& trajectory)
{
	double length = 0.0;
	for (size_t waypoint_index = 1; waypoint_index < trajectory->getWayPointCount(); ++waypoint_index)
	{
		Joints previous, current;
		trajectory->getWayPoint(waypoint_index - 1).copyJointGroupPositions(trajectory->getGroup(), previous);
		trajectory->getWayPoint(waypoint_index).copyJointGroupPositions(trajectory->getGroup(), current);
		double squared_step = 0.0;
		for (size_t joint_index = 0; joint_index + 1 < current.size(); ++joint_index)
			squared_step += (current[joint_index] - previous[joint_index]) * (current[joint_index] - previous[joint_index]);
		length += std::sqrt(squared_step);
	}
	return length;
}

}  // namespace

class TourReplayNode : public rclcpp::Node
{
public:
	TourReplayNode() : Node("tour_replay", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)) {}

	void run()
	{
		this->group_name = this->GetParameter<std::string>("group_name", "manipulator");
		const std::string mesh_path = this->GetParameter<std::string>("mesh_path", "");
		const double mesh_scale = this->GetParameter<double>("mesh_scale", 0.01);
		const std::string result_file = this->GetParameter<std::string>("result_file", "");
		const std::string replay_mode = this->GetParameter<std::string>("replay_mode", "display");
		const std::string replay_edges_text = this->GetParameter<std::string>("replay_edges", "");
		const double pause_seconds = this->GetParameter<double>("pause_sec", 1.0);
		const bool is_showing_collisions = this->GetParameter<bool>("show_collisions", true);
		this->collision_hold_seconds = this->GetParameter<double>("collision_hold_sec", 3.0);
		const bool is_looping = this->GetParameter<bool>("loop", false);
		this->planning_time = this->GetParameter<double>("edge_planning_time", 0.5);
		this->num_planning_attempts = static_cast<int>(this->GetParameter<int64_t>("edge_planning_attempts", 3));
		this->retry_planning_time = this->GetParameter<double>("edge_retry_planning_time", 5.0);
		const Eigen::Vector3d nominal = ToVector3(this->GetParameter<std::vector<double>>("object_translation_world", {0.5, 0.0, 0.15}), Eigen::Vector3d(0.5, 0.0, 0.15));
		const Eigen::Matrix3d rotation = RotationFromRpyDeg(this->GetParameter<std::vector<double>>("object_rotation_rpy_deg", {0.0, 0.0, 0.0}));

		Json::Value result;
		std::ifstream(result_file) >> result;
		if (!result.isMember("joint_solutions") || !result.isMember("x"))
		{
			RCLCPP_ERROR(this->get_logger(), "result_file %s has no joint_solutions or object position", result_file.c_str());
			return;
		}
		std::vector<Joints> tour_poses;
		for (const Json::Value& pose : result["joint_solutions"])
		{
			Joints joints;
			for (const Json::Value& value : pose)
				joints.push_back(value.asDouble());
			tour_poses.push_back(joints);
		}
		const Eigen::Vector3d object_position(result["x"].asDouble(), result["y"].asDouble(), result["z"].asDouble());
		RCLCPP_INFO(this->get_logger(), "%zu tour poses, object at abs (%.4f, %.4f, %.4f) m, mode %s", tour_poses.size(), object_position.x(), object_position.y(), object_position.z(), replay_mode.c_str());

		robot_model_loader::RobotModelLoader loader(this->shared_from_this(), "robot_description");
		this->model = loader.getModel();
		this->group = this->model->getJointModelGroup(this->group_name);
		this->scene = BuildLocalCollisionScene(this->shared_from_this(), mesh_path, mesh_scale, nominal, rotation);
		object_gtsp_co_optimize::AddMountingSurface(this->scene);
		object_gtsp_co_optimize::AddTurntable(this->scene, mesh_path, mesh_scale);
		scene_geometry::MoveObject(this->scene, scene_geometry::MakeIsometry(object_position, rotation));
		this->pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(this->model, this->shared_from_this(), "ompl");
		this->pipeline->displayComputedMotionPlans(false);
		this->pipeline->checkSolutionPaths(false);
		const bool is_execute_mode = replay_mode == "execute";
		if (is_execute_mode)
			this->ShowSceneInMoveGroup();
		this->joint_state_publisher = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
		this->mesh_path = mesh_path;
		this->mesh_scale = mesh_scale;
		this->object_pose = scene_geometry::MakeIsometry(object_position, rotation);
		this->PublishObjectMarkers(mesh_path, mesh_scale, object_position, rotation);

		std::set<size_t> selected_edges;
		std::stringstream edges_stream(replay_edges_text);
		std::string token;
		while (std::getline(edges_stream, token, ','))
			if (!token.empty())
				selected_edges.insert(static_cast<size_t>(std::stoul(token)));
		std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group;
		if (is_execute_mode)
		{
			move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(this->shared_from_this(), this->group_name);
			move_group->startStateMonitor();
			move_group->setMaxVelocityScalingFactor(1.0);
			move_group->setMaxAccelerationScalingFactor(1.0);
			this->MoveToPose(move_group, tour_poses.front());
		}
		else
		{
			this->HoldPose(tour_poses.front(), 1.0);
		}
		do
		{
			for (size_t edge_index = 0; edge_index + 1 < tour_poses.size() && rclcpp::ok(); ++edge_index)
			{
				if (!selected_edges.empty() && selected_edges.count(edge_index) == 0)
					continue;
				bool used_ompl = false;
				const robot_trajectory::RobotTrajectoryPtr trajectory = this->PlanEdge(tour_poses[edge_index], tour_poses[edge_index + 1], used_ompl);
				if (!trajectory)
				{
					RCLCPP_ERROR(this->get_logger(), "edge %zu (pose %zu -> %zu): no path found, skipped", edge_index, edge_index, edge_index + 1);
					continue;
				}
				RCLCPP_INFO(this->get_logger(), "edge %zu (pose %zu -> %zu): %s, joint path %.2f rad, %.1f s", edge_index, edge_index, edge_index + 1, used_ompl ? "OMPL detour" : "straight joint move", GetPathLength(trajectory), trajectory->getDuration());
				if (is_execute_mode)
				{
					moveit_msgs::msg::RobotTrajectory trajectory_message;
					trajectory->getRobotTrajectoryMsg(trajectory_message);
					const moveit::core::MoveItErrorCode code = move_group->execute(trajectory_message);
					if (code != moveit::core::MoveItErrorCode::SUCCESS)
						RCLCPP_ERROR(this->get_logger(), "edge %zu: execution failed (error code %d)", edge_index, code.val);
				}
				else
				{
					if (used_ompl && is_showing_collisions)
						this->ShowStraightMoveCollision(tour_poses[edge_index], tour_poses[edge_index + 1]);
					this->AnimateTrajectory(trajectory);
					this->HoldPose(tour_poses[edge_index + 1], pause_seconds);
				}
			}
		} while (is_looping && rclcpp::ok());
		RCLCPP_INFO(this->get_logger(), "Done. Holding the last pose until Ctrl-C.");
		while (!is_execute_mode && rclcpp::ok())
			this->HoldPose(tour_poses.back(), 1.0);
	}

private:
	// The straight joint move if every pose on it is free (checked every 0.02 rad), else the shortest OMPL path; null if neither.
	robot_trajectory::RobotTrajectoryPtr PlanEdge(const Joints& from, const Joints& to, bool& used_ompl)
	{
		used_ompl = false;
		moveit::core::RobotState start_state(this->model);
		start_state.setToDefaultValues();
		moveit::core::RobotState goal_state(start_state);
		start_state.setJointGroupPositions(this->group, from);
		goal_state.setJointGroupPositions(this->group, to);
		start_state.update();
		goal_state.update();
		double largest_change = 0.0;
		for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
			largest_change = std::max(largest_change, std::abs(to[joint_index] - from[joint_index]));
		const int num_checks = std::max(1, static_cast<int>(std::ceil(largest_change / 0.02)));
		bool is_straight_move_free = true;
		moveit::core::RobotState check_state(start_state);
		Joints pose(from.size());
		for (int check_index = 0; check_index <= num_checks && is_straight_move_free; ++check_index)
		{
			const double fraction = static_cast<double>(check_index) / num_checks;
			for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
				pose[joint_index] = from[joint_index] + fraction * (to[joint_index] - from[joint_index]);
			is_straight_move_free = scene_geometry::IsStateValid(this->scene, &check_state, this->group, pose.data());
		}
		robot_trajectory::RobotTrajectoryPtr trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(this->model, this->group_name);
		if (is_straight_move_free)
		{
			trajectory->addSuffixWayPoint(start_state, 0.0);
			trajectory->addSuffixWayPoint(goal_state, 0.0);
			const trajectory_processing::TimeOptimalTrajectoryGeneration time_parameterization;
			time_parameterization.computeTimeStamps(*trajectory);
			return trajectory;
		}
		used_ompl = true;
		const planning_scene::PlanningSceneConstPtr planning_scene = this->scene->getPlanningScene();
		robot_trajectory::RobotTrajectoryPtr best_trajectory;
		double best_length = 0.0;
		const int num_rounds = 2;
		for (int round = 0; round < num_rounds && !best_trajectory; ++round)
		{
			const double time_per_attempt = round == 0 ? this->planning_time : this->retry_planning_time;
			const int num_attempts = round == 0 ? this->num_planning_attempts : 1;
			for (int attempt = 0; attempt < num_attempts; ++attempt)
			{
				planning_interface::MotionPlanRequest request;
				request.group_name = this->group_name;
				request.allowed_planning_time = time_per_attempt;
				request.num_planning_attempts = 1;
				moveit::core::robotStateToRobotStateMsg(start_state, request.start_state);
				request.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(goal_state, this->group));
				planning_interface::MotionPlanResponse response;
				if (!this->pipeline->generatePlan(planning_scene, request, response) || !response.trajectory_)
					continue;
				const double length = GetPathLength(response.trajectory_);
				if (!best_trajectory || length < best_length)
				{
					best_trajectory = response.trajectory_;
					best_length = length;
				}
			}
		}
		if (!best_trajectory)
			return nullptr;
		const trajectory_processing::TimeOptimalTrajectoryGeneration time_parameterization;
		time_parameterization.computeTimeStamps(*best_trajectory);
		return best_trajectory;
	}

	void PublishJointState(const moveit::core::RobotState& state)
	{
		sensor_msgs::msg::JointState message;
		message.header.stamp = this->now();
		message.name = state.getVariableNames();
		message.position.assign(state.getVariablePositions(), state.getVariablePositions() + state.getVariableCount());
		this->joint_state_publisher->publish(message);
	}

	// Publishes the trajectory's state every 20 ms in real time.
	void AnimateTrajectory(const robot_trajectory::RobotTrajectoryPtr& trajectory)
	{
		const auto start_time = std::chrono::steady_clock::now();
		const double duration = trajectory->getDuration();
		moveit::core::RobotStatePtr state = std::make_shared<moveit::core::RobotState>(trajectory->getFirstWayPoint());
		while (rclcpp::ok())
		{
			const double elapsed = std::min(duration, std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count());
			trajectory->getStateAtDurationFromStart(elapsed, state);
			this->PublishJointState(*state);
			if (elapsed >= duration)
				return;
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
		}
	}

	// Keeps publishing one pose for the given seconds (RViz needs a steady joint state).
	void HoldPose(const Joints& pose, double seconds)
	{
		moveit::core::RobotState state(this->model);
		state.setToDefaultValues();
		state.setJointGroupPositions(this->group, pose);
		state.update();
		const auto start_time = std::chrono::steady_clock::now();
		do
		{
			this->PublishJointState(state);
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
		} while (rclcpp::ok() && std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count() < seconds);
	}

	// Plays the straight joint move up to its first collision, holds there with the touching parts in red and the pair named, then restores the markers.
	void ShowStraightMoveCollision(const Joints& from, const Joints& to)
	{
		double largest_change = 0.0;
		for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
			largest_change = std::max(largest_change, std::abs(to[joint_index] - from[joint_index]));
		const int num_checks = std::max(1, static_cast<int>(std::ceil(largest_change / 0.02)));
		moveit::core::RobotState state(this->model);
		state.setToDefaultValues();
		Joints pose(from.size());
		for (int check_index = 0; check_index <= num_checks && rclcpp::ok(); ++check_index)
		{
			const double fraction = static_cast<double>(check_index) / num_checks;
			for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
				pose[joint_index] = from[joint_index] + fraction * (to[joint_index] - from[joint_index]);
			state.setJointGroupPositions(this->group, pose);
			state.update();
			collision_detection::CollisionResult response;
			bool is_valid = true;
			{
				planning_scene_monitor::LockedPlanningSceneRO locked(this->scene);
				is_valid = locked->isStateValid(state, this->group_name);
				if (!is_valid)
				{
					collision_detection::CollisionRequest request;
					request.group_name = this->group_name;
					request.contacts = true;
					request.max_contacts = 50;
					request.max_contacts_per_pair = 1;
					locked->checkCollision(request, response, state);
				}
			}
			if (is_valid)
				continue;
			this->HighlightCollision(state, response, fraction);
			this->AnimateStraightMove(from, pose);
			this->HoldPose(pose, this->collision_hold_seconds);
			this->ClearCollisionHighlight();
			return;
		}
		RCLCPP_INFO(this->get_logger(), "  the straight move is collision-free at replay (the object or limits differ from the run)");
	}

	void AnimateStraightMove(const Joints& from, const Joints& to)
	{
		double largest_change = 0.0;
		for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
			largest_change = std::max(largest_change, std::abs(to[joint_index] - from[joint_index]));
		const double duration = std::clamp(largest_change, 0.5, 4.0);
		moveit::core::RobotState state(this->model);
		state.setToDefaultValues();
		const auto start_time = std::chrono::steady_clock::now();
		Joints pose(from.size());
		while (rclcpp::ok())
		{
			const double fraction = std::min(1.0, std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count() / duration);
			for (size_t joint_index = 0; joint_index < from.size(); ++joint_index)
				pose[joint_index] = from[joint_index] + fraction * (to[joint_index] - from[joint_index]);
			state.setJointGroupPositions(this->group, pose);
			state.update();
			this->PublishJointState(state);
			if (fraction >= 1.0)
				return;
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
		}
	}

	// Red copies of the touching links (and the object if it is touched) and a text with the pairs, on /tour_replay_collision_markers.
	void HighlightCollision(const moveit::core::RobotState& state, const collision_detection::CollisionResult& response, double fraction)
	{
		if (!this->collision_marker_publisher)
			this->collision_marker_publisher = this->create_publisher<visualization_msgs::msg::MarkerArray>("/tour_replay_collision_markers", rclcpp::QoS(1).transient_local());
		visualization_msgs::msg::MarkerArray markers;
		std::set<std::string> touching_names;
		std::string text;
		for (const auto& contact : response.contacts)
		{
			touching_names.insert(contact.first.first);
			touching_names.insert(contact.first.second);
			text += contact.first.first + " - " + contact.first.second + "\n";
		}
		if (response.contacts.empty())
			text = "joint limit or constraint";
		int id = 1;
		Eigen::Vector3d text_position = Eigen::Vector3d::Zero();
		for (const std::string& name : touching_names)
		{
			if (name == "object")
			{
				visualization_msgs::msg::Marker mesh = marker_utils::MakeMarker("tour_replay_object", visualization_msgs::msg::Marker::MESH_RESOURCE, this->now(), 0);
				mesh.mesh_resource = "file://" + this->mesh_path;
				mesh.mesh_use_embedded_materials = false;
				mesh.pose = scene_geometry::ToPoseMsg(this->object_pose);
				mesh.scale.x = mesh.scale.y = mesh.scale.z = this->mesh_scale;
				mesh.color = marker_utils::Rgba(1.0f, 0.1f, 0.1f, 0.9f);
				markers.markers.push_back(mesh);
				text_position = this->object_pose.translation();
				continue;
			}
			const moveit::core::LinkModel* link = this->model->getLinkModel(name, nullptr);
			if (link == nullptr || link->getVisualMeshFilename().empty())
				continue;
			visualization_msgs::msg::Marker mesh = marker_utils::MakeMarker("tour_replay_collision", visualization_msgs::msg::Marker::MESH_RESOURCE, this->now(), id++);
			mesh.mesh_resource = link->getVisualMeshFilename();
			mesh.mesh_use_embedded_materials = false;
			mesh.pose = scene_geometry::ToPoseMsg(state.getGlobalLinkTransform(link) * link->getVisualMeshOrigin());
			mesh.scale.x = link->getVisualMeshScale().x();
			mesh.scale.y = link->getVisualMeshScale().y();
			mesh.scale.z = link->getVisualMeshScale().z();
			mesh.color = marker_utils::Rgba(1.0f, 0.1f, 0.1f, 0.9f);
			markers.markers.push_back(mesh);
			text_position = state.getGlobalLinkTransform(link).translation();
		}
		visualization_msgs::msg::Marker label = marker_utils::MakeMarker("tour_replay_collision_text", visualization_msgs::msg::Marker::TEXT_VIEW_FACING, this->now(), 0);
		label.pose.position = scene_geometry::ToPoint(text_position + Eigen::Vector3d(0.0, 0.0, 0.25));
		label.scale.z = 0.05;
		label.color = marker_utils::Rgba(1.0f, 1.0f, 1.0f, 1.0f);
		label.text = "straight joint move collides at " + std::to_string(static_cast<int>(100.0 * fraction)) + "% of the move\n" + text;
		markers.markers.push_back(label);
		this->collision_marker_publisher->publish(markers);
		this->has_collision_markers = true;
		RCLCPP_INFO(this->get_logger(), "  straight joint move collides at %.0f%% of the move: %s", 100.0 * fraction, text.c_str());
	}

	void ClearCollisionHighlight()
	{
		if (!this->has_collision_markers)
			return;
		visualization_msgs::msg::MarkerArray markers;
		visualization_msgs::msg::Marker clear;
		clear.action = visualization_msgs::msg::Marker::DELETEALL;
		markers.markers.push_back(clear);
		this->collision_marker_publisher->publish(markers);
		this->has_collision_markers = false;
		this->PublishObjectMarkers(this->mesh_path, this->mesh_scale, this->object_pose.translation(), this->object_pose.rotation());
	}

	// The object mesh at its final position and the mounting surface, on the topic the existing RViz config shows.
	void PublishObjectMarkers(const std::string& mesh_path, double mesh_scale, const Eigen::Vector3d& object_position, const Eigen::Matrix3d& rotation)
	{
		if (!this->marker_publisher)
			this->marker_publisher = this->create_publisher<visualization_msgs::msg::MarkerArray>("/object_placement_markers", rclcpp::QoS(1).transient_local());
		visualization_msgs::msg::MarkerArray markers;
		visualization_msgs::msg::Marker mesh = marker_utils::MakeMarker("tour_replay_object", visualization_msgs::msg::Marker::MESH_RESOURCE, this->now(), 0);
		mesh.mesh_resource = "file://" + mesh_path;
		mesh.mesh_use_embedded_materials = false;
		mesh.pose = scene_geometry::ToPoseMsg(scene_geometry::MakeIsometry(object_position, rotation));
		mesh.scale.x = mesh.scale.y = mesh.scale.z = mesh_scale;
		mesh.color = marker_utils::Rgba(0.7f, 0.7f, 0.7f, 0.8f);
		markers.markers.push_back(mesh);
		markers.markers.push_back(object_gtsp_co_optimize::GetMountingSurfaceMarker(this->model->getRootLinkName(), this->now()));
		this->marker_publisher->publish(markers);
	}

	// The object, turntable and mounting surface of the local scene, applied to move_group's scene so RViz shows them.
	void ShowSceneInMoveGroup()
	{
		const rclcpp::Publisher<moveit_msgs::msg::PlanningScene>::SharedPtr scene_publisher = this->create_publisher<moveit_msgs::msg::PlanningScene>("/planning_scene", 10);
		moveit_msgs::msg::PlanningScene scene_message;
		scene_message.is_diff = true;
		scene_message.robot_state.is_diff = true;
		const planning_scene::PlanningSceneConstPtr planning_scene = this->scene->getPlanningScene();
		for (const std::string& object_id : planning_scene->getWorld()->getObjectIds())
		{
			moveit_msgs::msg::CollisionObject object_message;
			if (planning_scene->getCollisionObjectMsg(object_message, object_id))
				scene_message.world.collision_objects.push_back(object_message);
		}
		for (int wait = 0; wait < 50 && scene_publisher->get_subscription_count() == 0 && rclcpp::ok(); ++wait)
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		scene_publisher->publish(scene_message);
		if (scene_publisher->get_subscription_count() == 0)
			RCLCPP_WARN(this->get_logger(), "No move_group is listening on /planning_scene: the object will not show in RViz. Start the robot's MoveIt demo first.");
		std::this_thread::sleep_for(std::chrono::milliseconds(500));
	}

	void MoveToPose(const std::shared_ptr<moveit::planning_interface::MoveGroupInterface>& move_group, const Joints& pose)
	{
		move_group->setStartStateToCurrentState();
		move_group->setJointValueTarget(pose);
		moveit::planning_interface::MoveGroupInterface::Plan plan;
		if (!static_cast<bool>(move_group->plan(plan)) || move_group->execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
			RCLCPP_ERROR(this->get_logger(), "Could not move to the first tour pose.");
	}

	template <typename T>
	T GetParameter(const std::string& name, const T& fallback)
	{
		if (!this->has_parameter(name))
			this->declare_parameter(name, fallback);
		return this->get_parameter(name).get_value<T>();
	}

	std::string group_name;
	double planning_time = 0.5;
	int num_planning_attempts = 3;
	double retry_planning_time = 5.0;
	moveit::core::RobotModelConstPtr model;
	const moveit::core::JointModelGroup* group = nullptr;
	planning_scene_monitor::PlanningSceneMonitorPtr scene;
	std::shared_ptr<planning_pipeline::PlanningPipeline> pipeline;
	rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr collision_marker_publisher;
	bool has_collision_markers = false;
	double collision_hold_seconds = 3.0;
	std::string mesh_path;
	double mesh_scale = 0.01;
	Eigen::Isometry3d object_pose = Eigen::Isometry3d::Identity();
};

int main(int argc, char* argv[])
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<TourReplayNode>();
	std::thread spin([node]() { rclcpp::spin(node); });
	node->run();
	rclcpp::shutdown();
	spin.join();
	return 0;
}
