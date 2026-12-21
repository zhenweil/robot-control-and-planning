// Replays a saved tour in MoveIt for visual debugging: takes each edge's path from the result file,
// animates it in RViz by publishing joint states (replay_mode display, needs only robot_state_publisher and RViz), or executes it through move_group (replay_mode execute).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <json/json.h>
#include <moveit/collision_detection/collision_common.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/cartesian_interpolator.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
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
		const std::string replay_solver = this->GetParameter<std::string>("replay_solver", "saved");
		const double max_move_per_step = this->GetParameter<double>("reconfiguration_check_camera_move_per_step", 0.01);  // m
		const double max_turn_per_step = this->GetParameter<double>("reconfiguration_check_camera_turn_per_step_deg", 2.00535) * M_PI / 180.0;
		const double max_joint_jump = this->GetParameter<double>("path_check_max_joint_jump_deg", 10.0) * M_PI / 180.0;
		const std::string replay_edges_text = this->GetParameter<std::string>("replay_edges", "");
		const double pause_seconds = this->GetParameter<double>("pause_sec", 1.0);
		const bool is_showing_collisions = this->GetParameter<bool>("show_collisions", true);
		this->collision_hold_seconds = this->GetParameter<double>("collision_hold_sec", 3.0);
		const bool is_looping = this->GetParameter<bool>("loop", false);
		const Eigen::Vector3d nominal = ToVector3(this->GetParameter<std::vector<double>>("object_translation_world", {0.5, 0.0, 0.15}), Eigen::Vector3d(0.5, 0.0, 0.15));
		const Eigen::Matrix3d rotation = RotationFromRpyDeg(this->GetParameter<std::vector<double>>("object_rotation_rpy_deg", {0.0, 0.0, 0.0}));

		Json::Value result;
		std::ifstream(result_file) >> result;
		if (!result.isMember("joint_solutions") || !result.isMember("edge_paths") || !result.isMember("x"))
		{
			RCLCPP_ERROR(this->get_logger(), "result_file %s has no joint_solutions, edge_paths or object position", result_file.c_str());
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
		std::vector<std::vector<Joints>> edge_paths;
		for (const Json::Value& path_json : result["edge_paths"])
		{
			std::vector<Joints> path;
			for (const Json::Value& waypoint_json : path_json)
			{
				Joints waypoint;
				for (const Json::Value& value : waypoint_json)
					waypoint.push_back(value.asDouble());
				path.push_back(waypoint);
			}
			edge_paths.push_back(path);
		}
		if (tour_poses.empty() || edge_paths.size() + 1 != tour_poses.size())
		{
			RCLCPP_ERROR(this->get_logger(), "result_file %s: %zu edge paths do not match %zu poses", result_file.c_str(), edge_paths.size(), tour_poses.size());
			return;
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
		const bool is_execute_mode = replay_mode == "execute";
		const bool is_replaying_moveit = replay_solver == "moveit";
		if (is_replaying_moveit && (is_execute_mode || this->group->getSolverInstance() == nullptr))
		{
			RCLCPP_ERROR(this->get_logger(), "replay_solver moveit needs replay_mode display and an IK solver for %s", this->group_name.c_str());
			return;
		}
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
			double saved_total_length = 0.0;
			double moveit_total_length = 0.0;
			int num_moveit_stops = 0;
			for (size_t edge_index = 0; edge_index + 1 < tour_poses.size() && rclcpp::ok(); ++edge_index)
			{
				if (!selected_edges.empty() && selected_edges.count(edge_index) == 0)
					continue;
				if (is_replaying_moveit)
				{
					const robot_trajectory::RobotTrajectoryPtr saved_trajectory = MakeTimedTrajectory(this->model, this->group_name, edge_paths[edge_index]);
					double saved_length = 0.0;
					if (saved_trajectory)
						saved_length = GetPathLength(saved_trajectory);
					const robot_trajectory::RobotTrajectoryPtr moveit_trajectory = this->ReplayMoveItEdge(edge_index, tour_poses[edge_index], tour_poses[edge_index + 1], max_move_per_step, max_turn_per_step, max_joint_jump, saved_length, pause_seconds);
					saved_total_length += saved_length;
					// Where MoveIt stops short, the run's detour counts.
					if (moveit_trajectory)
						moveit_total_length += GetPathLength(moveit_trajectory);
					else
					{
						moveit_total_length += saved_length;
						++num_moveit_stops;
					}
					continue;
				}
				const bool used_ompl = result["edge_used_ompl"][static_cast<Json::ArrayIndex>(edge_index)].asBool();
				const robot_trajectory::RobotTrajectoryPtr trajectory = MakeTimedTrajectory(this->model, this->group_name, edge_paths[edge_index]);
				if (!trajectory)
				{
					RCLCPP_ERROR(this->get_logger(), "edge %zu (pose %zu -> %zu): no path (failed in the run)", edge_index, edge_index, edge_index + 1);
					if (is_execute_mode)
						return;
					this->HoldPose(tour_poses[edge_index + 1], pause_seconds);
					continue;
				}
				RCLCPP_INFO(this->get_logger(), "edge %zu (pose %zu -> %zu): %s, joint path %.2f rad, %.1f s", edge_index, edge_index, edge_index + 1, used_ompl ? "detour path" : "straight camera path", GetPathLength(trajectory), trajectory->getDuration());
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
			if (is_replaying_moveit)
				RCLCPP_INFO(this->get_logger(), "total joint path: saved %.2f rad, MoveIt %.2f rad (%d edges MoveIt cannot follow use the saved path)", saved_total_length, moveit_total_length, num_moveit_stops);
		} while (is_looping && rclcpp::ok());
		RCLCPP_INFO(this->get_logger(), "Done. Holding the last pose until Ctrl-C.");
		while (!is_execute_mode && rclcpp::ok())
			this->HoldPose(tour_poses.back(), 1.0);
	}

private:
	void PublishJointState(const moveit::core::RobotState& state)
	{
		sensor_msgs::msg::JointState message;
		message.header.stamp = this->now();
		message.name = state.getVariableNames();
		message.position.assign(state.getVariablePositions(), state.getVariablePositions() + state.getVariableCount());
		this->joint_state_publisher->publish(message);
	}

	// MoveIt follows the camera line from the saved pose, as its count does.
	// Returns MoveIt's trajectory, or null if it stops short of the line's end.
	robot_trajectory::RobotTrajectoryPtr ReplayMoveItEdge(size_t edge_index, const Joints& from, const Joints& to, double max_move_per_step, double max_turn_per_step, double max_joint_jump, double saved_length, double pause_seconds)
	{
		moveit::core::RobotState state(this->model);
		state.setToDefaultValues();
		const moveit::core::LinkModel* link = this->model->getLinkModel("tool0");
		state.setJointGroupPositions(this->group, to);
		state.update();
		const Eigen::Isometry3d target = state.getGlobalLinkTransform(link);
		state.setJointGroupPositions(this->group, from);
		state.update();
		const moveit::core::GroupStateValidityCallbackFn is_valid = [this](moveit::core::RobotState* checked_state, const moveit::core::JointModelGroup* checked_group, const double* joint_values)
		{
			checked_state->setJointGroupPositions(checked_group, joint_values);
			checked_state->update();
			return planning_scene_monitor::LockedPlanningSceneRO(this->scene)->isStateValid(*checked_state, checked_group->getName());
		};
		std::vector<moveit::core::RobotStatePtr> states;
		const double followed_share = moveit::core::CartesianInterpolator::computeCartesianPath(&state, this->group, states, link, target, true, moveit::core::MaxEEFStep(max_move_per_step, max_turn_per_step), moveit::core::JumpThreshold(max_joint_jump, 0.0), is_valid).value;
		std::vector<Joints> path;
		for (const moveit::core::RobotStatePtr& path_state : states)
		{
			Joints joints;
			path_state->copyJointGroupPositions(this->group, joints);
			path.push_back(joints);
		}
		const bool is_followed = followed_share >= 1.0 - 1e-6;
		const robot_trajectory::RobotTrajectoryPtr trajectory = MakeTimedTrajectory(this->model, this->group_name, path);
		if (is_followed && trajectory)
			RCLCPP_INFO(this->get_logger(), "edge %zu (pose %zu -> %zu): MoveIt follows the line, joint path %.2f rad (saved %.2f rad)", edge_index, edge_index, edge_index + 1, GetPathLength(trajectory), saved_length);
		else
			RCLCPP_WARN(this->get_logger(), "edge %zu (pose %zu -> %zu): MoveIt stops at %.0f%% of the line (saved %.2f rad)", edge_index, edge_index, edge_index + 1, 100.0 * followed_share, saved_length);
		this->HoldPose(from, 0.2);
		if (trajectory)
			this->AnimateTrajectory(trajectory);
		if (path.empty())
			this->HoldPose(from, pause_seconds);
		else
			this->HoldPose(path.back(), pause_seconds);
		if (is_followed)
			return trajectory;
		return nullptr;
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
	void ShowStraightMoveCollision(const Joints& from, const Joints& saved_to)
	{
		// The planner moves the shorter way round every joint that can turn a full turn, so show that move.
		std::vector<double> lower_limit;
		std::vector<double> upper_limit;
		for (const moveit::core::JointModel* joint_model : this->group->getActiveJointModels())
		{
			const moveit::core::VariableBounds& bounds = joint_model->getVariableBounds()[0];
			lower_limit.push_back(bounds.position_bounded_ ? bounds.min_position_ : -std::numeric_limits<double>::infinity());
			upper_limit.push_back(bounds.position_bounded_ ? bounds.max_position_ : std::numeric_limits<double>::infinity());
		}
		const Joints to = joint_travel::ShiftToNearestTurn(saved_to, from, lower_limit, upper_limit);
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
		RCLCPP_INFO(this->get_logger(), "  the straight joint move is collision-free");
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
	moveit::core::RobotModelConstPtr model;
	const moveit::core::JointModelGroup* group = nullptr;
	planning_scene_monitor::PlanningSceneMonitorPtr scene;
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
