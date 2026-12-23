#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <rclcpp/time.hpp>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>
#include <visualization_msgs/msg/marker_array.hpp>


struct MeshData
{
	vtkSmartPointer<vtkPolyData> poly_data;
	std::vector<Eigen::Vector3d> face_centers;
	std::vector<Eigen::Vector3d> face_normals;
	std::vector<double> face_areas;
	double total_area = 0.0;

	size_t NumFaces() const { return face_centers.size(); }
};

struct ViewpointCandidate
{
	Eigen::Vector3d camera_pos = Eigen::Vector3d::Zero();
	Eigen::Vector3d view_dir = Eigen::Vector3d::Zero();
	Eigen::Vector3d target_point = Eigen::Vector3d::Zero();
	int seed_face = -1;
	double distance = 0.0;

	// visible_mask.size() == simplified mesh face count; 1 = face visible from this candidate.
	std::vector<uint8_t> visible_mask;
	int num_visible_faces = 0;

	bool reachable = false;
	geometry_msgs::msg::Pose tcp_pose;

	// Joint values setFromIK solved tcp_pose for (empty if !reachable). Lets tour ordering
	// account for actual joint-space motion, not just Cartesian TCP distance.
	std::vector<double> joint_solution;

	// Several distinct valid (collision-free) IK solutions for tcp_pose, found via randomized
	// re-seeding (see ComputeReachabilityWithCollisionCheck in real_cost_planning.cpp) -- since the arm is
	// redundant, the same TCP pose can be reached via different elbow/wrist configurations. Having
	// several options lets the RKGA-SCP cost model pick whichever pairing between two candidates
	// is actually cheapest, instead of being stuck with one arbitrarily-seeded solution per
	// candidate that may not reflect the true achievable reconfiguration cost. Includes
	// joint_solution as one of its entries when reachable.
	std::vector<std::vector<double>> joint_solutions;
};

// Tour TCP poses from <tour_input_dir>/selected_robot_poses.json, ordered by id.
std::vector<Eigen::Isometry3d> LoadTourTcpPoses(const std::string& tour_input_dir);

// Shared geometry helpers used when placing the object / building markers, common to every
// viewpoint_planner_* node.
Eigen::Vector3d ToVector3(const std::vector<double>& v, const Eigen::Vector3d& fallback);
Eigen::Matrix3d RotationFromRpyDeg(const std::vector<double>& rpy_deg);
Eigen::Isometry3d IsometryFromXyzQuat(const std::vector<double>& xyz, const std::vector<double>& quat_xyzw);
geometry_msgs::msg::Point ToPoint(const Eigen::Vector3d& v);

// Writes selected_viewpoints.{json,csv} (camera_pos/view_dir/target_point/distance/num_visible_faces)
// to output_dir.
void ExportSelectedViewpoints(const std::string& output_dir, const std::vector<const ViewpointCandidate*>& selected);

// Writes selected_robot_poses.{json,csv} (tcp_pose/camera_pos/view_dir/num_visible_faces) to
// output_dir.
void ExportSelectedRobotPoses(const std::string& output_dir, const std::vector<const ViewpointCandidate*>& selected);

// Object mesh + selected (green) + unreachable-visible (orange) candidate markers, plus the
// visiting-order tour line, for /viewpoint_markers.
visualization_msgs::msg::MarkerArray BuildViewpointMarkerArray(
	const rclcpp::Time& stamp,
	const std::string& resolved_mesh_path,
	double mesh_scale,
	const Eigen::Vector3d& object_translation_world,
	const Eigen::Matrix3d& object_rotation_world,
	const std::vector<const ViewpointCandidate*>& selected,
	const std::vector<ViewpointCandidate>& unreachable_visible);

// Colors each mesh face green if `selected` covers it, red otherwise -- diagnostic for why
// achieved visibility falls short of target, since selection silently stops early on no gain.
visualization_msgs::msg::MarkerArray BuildCoverageGapMarkerArray(
	const rclcpp::Time& stamp,
	const MeshData& mesh,
	const Eigen::Vector3d& object_translation_world,
	const Eigen::Matrix3d& object_rotation_world,
	const std::vector<const ViewpointCandidate*>& selected);

// Original mesh (at the object's real pose) and simplified/decimated mesh (offset by
// mesh_comparison_offset), side by side, for /mesh_comparison_markers.
visualization_msgs::msg::MarkerArray BuildMeshComparisonMarkerArray(
	const rclcpp::Time& stamp,
	const std::string& resolved_mesh_path,
	const std::string& resolved_simplified_mesh_path,
	double mesh_scale,
	const Eigen::Vector3d& object_translation_world,
	const Eigen::Matrix3d& object_rotation_world,
	const Eigen::Vector3d& mesh_comparison_offset);

// Red sphere + arrow highlighting the viewpoint the robot is currently driving to during real
// execution, for /viewpoint_markers -- shared by every node's ExecuteTourOnRobot call.
visualization_msgs::msg::MarkerArray BuildCurrentTargetMarkerArray(
	const rclcpp::Time& stamp, const geometry_msgs::msg::Pose& pose);

// selected[i]->tcp_pose for every i, as a world-frame PoseArray, for /cartesian_waypoints.
geometry_msgs::msg::PoseArray BuildWaypointPoseArray(
	const rclcpp::Time& stamp, const std::vector<const ViewpointCandidate*>& selected);
