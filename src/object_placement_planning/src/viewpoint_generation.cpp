#include "object_placement_planning/viewpoint_generation.hpp"

#include <algorithm>
#include <cmath>
#include <random>

#include <vtkNew.h>
#include <vtkStaticCellLocator.h>

#include "object_placement_planning/mesh_utils.hpp"
#include "object_placement_planning/pose_utils.hpp"
#include "object_placement_planning/potential_field_sampler.hpp"
#include "object_placement_planning/real_cost_planning.hpp"

namespace viewpoint_generation
{

namespace
{

// The turntable top: the mesh's lowest z.
double GetBasePlaneHeight(const vtkSmartPointer<vtkPolyData>& mesh)
{
	double bounds[6];
	mesh->GetBounds(bounds);
	return bounds[4];
}

// Faces resting on the turntable can't be seen; zero area drops them from sampling and coverage.
MeshData ExcludeBasePlaneFaces(MeshData mesh, double base_plane_height, double tolerance)
{
	const double downward_normal_z = -0.9;
	mesh.total_area = 0.0;
	for (size_t face_index = 0; face_index < mesh.NumFaces(); ++face_index)
	{
		if (mesh.face_centers[face_index].z() < base_plane_height + tolerance && mesh.face_normals[face_index].z() < downward_normal_z)
			mesh.face_areas[face_index] = 0.0;
		mesh.total_area += mesh.face_areas[face_index];
	}
	return mesh;
}

// Keeps the whole camera body, from the viewpoint back to the flange, this far from the object's surface.
std::vector<ViewpointCandidate> RemoveCandidatesWithCameraNearObject(const vtkSmartPointer<vtkPolyData>& mesh, std::vector<ViewpointCandidate> candidates, double clearance, double camera_length)
{
	vtkNew<vtkStaticCellLocator> locator;
	locator->SetDataSet(mesh);
	locator->BuildLocator();
	const int num_body_samples = 20;  // 5 mm apart: a body crossing the surface always has a sample near it
	std::vector<ViewpointCandidate> kept_candidates;
	for (ViewpointCandidate& candidate : candidates)
	{
		bool is_clear = true;
		for (int sample_index = 0; sample_index <= num_body_samples && is_clear; ++sample_index)
		{
			const Eigen::Vector3d body_point = candidate.camera_pos - (camera_length * sample_index / num_body_samples) * candidate.view_dir.normalized();
			double point[3] = {body_point.x(), body_point.y(), body_point.z()};
			double closest_point[3];
			vtkIdType cell_id;
			int sub_id;
			double squared_distance;
			locator->FindClosestPoint(point, closest_point, cell_id, sub_id, squared_distance);
			is_clear = std::sqrt(squared_distance) >= clearance;
		}
		if (is_clear)
			kept_candidates.push_back(std::move(candidate));
	}
	return kept_candidates;
}

// Distance to the turntable and its stand: a solid cylinder running down from the turntable top.
double GetDistanceToTurntable(const Eigen::Vector3d& point, double top_height, double radius)
{
	const double radial_gap = std::max(0.0, point.head<2>().norm() - radius);
	const double height_gap = std::max(0.0, point.z() - top_height);
	return std::hypot(radial_gap, height_gap);
}

// Keeps the whole camera body, from the viewpoint back to the flange, this far from the turntable and its stand.
std::vector<ViewpointCandidate> RemoveCandidatesNearTurntable(std::vector<ViewpointCandidate> candidates, double top_height, double radius, double clearance, double camera_length)
{
	const int num_body_samples = 20;
	std::vector<ViewpointCandidate> kept_candidates;
	for (ViewpointCandidate& candidate : candidates)
	{
		bool is_clear = true;
		for (int sample_index = 0; sample_index <= num_body_samples && is_clear; ++sample_index)
		{
			const Eigen::Vector3d body_point = candidate.camera_pos - (camera_length * sample_index / num_body_samples) * candidate.view_dir.normalized();
			is_clear = GetDistanceToTurntable(body_point, top_height, radius) >= clearance;
		}
		if (is_clear)
			kept_candidates.push_back(std::move(candidate));
	}
	return kept_candidates;
}

bool IsSightLineThroughTurntable(const Eigen::Vector3d& camera_position, const Eigen::Vector3d& face_center, double top_height, double radius)
{
	// Faces sit on or above the turntable top, so a camera above it sees past it.
	if (camera_position.z() >= top_height)
		return false;
	const double sample_step = 0.002;  // m
	const int num_samples = std::max(1, static_cast<int>(std::ceil((face_center - camera_position).norm() / sample_step)));
	for (int sample_index = 1; sample_index < num_samples; ++sample_index)
	{
		const Eigen::Vector3d point = camera_position + (face_center - camera_position) * (static_cast<double>(sample_index) / num_samples);
		if (point.z() < top_height - 1e-4 && point.head<2>().norm() < radius)
			return true;
	}
	return false;
}

// The turntable hides faces whose sight line passes through it.
std::vector<ViewpointCandidate> RemoveFacesHiddenByTurntable(const MeshData& mesh, std::vector<ViewpointCandidate> candidates, double top_height, double radius)
{
	std::vector<ViewpointCandidate> kept_candidates;
	for (ViewpointCandidate& candidate : candidates)
	{
		for (size_t face_index = 0; face_index < mesh.NumFaces(); ++face_index)
		{
			if (!candidate.visible_mask[face_index] || !IsSightLineThroughTurntable(candidate.camera_pos, mesh.face_centers[face_index], top_height, radius))
				continue;
			candidate.visible_mask[face_index] = 0;
			--candidate.num_visible_faces;
		}
		if (candidate.num_visible_faces > 0)
			kept_candidates.push_back(std::move(candidate));
	}
	return kept_candidates;
}

}  // namespace

GeneratedViewpoints GenerateViewpoints(const Settings& settings)
{
	const vtkSmartPointer<vtkPolyData> original_mesh = LoadAndScaleMesh(settings.mesh_path, settings.mesh_scale);
	MeshData simplified_mesh = BuildMeshData(SimplifyMesh(original_mesh, settings.target_faces));
	const double base_plane_height = GetBasePlaneHeight(original_mesh);
	if (settings.use_turntable)
		simplified_mesh = ExcludeBasePlaneFaces(simplified_mesh, base_plane_height, settings.base_plane_tolerance);

	std::mt19937 rng(static_cast<unsigned int>(settings.random_seed));
	std::vector<ViewpointCandidate> candidates = settings.candidate_generation_method == "grid" ? GenerateViewCandidates(simplified_mesh, settings.n_surface_samples, settings.standoff_distances, settings.tilt_angles_deg, rng) : GeneratePotentialFieldViewCandidates(simplified_mesh, settings.n_surface_samples, settings.standoff_distances, rng);
	GeneratedViewpoints result;
	result.num_candidates = static_cast<int>(candidates.size());

	candidates = FilterByClearance(original_mesh, std::move(candidates), settings.min_clearance);
	candidates = RemoveCandidatesWithCameraNearObject(original_mesh, std::move(candidates), settings.camera_object_clearance, settings.camera_length);
	if (settings.use_turntable)
		candidates = RemoveCandidatesNearTurntable(std::move(candidates), base_plane_height, settings.turntable_radius, settings.turntable_clearance, settings.camera_length);
	const VisibilityChecker visibility_checker(simplified_mesh);
	candidates = ComputeVisibility(visibility_checker, std::move(candidates), settings.fov_deg, settings.max_distance, settings.angle_threshold_deg, settings.max_rays_per_view);
	if (settings.use_turntable)
		candidates = RemoveFacesHiddenByTurntable(simplified_mesh, std::move(candidates), base_plane_height, settings.turntable_radius);
	result.num_visible_candidates = static_cast<int>(candidates.size());

	const std::vector<const ViewpointCandidate*> selected = GreedySelectViewpoints(simplified_mesh, candidates, settings.target_area_visibility, settings.min_new_area);
	result.area_visibility = ComputeAreaVisibility(simplified_mesh, selected);
	for (const ViewpointCandidate* candidate : selected)
	{
		ViewpointCandidate viewpoint = *candidate;
		viewpoint.tcp_pose = ConvertViewpointToTcpPose(viewpoint.camera_pos, viewpoint.view_dir, settings.object_translation_world, settings.object_rotation_world, settings.t_tcp_camera);
		result.selected.push_back(std::move(viewpoint));
	}
	return result;
}

}  // namespace viewpoint_generation
