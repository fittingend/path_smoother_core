#include "eb_core/core_replan_checker.hpp"

#include <cmath>
#include <iostream>

namespace eb::core
{

ReplanChecker::ReplanChecker(const EgoNearestParam & ego_nearest_param, const Config & config)
: ego_nearest_param_(ego_nearest_param)
{
  setConfig(config);
}

void ReplanChecker::setConfig(const Config & config)
{
  enable_                          = config.enable;
  max_path_shape_around_ego_lat_dist_ = config.max_path_shape_around_ego_lat_dist;
  max_path_shape_forward_lat_dist_    = config.max_path_shape_forward_lat_dist;
  max_path_shape_forward_lon_dist_    = config.max_path_shape_forward_lon_dist;
  max_ego_moving_dist_                = config.max_ego_moving_dist;
  max_goal_moving_dist_               = config.max_goal_moving_dist;
  max_delta_time_sec_                 = config.max_delta_time_sec;
}

bool ReplanChecker::isResetRequired(const PlannerData & planner_data) const
{
  const auto & p = planner_data;

  // guard for invalid variables
  if (!prev_traj_points_ptr_ || !prev_ego_pose_ptr_) {
    return true;
  }
  const auto & prev_traj_points = *prev_traj_points_ptr_;

  // path shape changes around ego
  if (isPathAroundEgoChanged(planner_data, prev_traj_points)) {
    std::cout << "[ReplanChecker] reset: path shape around ego changed\n";
    return true;
  }

  // path goal changes
  if (isPathGoalChanged(planner_data, prev_traj_points)) {
    std::cout << "[ReplanChecker] reset: path goal changed\n";
    return true;
  }

  // ego pose jump
  const double delta_dist =
    geometry::calcDistance2d(p.ego_pose.position, prev_ego_pose_ptr_->position);
  if (max_ego_moving_dist_ < delta_dist) {
    std::cout << "[ReplanChecker] reset: ego moved too far\n";
    return true;
  }

  return false;
}

bool ReplanChecker::isReplanRequired(const PlannerData & planner_data, double current_time_sec) const
{
  if (!enable_) {
    return true;
  }

  // guard for invalid variables
  if (!prev_replanned_time_sec_ptr_ || !prev_traj_points_ptr_) {
    return true;
  }
  const auto & prev_traj_points = *prev_traj_points_ptr_;

  // time elapses
  const double delta_time_sec = current_time_sec - *prev_replanned_time_sec_ptr_;
  if (max_delta_time_sec_ < delta_time_sec) {
    return true;
  }

  // path forward changes
  if (isPathForwardChanged(planner_data, prev_traj_points)) {
    std::cout << "[ReplanChecker] replan: path forward shape changed\n";
    return true;
  }

  return false;
}

void ReplanChecker::updateData(
  const PlannerData & planner_data,
  bool is_replan_required,
  double current_time_sec)
{
  const auto & p = planner_data;

  prev_traj_points_ptr_ =
    std::make_shared<std::vector<TrajectoryPoint>>(p.traj_points);
  prev_ego_pose_ptr_ = std::make_shared<Pose>(p.ego_pose);

  if (is_replan_required) {
    prev_replanned_time_sec_ptr_ = std::make_shared<double>(current_time_sec);
  }
}

bool ReplanChecker::isPathAroundEgoChanged(
  const PlannerData & planner_data,
  const std::vector<TrajectoryPoint> & prev_traj_points) const
{
  const auto & p = planner_data;

  // previous trajectory 기준 ego lat offset
  const auto prev_ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(prev_traj_points, p.ego_pose, ego_nearest_param_);
  const double prev_ego_lat_offset =
    trajectory_utils::calcLateralOffset(prev_traj_points, p.ego_pose.position, prev_ego_seg_idx);

  // current trajectory 기준 ego lat offset
  const auto ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(p.traj_points, p.ego_pose, ego_nearest_param_);
  const double ego_lat_offset =
    trajectory_utils::calcLateralOffset(p.traj_points, p.ego_pose.position, ego_seg_idx);

  const double diff_ego_lat_offset = prev_ego_lat_offset - ego_lat_offset;
  if (std::abs(diff_ego_lat_offset) < max_path_shape_around_ego_lat_dist_) {
    return false;
  }

  return true;
}

bool ReplanChecker::isPathForwardChanged(
  const PlannerData & planner_data,
  const std::vector<TrajectoryPoint> & prev_traj_points) const
{
  const auto & p = planner_data;

  // previous trajectory에서 ego segment index
  const std::size_t prev_ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(prev_traj_points, p.ego_pose, ego_nearest_param_);

  constexpr double lon_dist_interval = 10.0;
  for (double lon_dist = lon_dist_interval;
       lon_dist <= max_path_shape_forward_lon_dist_;
       lon_dist += lon_dist_interval) {
    const auto prev_forward_point =
      trajectory_utils::calcLongitudinalOffsetPoint(prev_traj_points, prev_ego_seg_idx, lon_dist);
    if (!prev_forward_point) {
      continue;
    }

    // current trajectory 기준으로 이전 forward point의 lat offset 계산
    const auto forward_seg_idx =
      trajectory_utils::findNearestSegmentIndex(p.traj_points, *prev_forward_point);
    const double forward_lat_offset =
      trajectory_utils::calcLateralOffset(p.traj_points, *prev_forward_point, forward_seg_idx);

    if (max_path_shape_forward_lat_dist_ < std::abs(forward_lat_offset)) {
      return true;
    }
  }

  return false;
}

bool ReplanChecker::isPathGoalChanged(
  const PlannerData & planner_data,
  const std::vector<TrajectoryPoint> & prev_traj_points) const
{
  const auto & p = planner_data;

  // check if the vehicle is stopping
  constexpr double min_vel = 1e-3;
  if (min_vel < std::abs(p.ego_vel)) {
    return false;
  }

  const double goal_moving_dist =
    geometry::calcDistance2d(
      p.traj_points.back().pose.position,
      prev_traj_points.back().pose.position);

  if (goal_moving_dist < max_goal_moving_dist_) {
    return false;
  }

  return true;
}

}  // namespace eb::core
