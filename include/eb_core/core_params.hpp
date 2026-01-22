#pragma once
// path_smoother_core/include/eb_core/core_params.hpp

#include "eb_core/core_types.hpp"

#include <vector>

namespace eb::core
{

// autoware::path_smoother::PlannerData 대체
struct PlannerData
{
  // 원래: std::vector<TrajectoryPoint> traj_points;
  Trajectory traj_points;

  // 원래: geometry_msgs::msg::Pose ego_pose;
  Pose ego_pose;

  // 원래: double ego_vel{};
  double ego_vel{};

  PlannerData() = default;

  PlannerData(const Trajectory & traj_points_, const Pose & ego_pose_, double ego_vel_)
  : traj_points(traj_points_), ego_pose(ego_pose_), ego_vel(ego_vel_)
  {
  }
};

// autoware::path_smoother::CommonParam 대체
struct CommonParam
{
  // 원래 이름 그대로
  double output_delta_arc_length{};
  double output_backward_traj_length{};

  CommonParam() = default;

  CommonParam(double output_delta_arc_length_, double output_backward_traj_length_)
  : output_delta_arc_length(output_delta_arc_length_),
    output_backward_traj_length(output_backward_traj_length_)
  {
  }
};

// autoware::path_smoother::EgoNearestParam 대체
struct EgoNearestParam
{
  // 원래: double dist_threshold{0.0};
  //       double yaw_threshold{0.0};
  double dist_threshold{0.0};
  double yaw_threshold{0.0};

  EgoNearestParam() = default;

  EgoNearestParam(double dist_threshold_, double yaw_threshold_)
  : dist_threshold(dist_threshold_), yaw_threshold(yaw_threshold_)
  {
  }
};

}  // namespace eb::core
