#pragma once

#include "eb_core/core_types.hpp"
#include "eb_core/core_geometry.hpp"
#include "eb_core/core_trajectory_utils.hpp"
#include "eb_core/core_params.hpp"

#include <memory>
#include <vector>

namespace eb::core
{

class ReplanChecker
{
public:
  // Autoware의 파라미터 세트를 core에서 설정하기 위한 구조체
  struct Config
  {
    bool enable{true};
    double max_path_shape_around_ego_lat_dist{0.5};
    double max_path_shape_forward_lat_dist{0.5};
    double max_path_shape_forward_lon_dist{30.0};
    double max_ego_moving_dist{5.0};
    double max_goal_moving_dist{2.0};
    double max_delta_time_sec{2.0};
  };

  ReplanChecker(const EgoNearestParam & ego_nearest_param, const Config & config);

  void setConfig(const Config & config);

  // Autoware: isResetRequired(const PlannerData &)
  bool isResetRequired(const PlannerData & planner_data) const;

  // Autoware: isReplanRequired(const PlannerData &, const rclcpp::Time &)
  // → 여기서는 current_time_sec [s] 로 대체
  bool isReplanRequired(const PlannerData & planner_data, double current_time_sec) const;

  // Autoware: updateData(const PlannerData &, bool, const rclcpp::Time &)
  void updateData(
    const PlannerData & planner_data,
    bool is_replan_required,
    double current_time_sec);

private:
  EgoNearestParam ego_nearest_param_;

  // algorithm parameters (이름은 Autoware 원본과 동일하게 유지)
  bool   enable_{true};
  double max_path_shape_around_ego_lat_dist_{0.5};
  double max_path_shape_forward_lat_dist_{0.5};
  double max_path_shape_forward_lon_dist_{30.0};
  double max_ego_moving_dist_{5.0};
  double max_goal_moving_dist_{2.0};
  double max_delta_time_sec_{2.0};

  // previous variables for isResetRequired
  std::shared_ptr<std::vector<TrajectoryPoint>> prev_traj_points_ptr_{nullptr};
  std::shared_ptr<Pose> prev_ego_pose_ptr_{nullptr};

  // previous variable for isReplanRequired
  std::shared_ptr<double> prev_replanned_time_sec_ptr_{nullptr};

  bool isPathAroundEgoChanged(
    const PlannerData & planner_data,
    const std::vector<TrajectoryPoint> & prev_traj_points) const;

  bool isPathForwardChanged(
    const PlannerData & planner_data,
    const std::vector<TrajectoryPoint> & prev_traj_points) const;

  bool isPathGoalChanged(
    const PlannerData & planner_data,
    const std::vector<TrajectoryPoint> & prev_traj_points) const;
};

}  // namespace eb::core
