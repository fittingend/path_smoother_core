#pragma once
// path_smoother_core/include/eb_core/core_types.hpp

#include <vector>

namespace eb::core
{

// ROS geometry_msgs::msg::Point 대체
struct Point
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

// ROS geometry_msgs::msg::Quaternion 대체
struct Quaternion
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

// ROS geometry_msgs::msg::Pose 대체
struct Pose
{
  Point position;
  Quaternion orientation;
};

// ROS autoware_planning_msgs::msg::TrajectoryPoint 대체
struct TrajectoryPoint
{
  Pose pose;

  // path_smoother에서 실제로 사용하는 속도/각속도 필드만 정의
  double longitudinal_velocity_mps{0.0};
  double lateral_velocity_mps{0.0};
  double heading_rate_rps{0.0};

  bool is_final{false};
};

// ROS autoware_planning_msgs::msg::PathPoint 대체
struct PathPoint
{
  Pose pose;

  double longitudinal_velocity_mps{0.0};
  double lateral_velocity_mps{0.0};
  double heading_rate_rps{0.0};

  bool is_final{false};
};

// ROS nav_msgs::msg::Odometry 에서 path_smoother가 쓰는 부분만
struct Odometry
{
  Pose pose;
  double longitudinal_velocity_mps{0.0};
};

// Autoware Path / Trajectory 메시지와 대응되는 컨테이너 타입
using Trajectory = std::vector<TrajectoryPoint>;
using Path = std::vector<PathPoint>;

}  // namespace eb::core
