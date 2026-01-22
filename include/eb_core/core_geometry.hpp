#pragma once
// path_smoother_core/include/eb_core/core_geometry.hpp

#include "eb_core/core_types.hpp"

#include <algorithm>
#include <cmath>

namespace eb::core::geometry
{

// =====================================================
// 공통 상수 / 유틸
// =====================================================

inline double normalizeRadian(double angle)
{
  constexpr double pi = 3.14159265358979323846;
  while (angle > pi) {
    angle -= 2.0 * pi;
  }
  while (angle < -pi) {
    angle += 2.0 * pi;
  }
  return angle;
}

// =====================================================
// getPoint 오버로드 (geometry.hpp: getPoint(...) 대응)
// =====================================================

inline Point getPoint(const Point & p)
{
  return p;
}

inline Point getPoint(const Pose & pose)
{
  return pose.position;
}

inline Point getPoint(const TrajectoryPoint & tp)
{
  return tp.pose.position;
}

inline Point getPoint(const PathPoint & pp)
{
  return pp.pose.position;
}

// =====================================================
// getPose 오버로드 (geometry.hpp: getPose(...) 대응)
// =====================================================

inline Pose getPose(const Pose & p)
{
  return p;
}

inline Pose getPose(const TrajectoryPoint & p)
{
  return p.pose;
}

inline Pose getPose(const PathPoint & p)
{
  return p.pose;
}

// =====================================================
// 거리 관련 유틸 (geometry.hpp: calcDistance2d/3d 대응)
// =====================================================

inline double calcDistance2d(const Point & p1, const Point & p2)
{
  const double dx = p1.x - p2.x;
  const double dy = p1.y - p2.y;
  return std::hypot(dx, dy);
}

template <typename T1, typename T2>
inline double calcDistance2d(const T1 & a, const T2 & b)
{
  const auto p1 = getPoint(a);
  const auto p2 = getPoint(b);
  return calcDistance2d(p1, p2);
}

template <typename T1, typename T2>
inline double calcSquaredDistance2d(const T1 & a, const T2 & b)
{
  const auto p1 = getPoint(a);
  const auto p2 = getPoint(b);
  const double dx = p1.x - p2.x;
  const double dy = p1.y - p2.y;
  return dx * dx + dy * dy;
}

inline double calcDistance3d(const Point & p1, const Point & p2)
{
  const double dx = p1.x - p2.x;
  const double dy = p1.y - p2.y;
  const double dz = p1.z - p2.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

template <typename T1, typename T2>
inline double calcDistance3d(const T1 & a, const T2 & b)
{
  const auto p1 = getPoint(a);
  const auto p2 = getPoint(b);
  return calcDistance3d(p1, p2);
}

// 원래 geometry_utils::isSamePoint 역할
template <typename T1, typename T2>
inline bool isSamePoint(const T1 & a, const T2 & b, double epsilon = 1e-6)
{
  return calcSquaredDistance2d(a, b) <= epsilon * epsilon;
}

// =====================================================
// Quaternion ↔ yaw (geometry.hpp: createQuaternionFromRPY, getRPY 일부 기능 대응)
// =====================================================

inline double yawFromQuaternion(const Quaternion & q)
{
  // ROS geometry_msgs::Quaternion(x,y,z,w) 기준
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

inline Quaternion quaternionFromRPY(double roll, double pitch, double yaw)
{
  const double half_roll = roll * 0.5;
  const double half_pitch = pitch * 0.5;
  const double half_yaw = yaw * 0.5;

  const double cr = std::cos(half_roll);
  const double sr = std::sin(half_roll);
  const double cp = std::cos(half_pitch);
  const double sp = std::sin(half_pitch);
  const double cy = std::cos(half_yaw);
  const double sy = std::sin(half_yaw);

  Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

inline Quaternion quaternionFromYaw(double yaw)
{
  // roll = pitch = 0
  return quaternionFromRPY(0.0, 0.0, yaw);
}

// =====================================================
// elevation / azimuth (geometry.hpp: calcElevationAngle, calcAzimuthAngle 대응)
// =====================================================

inline double calcElevationAngle(const Point & p_from, const Point & p_to)
{
  const double dx = p_to.x - p_from.x;
  const double dy = p_to.y - p_from.y;
  const double dz = p_to.z - p_from.z;

  // -pi/2 <= angle <= pi/2
  const double horiz = std::hypot(dx, dy);
  return std::atan2(dz, horiz);
}

inline double calcAzimuthAngle(const Point & p_from, const Point & p_to)
{
  const double dx = p_to.x - p_from.x;
  const double dy = p_to.y - p_from.y;

  // -pi < angle < pi
  return std::atan2(dy, dx);
}

template <typename P1, typename P2>
inline double calcElevationAngle(const P1 & src, const P2 & dst)
{
  return calcElevationAngle(getPoint(src), getPoint(dst));
}

template <typename P1, typename P2>
inline double calcAzimuthAngle(const P1 & src, const P2 & dst)
{
  return calcAzimuthAngle(getPoint(src), getPoint(dst));
}

// =====================================================
// isDrivingForward (geometry.hpp: isDrivingForward 대응)
// =====================================================

template <class Pose1, class Pose2>
inline bool isDrivingForward(const Pose1 & src_pose_like, const Pose2 & dst_pose_like)
{
  const Pose src_pose = getPose(src_pose_like);
  const Pose dst_pose = getPose(dst_pose_like);

  const double src_yaw = yawFromQuaternion(src_pose.orientation);
  const double pose_direction_yaw =
    calcAzimuthAngle(src_pose.position, dst_pose.position);

  constexpr double pi = 3.14159265358979323846;
  return std::fabs(normalizeRadian(src_yaw - pose_direction_yaw)) < pi / 2.0;
}

// =====================================================
// calcOffsetPose (geometry.hpp: calcOffsetPose 대응)
//  - p : 기준 pose (world 좌표)
//  - x,y,z : p 로컬 좌표계 기준 offset
//  - yaw   : 추가 yaw offset
// =====================================================

inline Pose calcOffsetPose(
  const Pose & p, const double x, const double y, const double z, const double yaw = 0.0)
{
  Pose out = p;

  const double base_yaw = yawFromQuaternion(p.orientation);
  const double total_yaw = base_yaw + yaw;

  const double cos_yaw = std::cos(base_yaw);
  const double sin_yaw = std::sin(base_yaw);

  const double dx_world = cos_yaw * x - sin_yaw * y;
  const double dy_world = sin_yaw * x + cos_yaw * y;

  out.position.x += dx_world;
  out.position.y += dy_world;
  out.position.z += z;

  out.orientation = quaternionFromYaw(total_yaw);

  return out;
}

}  // namespace eb::core::geometry
