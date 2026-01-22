#pragma once

#include "eb_core/core_types.hpp"
#include "eb_core/core_geometry.hpp"
#include "eb_core/core_params.hpp"

#include <vector>
#include <optional>
#include <limits>
#include <stdexcept>
#include <cmath>

namespace eb::core
{

namespace trajectory_utils
{

using eb::core::Point;
using eb::core::Pose;
using eb::core::TrajectoryPoint;
using eb::core::PathPoint;
using eb::core::Path;
using eb::core::EgoNearestParam;
namespace geom = eb::core::geometry;

// ===============================
// 1. 기본 유효성 체크
// ===============================
template <class T>
inline void validateNonEmpty(const T & points)
{
  if (points.empty()) {
    throw std::invalid_argument("[core_trajectory_utils] points is empty.");
  }
}

// ===============================
// 2. x, y가 같은 중복 포인트 제거
//    (motion_utils::removeOverlapPoints 기반)
// ===============================
template <class T>
inline T removeOverlapPoints(const T & points, const size_t start_idx = 0)
{
  if (points.size() < start_idx + 1) {
    return points;
  }

  T dst;
  dst.reserve(points.size());

  // 0 ~ start_idx까지는 그대로 복사
  for (size_t i = 0; i <= start_idx; ++i) {
    dst.push_back(points.at(i));
  }

  constexpr double eps = 1e-8;
  for (size_t i = start_idx + 1; i < points.size(); ++i) {
    const auto prev_p = geom::getPoint(dst.back());
    const auto curr_p = geom::getPoint(points.at(i));
    if (std::abs(prev_p.x - curr_p.x) < eps && std::abs(prev_p.y - curr_p.y) < eps) {
      continue;  // xy 완전 겹치는 포인트 제거
    }
    dst.push_back(points.at(i));
  }

  return dst;
}

// ===============================
// 3. 2D 거리 기준 Nearest Index
//    (motion_utils::findNearestIndex)
// ===============================
template <class T>
inline size_t findNearestIndex(const T & points, const Point & point)
{
  validateNonEmpty(points);

  double min_dist = std::numeric_limits<double>::max();
  size_t min_idx = 0;

  for (size_t i = 0; i < points.size(); ++i) {
    const auto dist = geom::calcSquaredDistance2d(points.at(i), point);
    if (dist < min_dist) {
      min_dist = dist;
      min_idx = i;
    }
  }

  return min_idx;
}

// ===============================
// 4. 세그먼트에 대한 Longitudinal Offset
//    (motion_utils::calcLongitudinalOffsetToSegment)
// ===============================
template <class T>
inline double calcLongitudinalOffsetToSegment(
  const T & points, const size_t seg_idx, const Point & p_target,
  const bool throw_exception = false)
{
  if (seg_idx >= points.size() - 1) {
    if (throw_exception) {
      throw std::out_of_range(
        "[core_trajectory_utils] calcLongitudinalOffsetToSegment: seg_idx out of range.");
    }
    return std::numeric_limits<double>::quiet_NaN();
  }

  const auto overlap_removed_points = removeOverlapPoints(points, seg_idx);

  try {
    validateNonEmpty(overlap_removed_points);
  } catch (const std::exception &) {
    if (throw_exception) {
      throw;
    }
    return std::numeric_limits<double>::quiet_NaN();
  }

  if (seg_idx >= overlap_removed_points.size() - 1) {
    if (throw_exception) {
      throw std::runtime_error(
        "[core_trajectory_utils] calcLongitudinalOffsetToSegment: same points.");
    }
    return std::numeric_limits<double>::quiet_NaN();
  }

  const auto p_front = geom::getPoint(overlap_removed_points.at(seg_idx));
  const auto p_back  = geom::getPoint(overlap_removed_points.at(seg_idx + 1));

  const double vx = p_back.x - p_front.x;
  const double vy = p_back.y - p_front.y;
  const double nx = p_target.x - p_front.x;
  const double ny = p_target.y - p_front.y;

  const double seg_norm = std::hypot(vx, vy);
  if (seg_norm < 1e-8) {
    if (throw_exception) {
      throw std::runtime_error(
        "[core_trajectory_utils] calcLongitudinalOffsetToSegment: degenerate segment.");
    }
    return std::numeric_limits<double>::quiet_NaN();
  }

  return (vx * nx + vy * ny) / seg_norm;
}

// ===============================
// 5. Nearest Segment Index
//    (motion_utils::findNearestSegmentIndex)
// ===============================
template <class T>
inline size_t findNearestSegmentIndex(const T & points, const Point & point)
{
  const size_t nearest_idx = findNearestIndex(points, point);

  if (nearest_idx == 0) {
    return 0;
  }
  if (nearest_idx + 1 >= points.size()) {
    return points.size() - 2;
  }

  const double signed_length = calcLongitudinalOffsetToSegment(points, nearest_idx, point);

  if (signed_length <= 0.0) {
    return nearest_idx - 1;
  }

  return nearest_idx;
}

// ===============================
// 6. Signed Arc Length (index-index)
//    (motion_utils::calcSignedArcLength, 인덱스 버전)
// ===============================
template <class T>
inline double calcSignedArcLength(const T & points, const size_t src_idx, const size_t dst_idx)
{
  try {
    validateNonEmpty(points);
  } catch (const std::exception &) {
    return 0.0;
  }

  if (src_idx == dst_idx) {
    return 0.0;
  }

  if (src_idx > dst_idx) {
    return -calcSignedArcLength(points, dst_idx, src_idx);
  }

  double dist_sum = 0.0;
  for (size_t i = src_idx; i < dst_idx; ++i) {
    dist_sum += geom::calcDistance2d(points.at(i), points.at(i + 1));
  }
  return dist_sum;
}

// ===============================
// 7. Signed Arc Length (point-index)
//    (motion_utils::calcSignedArcLength(points, src_point, dst_idx))
// ===============================
template <class T>
inline double calcSignedArcLength(const T & points, const Point & src_point, const size_t dst_idx)
{
  try {
    validateNonEmpty(points);
  } catch (const std::exception &) {
    return 0.0;
  }

  const size_t src_seg_idx = findNearestSegmentIndex(points, src_point);

  const double signed_length_on_traj = calcSignedArcLength(points, src_seg_idx, dst_idx);
  const double signed_length_src_offset =
    calcLongitudinalOffsetToSegment(points, src_seg_idx, src_point);

  return signed_length_on_traj - signed_length_src_offset;
}

// ===============================
// 8. Signed Arc Length (index-point)
//    (motion_utils::calcSignedArcLength(points, src_idx, dst_point))
// ===============================
template <class T>
inline double calcSignedArcLength(
  const T & points, const size_t src_idx, const Point & dst_point)
{
  try {
    validateNonEmpty(points);
  } catch (const std::exception &) {
    return 0.0;
  }

  // definition is symmetric to (points, src_point, dst_idx)
  return -calcSignedArcLength(points, dst_point, src_idx);
}

// ===============================
// 9. Yaw Deviation Helper
//    (universe_utils::calcYawDeviation 기반)
// ===============================
inline double calcYawDeviation(const Pose & base_pose, const Pose & target_pose)
{
  const double base_yaw   = geom::yawFromQuaternion(base_pose.orientation);
  const double target_yaw = geom::yawFromQuaternion(target_pose.orientation);
  return geom::normalizeRadian(target_yaw - base_yaw);
}

// ===============================
// 10. First Nearest Index with Soft Constraints
//     (motion_utils::findFirstNearestIndexWithSoftConstraints)
// ===============================
template <class T>
inline size_t findFirstNearestIndexWithSoftConstraints(
  const T & points, const Pose & pose,
  const double dist_threshold = std::numeric_limits<double>::max(),
  const double yaw_threshold  = std::numeric_limits<double>::max())
{
  validateNonEmpty(points);

  {  // dist + yaw threshold
    const double squared_dist_threshold = dist_threshold * dist_threshold;
    double min_squared_dist = std::numeric_limits<double>::max();
    size_t min_idx          = 0;
    bool is_within_constraints = false;

    for (size_t i = 0; i < points.size(); ++i) {
      const auto squared_dist = geom::calcSquaredDistance2d(points.at(i), pose.position);
      const auto yaw = calcYawDeviation(geom::getPose(points.at(i)), pose);

      if (squared_dist_threshold < squared_dist || yaw_threshold < std::abs(yaw)) {
        if (is_within_constraints) {
          break;
        }
        continue;
      }

      if (min_squared_dist <= squared_dist) {
        continue;
      }

      min_squared_dist      = squared_dist;
      min_idx               = i;
      is_within_constraints = true;
    }

    if (is_within_constraints) {
      return min_idx;
    }
  }

  {  // dist threshold만 사용
    const double squared_dist_threshold = dist_threshold * dist_threshold;
    double min_squared_dist = std::numeric_limits<double>::max();
    size_t min_idx          = 0;
    bool is_within_constraints = false;

    for (size_t i = 0; i < points.size(); ++i) {
      const auto squared_dist = geom::calcSquaredDistance2d(points.at(i), pose.position);

      if (squared_dist_threshold < squared_dist) {
        if (is_within_constraints) {
          break;
        }
        continue;
      }

      if (min_squared_dist <= squared_dist) {
        continue;
      }

      min_squared_dist      = squared_dist;
      min_idx               = i;
      is_within_constraints = true;
    }

    if (is_within_constraints) {
      return min_idx;
    }
  }

  // threshold 없이 그냥 nearest
  return findNearestIndex(points, pose.position);
}

// ===============================
// 11. First Nearest Segment Index with Soft Constraints
//     (motion_utils::findFirstNearestSegmentIndexWithSoftConstraints)
// ===============================
template <class T>
inline size_t findFirstNearestSegmentIndexWithSoftConstraints(
  const T & points, const Pose & pose,
  const double dist_threshold = std::numeric_limits<double>::max(),
  const double yaw_threshold  = std::numeric_limits<double>::max())
{
  const size_t nearest_idx =
    findFirstNearestIndexWithSoftConstraints(points, pose, dist_threshold, yaw_threshold);

  if (nearest_idx == 0) {
    return 0;
  }
  if (nearest_idx + 1 >= points.size()) {
    return points.size() - 2;
  }

  const double signed_length = calcLongitudinalOffsetToSegment(points, nearest_idx, pose.position);

  if (signed_length <= 0.0) {
    return nearest_idx - 1;
  }

  return nearest_idx;
}

// ===============================
// 12. TrajectoryPoint 변환
//     (path_smoother::trajectory_utils::convertToTrajectoryPoint(s))
// ===============================
template <typename T>
inline TrajectoryPoint convertToTrajectoryPoint(const T & point)
{
  TrajectoryPoint traj_point;
  traj_point.pose                      = geom::getPose(point);
  traj_point.longitudinal_velocity_mps = point.longitudinal_velocity_mps;
  traj_point.lateral_velocity_mps      = point.lateral_velocity_mps;
  traj_point.heading_rate_rps          = point.heading_rate_rps;
  return traj_point;
}

template <typename T>
inline std::vector<TrajectoryPoint> convertToTrajectoryPoints(const std::vector<T> & points)
{
  std::vector<TrajectoryPoint> traj_points;
  traj_points.reserve(points.size());
  for (const auto & point : points) {
    traj_points.push_back(convertToTrajectoryPoint(point));
  }
  return traj_points;
}

// ===============================
// 13. getPointIndexAfter
//     (path_smoother::trajectory_utils::getPointIndexAfter)
// ===============================
template <typename T>
inline std::optional<size_t> getPointIndexAfter(
  const T & points, const Point & target_pos, const size_t target_seg_idx,
  const double max_offset, const double min_offset)
{
  if (points.empty()) {
    return std::nullopt;
  }

  double sum_length = -calcLongitudinalOffsetToSegment(points, target_seg_idx, target_pos);

  std::optional<size_t> output_idx{std::nullopt};

  // forward search
  if (sum_length < min_offset) {
    for (size_t i = target_seg_idx + 1; i < points.size(); ++i) {
      sum_length += geom::calcDistance2d(points.at(i), points.at(i - 1));
      if (min_offset < sum_length) {
        output_idx = i - 1;
      }
      if (max_offset < sum_length) {
        break;
      }
    }
    return output_idx;
  }

  // backward search
  for (size_t i = target_seg_idx; 0 < i; --i) {
    sum_length -= geom::calcDistance2d(points.at(i), points.at(i - 1));
    if (sum_length < min_offset) {
      output_idx = i - 1;
    }
    if (sum_length < max_offset) {
      break;
    }
  }

  return output_idx;
}

// ===============================
// 14. Ego Segment Index
//     (path_smoother::trajectory_utils::findEgoSegmentIndex)
// ===============================
template <class T>
inline size_t findEgoSegmentIndex(
  const std::vector<T> & points, const Pose & ego_pose,
  const EgoNearestParam & ego_nearest_param)
{
  return findFirstNearestSegmentIndexWithSoftConstraints(
    points, ego_pose, ego_nearest_param.dist_threshold, ego_nearest_param.yaw_threshold);
}

// ===============================
// 15. updateFrontPointForFix
//     (path_smoother::trajectory_utils::updateFrontPointForFix)
// ===============================
template <typename T>
inline std::optional<size_t> updateFrontPointForFix(
  std::vector<T> & points, std::vector<T> & points_for_fix, const double delta_arc_length,
  const EgoNearestParam & ego_nearest_param)
{
  // 1) points_for_fix에서 ego(front point)의 세그먼트 인덱스 찾기
  const size_t front_seg_idx_for_fix =
    findEgoSegmentIndex(points_for_fix, geom::getPose(points.front()), ego_nearest_param);
  const size_t front_point_idx_for_fix = front_seg_idx_for_fix;
  const auto & front_fix_point = points_for_fix.at(front_point_idx_for_fix);

  // 2) points_for_fix가 points보다 앞쪽으로 더 길게 나가있는지 체크
  const double lon_offset_to_prev_front =
    calcSignedArcLength(points, static_cast<size_t>(0), geom::getPoint(front_fix_point));
  if (0.0 < lon_offset_to_prev_front) {
    // 원본에서는 RCLCPP_DEBUG 찍고 std::nullopt 반환
    return std::nullopt;
  }

  // 3) 앞쪽 편차 거리 계산
  const double dist = geom::calcDistance2d(points.front(), front_fix_point);

  // 4) 편차가 너무 크면 경고만 (여기서는 로그 생략)
  constexpr double max_lat_error = 3.0;
  (void)max_lat_error;
  // if (max_lat_error < dist) { /* warn in ROS 버전 */ }

  // 5) delta_arc_length 기준으로 front point 업데이트 or 삽입
  if (dist < delta_arc_length) {
    // pose만 업데이트
    points.front() = front_fix_point;
  } else {
    // 새로운 front point 삽입
    T new_front_point = front_fix_point;
    points.insert(points.begin(), new_front_point);
  }

  return front_point_idx_for_fix;
}

// ===============================
// 16. CPP에서 구현할 함수 선언부
//     (create_path, resample, insertStopPoint)
// ===============================
Path create_path(Path path_msg, const std::vector<TrajectoryPoint> & traj_points);

std::vector<TrajectoryPoint> resampleTrajectoryPoints(
  const std::vector<TrajectoryPoint> & traj_points, const double interval);

std::vector<TrajectoryPoint> resampleTrajectoryPointsWithoutStopPoint(
  const std::vector<TrajectoryPoint> & traj_points, const double interval);

void insertStopPoint(
  std::vector<TrajectoryPoint> & traj_points, const Pose & input_stop_pose,
  const size_t stop_seg_idx);

// Path를 Trajectory로 변환 후, 위치/자세는 보간하고 속도/각속도는 zero-order-hold로 재샘플
Path resamplePathWithVelocity(const Path & path, const double interval);

// Arc-length 기반 리샘플 (point density 증가용)
Path resamplePathByArcLength(const Path & input, double target_interval_m);
Trajectory resampleTrajectoryByArcLength(const Trajectory & input, double target_interval_m);

// ===============================
// 17. ReplanChecker용 추가 함수 선언
// ===============================

/// @brief 주어진 segment 기준으로 query_point의 signed lateral offset(m)을 계산 (좌측 +, 우측 -)
double calcLateralOffset(
  const std::vector<TrajectoryPoint> & traj_points,
  const Point & query_point,
  std::size_t seg_idx);

/// @brief start_index에서 offset_m 만큼 전방으로 진행한 위치를 반환 (실패 시 nullopt)
std::optional<Point> calcLongitudinalOffsetPoint(
  const std::vector<TrajectoryPoint> & traj_points,
  std::size_t start_index,
  double offset_m);

// ===============================
// 18. trajectory 길이/크롭/stop 검색 유틸
// ===============================
double calcArcLength(const std::vector<TrajectoryPoint> & traj_points);

std::vector<TrajectoryPoint> cropForwardPoints(
  const std::vector<TrajectoryPoint> & traj_points,
  const Pose & ego_pose,
  std::size_t ego_seg_idx,
  double forward_length);

// Autoware-like windowing: ego 기준 backward/forward 길이로 trajectory를 잘라낸다.
std::vector<TrajectoryPoint> cropTrajectoryAroundEgoByLength(
  const std::vector<TrajectoryPoint> & traj_points,
  const Pose & ego_pose,
  double backward_length,
  double forward_length);

std::optional<std::size_t> searchZeroVelocityIndex(
  const std::vector<TrajectoryPoint> & traj_points,
  std::size_t src_idx,
  std::size_t dst_idx);

std::optional<std::size_t> searchZeroVelocityIndex(
  const std::vector<TrajectoryPoint> & traj_points,
  std::size_t src_idx);

std::optional<std::size_t> searchZeroVelocityIndex(
  const std::vector<TrajectoryPoint> & traj_points);

}  // namespace trajectory_utils
}  // namespace eb::core
