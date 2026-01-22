// path_smoother_core/src/core_trajectory_utils.cpp

#include "eb_core/core_trajectory_utils.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

namespace eb::core::trajectory_utils
{

namespace
{
double getYawFromQuat(const Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

// ===============================
// 내부 헬퍼: arc-length 테이블 계산
// s[i] = 0 ~ 누적 거리
// ===============================
std::vector<double> computeArcLengths(const std::vector<TrajectoryPoint> & points)
{
  std::vector<double> s(points.size(), 0.0);
  if (points.size() < 2) {
    return s;
  }

  for (size_t i = 1; i < points.size(); ++i) {
    s[i] = s[i - 1] + geometry::calcDistance2d(points.at(i), points.at(i - 1));
  }
  return s;
}

// ===============================
// 내부 헬퍼: forward/backward 기준으로 orientation 채우기
// Autoware의 insertOrientation 로직을 단순화해서 포팅
// ===============================
void insertOrientationFromPositions(std::vector<TrajectoryPoint> & points)
{
  if (points.size() < 2) {
    return;
  }

  const bool is_forward =
    geometry::isDrivingForward(points.front().pose, points.at(1).pose);

  if (is_forward) {
    // 앞에서 뒤로 진행
    for (size_t i = 0; i + 1 < points.size(); ++i) {
      const Point & src = points.at(i).pose.position;
      const Point & dst = points.at(i + 1).pose.position;
      const double pitch = geometry::calcElevationAngle(src, dst);
      const double yaw   = geometry::calcAzimuthAngle(src, dst);
      points.at(i).pose.orientation = geometry::quaternionFromRPY(0.0, pitch, yaw);
    }
    // 마지막 점은 바로 직전 orientation 재사용
    points.back().pose.orientation = points.at(points.size() - 2).pose.orientation;
  } else {
    // 뒤에서 앞으로 진행 (backward)
    const size_t N = points.size();
    for (size_t i = N - 1; i > 0; --i) {
      const Point & src = points.at(i).pose.position;
      const Point & dst = points.at(i - 1).pose.position;
      const double pitch = geometry::calcElevationAngle(src, dst);
      const double yaw   = geometry::calcAzimuthAngle(src, dst);
      points.at(i).pose.orientation = geometry::quaternionFromRPY(0.0, pitch, yaw);
    }
    // 첫 점 orientation은 두 번째 점과 동일
    points.front().pose.orientation = points.at(1).pose.orientation;
  }
}

}  // namespace

// ===============================
// 1) create_path
// ===============================
Path create_path(Path path_msg, const std::vector<TrajectoryPoint> & traj_points)
{
  path_msg.clear();

  for (const auto & p : traj_points) {
    PathPoint pp;
    pp.pose                      = p.pose;
    pp.longitudinal_velocity_mps = p.longitudinal_velocity_mps;
    pp.lateral_velocity_mps      = p.lateral_velocity_mps;
    pp.heading_rate_rps          = p.heading_rate_rps;
    pp.is_final                  = true;
    path_msg.push_back(pp);
  }

  return path_msg;
}

// ===============================
// 2) resampleTrajectoryPoints
// ===============================
std::vector<TrajectoryPoint> resampleTrajectoryPoints(
  const std::vector<TrajectoryPoint> & traj_points, const double interval)
{
  if (traj_points.size() < 2 || interval <= 0.0) {
    return traj_points;
  }

  // 1) 입력 복사 (stop point 처리 포함)
  std::vector<TrajectoryPoint> input = traj_points;

  // Autoware 원본에서는 "처음으로 v=0이 되는 시점 이후"를 모두 0으로 만듦
  {
    const double stop_eps = 1e-4;
    bool stop_found = false;
    for (auto & p : input) {
      if (!stop_found && std::fabs(p.longitudinal_velocity_mps) < stop_eps) {
        stop_found = true;
      }
      if (stop_found) {
        p.longitudinal_velocity_mps = 0.0;
      }
    }
  }

  // 2) arc-length 테이블 생성
  const auto s = computeArcLengths(input);
  const double total_length = s.back();
  if (total_length < 1e-6) {
    return input;
  }

  // 3) resampling arclength 벡터 생성
  std::vector<double> resampled_s;
  resampled_s.reserve(static_cast<size_t>(total_length / interval) + 2);
  resampled_s.push_back(0.0);
  for (double d = interval; d < total_length; d += interval) {
    resampled_s.push_back(d);
  }
  if (total_length - resampled_s.back() > 1e-3) {
    resampled_s.push_back(total_length);
  }

  // 4) resample (position + 속도/각속도)
  std::vector<TrajectoryPoint> out;
  out.reserve(resampled_s.size());

  const size_t N = input.size();
  size_t seg_idx = 0;

  for (double target_s : resampled_s) {
    // seg_idx 찾기: s[seg_idx] <= target_s <= s[seg_idx+1]
    while (seg_idx + 1 < N && s[seg_idx + 1] < target_s) {
      ++seg_idx;
    }
    if (seg_idx + 1 >= N) {
      seg_idx = N - 2;
    }

    const double seg_len = s[seg_idx + 1] - s[seg_idx];
    double ratio = 0.0;
    if (seg_len > 1e-6) {
      ratio = (target_s - s[seg_idx]) / seg_len;
      ratio = std::clamp(ratio, 0.0, 1.0);
    }

    const auto & p0 = input.at(seg_idx);
    const auto & p1 = input.at(seg_idx + 1);

    TrajectoryPoint r;

    // 위치 보간 (linear)
    r.pose.position.x =
      p0.pose.position.x + (p1.pose.position.x - p0.pose.position.x) * ratio;
    r.pose.position.y =
      p0.pose.position.y + (p1.pose.position.y - p0.pose.position.y) * ratio;
    r.pose.position.z =
      p0.pose.position.z + (p1.pose.position.z - p0.pose.position.z) * ratio;

    // orientation은 나중에 insertOrientationFromPositions에서 계산
    r.pose.orientation = p0.pose.orientation;

    // 속도/각속도: Autoware 기본 옵션은 twist에 zero-order-hold 적용
    r.longitudinal_velocity_mps = p0.longitudinal_velocity_mps;
    r.lateral_velocity_mps      = p0.lateral_velocity_mps;
    r.heading_rate_rps          = p0.heading_rate_rps;

    r.is_final = false;

    out.push_back(r);
  }

  // 5) resampled positions를 기반으로 orientation 계산
  insertOrientationFromPositions(out);

  return out;
}

// ===============================
// 3) resampleTrajectoryPointsWithoutStopPoint
// ===============================
std::vector<TrajectoryPoint> resampleTrajectoryPointsWithoutStopPoint(
  const std::vector<TrajectoryPoint> & traj_points, const double interval)
{
  if (traj_points.size() < 2 || interval <= 0.0) {
    return traj_points;
  }

  // stop point 처리 없이 그대로 진행
  std::vector<TrajectoryPoint> input = traj_points;

  const auto s = computeArcLengths(input);
  const double total_length = s.back();
  if (total_length < 1e-6) {
    return input;
  }

  std::vector<double> resampled_s;
  resampled_s.reserve(static_cast<size_t>(total_length / interval) + 2);
  resampled_s.push_back(0.0);
  for (double d = interval; d < total_length; d += interval) {
    resampled_s.push_back(d);
  }
  if (total_length - resampled_s.back() > 1e-3) {
    resampled_s.push_back(total_length);
  }

  std::vector<TrajectoryPoint> out;
  out.reserve(resampled_s.size());

  const size_t N = input.size();
  size_t seg_idx = 0;

  for (double target_s : resampled_s) {
    while (seg_idx + 1 < N && s[seg_idx + 1] < target_s) {
      ++seg_idx;
    }
    if (seg_idx + 1 >= N) {
      seg_idx = N - 2;
    }

    const double seg_len = s[seg_idx + 1] - s[seg_idx];
    double ratio = 0.0;
    if (seg_len > 1e-6) {
      ratio = (target_s - s[seg_idx]) / seg_len;
      ratio = std::clamp(ratio, 0.0, 1.0);
    }

    const auto & p0 = input.at(seg_idx);
    const auto & p1 = input.at(seg_idx + 1);

    TrajectoryPoint r;

    r.pose.position.x =
      p0.pose.position.x + (p1.pose.position.x - p0.pose.position.x) * ratio;
    r.pose.position.y =
      p0.pose.position.y + (p1.pose.position.y - p0.pose.position.y) * ratio;
    r.pose.position.z =
      p0.pose.position.z + (p1.pose.position.z - p0.pose.position.z) * ratio;

    r.pose.orientation = p0.pose.orientation;  // 임시

    // stop point 특별 처리 없이 그대로 ZOH
    r.longitudinal_velocity_mps = p0.longitudinal_velocity_mps;
    r.lateral_velocity_mps      = p0.lateral_velocity_mps;
    r.heading_rate_rps          = p0.heading_rate_rps;

    r.is_final = false;

    out.push_back(r);
  }

  insertOrientationFromPositions(out);

  return out;
}

// ===============================
// 4) insertStopPoint
// ===============================
void insertStopPoint(
  std::vector<TrajectoryPoint> & traj_points, const Pose & input_stop_pose,
  const size_t stop_seg_idx)
{
  if (traj_points.size() < 2) {
    return;
  }
  if (stop_seg_idx + 1 >= traj_points.size()) {
    return;
  }

  // 1) 세그먼트에 대한 offset 계산
  const Point target_pos = input_stop_pose.position;
  const double offset_to_segment =
    calcLongitudinalOffsetToSegment(traj_points, stop_seg_idx, target_pos);

  const auto & p0 = traj_points.at(stop_seg_idx);
  const auto & p1 = traj_points.at(stop_seg_idx + 1);

  const double seg_len =
    geometry::calcDistance2d(p0.pose.position, p1.pose.position);

  double ratio = 0.0;
  if (seg_len > 1e-6) {
    ratio = offset_to_segment / seg_len;
    ratio = std::clamp(ratio, 0.0, 1.0);
  }

  // 2) 세그먼트 위의 stop_pose 계산 (polyline 보간)
  Pose stop_pose;
  stop_pose.position.x =
    p0.pose.position.x + (p1.pose.position.x - p0.pose.position.x) * ratio;
  stop_pose.position.y =
    p0.pose.position.y + (p1.pose.position.y - p0.pose.position.y) * ratio;
  stop_pose.position.z =
    p0.pose.position.z + (p1.pose.position.z - p0.pose.position.z) * ratio;

  // orientation은 세그먼트 방향을 그대로 사용
  {
    const Point & src = p0.pose.position;
    const Point & dst = p1.pose.position;
    const double pitch = geometry::calcElevationAngle(src, dst);
    const double yaw   = geometry::calcAzimuthAngle(src, dst);
    stop_pose.orientation = geometry::quaternionFromRPY(0.0, pitch, yaw);
  }

  // 3) 세그먼트 끝점과 거의 같은 위치면 해당 점을 직접 stop point로 사용
  if (geometry::isSamePoint(traj_points.at(stop_seg_idx).pose.position, stop_pose.position)) {
    traj_points.at(stop_seg_idx).longitudinal_velocity_mps = 0.0;
    return;
  }
  if (geometry::isSamePoint(traj_points.at(stop_seg_idx + 1).pose.position, stop_pose.position)) {
    traj_points.at(stop_seg_idx + 1).longitudinal_velocity_mps = 0.0;
    return;
  }

  // 4) 그 외에는 stop_pose를 가진 TrajectoryPoint를 중간에 삽입
TrajectoryPoint additional = p0;  // 기타 필드 복사
  additional.pose = stop_pose;
  additional.longitudinal_velocity_mps = 0.0;

  traj_points.insert(
    traj_points.begin() + static_cast<std::ptrdiff_t>(stop_seg_idx + 1), additional);
}

Path resamplePathWithVelocity(const Path & path, const double interval)
{
  if (path.size() < 2 || interval <= 0.0) {
    return path;
  }
  const auto traj = convertToTrajectoryPoints(path);
  const auto resampled_traj = resampleTrajectoryPoints(traj, interval);
  Path out;
  return create_path(out, resampled_traj);
}

// ===============================
// 4) resamplePathByArcLength / resampleTrajectoryByArcLength (debug logging 포함)
// ===============================
Path resamplePathByArcLength(const Path & input, double target_interval_m)
{
  if (input.size() < 2 || target_interval_m <= 1e-3) {
    std::cout << "[DEBUG] resamplePathByArcLength: early return (size="
              << input.size() << ", interval=" << target_interval_m << ")" << std::endl;
    return input;
  }

  // s_in 계산
  std::vector<double> s_in(input.size(), 0.0);
  for (std::size_t i = 1; i < input.size(); ++i) {
    s_in[i] =
      s_in[i - 1] + geometry::calcDistance2d(input[i].pose.position, input[i - 1].pose.position);
  }
  const double total_len = s_in.back();
  if (total_len <= 1e-6) {
    std::cout << "[DEBUG] resamplePathByArcLength: early return (total_len=" << total_len << ")"
              << std::endl;
    return input;
  }

  // s_out 생성
  std::vector<double> s_out;
  s_out.reserve(static_cast<std::size_t>(total_len / target_interval_m) + 2);
  for (double s = 0.0; s < total_len; s += target_interval_m) {
    s_out.push_back(s);
  }
  if (s_out.empty() || std::fabs(s_out.back() - total_len) > 1e-3) {
    s_out.push_back(total_len);
  }

  std::cout << "[DEBUG] resamplePathByArcLength: input_size=" << input.size()
            << ", total_len=" << total_len
            << ", target_interval=" << target_interval_m
            << ", s_out_size=" << s_out.size() << std::endl;

  // 보간
  Path out;
  out.reserve(s_out.size());
  for (double so : s_out) {
    auto it = std::upper_bound(s_in.begin(), s_in.end(), so);
    std::size_t idx1 = static_cast<std::size_t>(std::distance(s_in.begin(), it));
    if (idx1 == 0) idx1 = 1;
    if (idx1 >= s_in.size()) idx1 = s_in.size() - 1;
    const std::size_t idx0 = idx1 - 1;
    const double s0 = s_in[idx0];
    const double s1 = s_in[idx1];
    const double seg_len = s1 - s0;
    const double r = (seg_len > 1e-9) ? std::clamp((so - s0) / seg_len, 0.0, 1.0) : 0.0;

    PathPoint p = input[idx0];
    // position
    p.pose.position.x =
      input[idx0].pose.position.x + (input[idx1].pose.position.x - input[idx0].pose.position.x) * r;
    p.pose.position.y =
      input[idx0].pose.position.y + (input[idx1].pose.position.y - input[idx0].pose.position.y) * r;
    p.pose.position.z =
      input[idx0].pose.position.z + (input[idx1].pose.position.z - input[idx0].pose.position.z) * r;

    // yaw 보간
    const double yaw0 = getYawFromQuat(input[idx0].pose.orientation);
    const double yaw1 = getYawFromQuat(input[idx1].pose.orientation);
    const double yaw = yaw0 + geometry::normalizeRadian(yaw1 - yaw0) * r;
    p.pose.orientation = geometry::quaternionFromYaw(yaw);

    // 속도 등은 선형 보간
    p.longitudinal_velocity_mps =
      input[idx0].longitudinal_velocity_mps +
      (input[idx1].longitudinal_velocity_mps - input[idx0].longitudinal_velocity_mps) * r;
    p.lateral_velocity_mps =
      input[idx0].lateral_velocity_mps +
      (input[idx1].lateral_velocity_mps - input[idx0].lateral_velocity_mps) * r;
    p.heading_rate_rps =
      input[idx0].heading_rate_rps +
      (input[idx1].heading_rate_rps - input[idx0].heading_rate_rps) * r;

    out.push_back(p);
  }

  return out;
}

Trajectory resampleTrajectoryByArcLength(const Trajectory & input, double target_interval_m)
{
  if (input.size() < 2 || target_interval_m <= 1e-3) {
    std::cout << "[DEBUG] resampleTrajectoryByArcLength: early return (size="
              << input.size() << ", interval=" << target_interval_m << ")" << std::endl;
    return input;
  }

  // traj을 path로 변환해 위치/자세 보간 후 다시 traj로 변환
  Path path;
  path.reserve(input.size());
  for (const auto & tp : input) {
    PathPoint pp;
    pp.pose = tp.pose;
    pp.longitudinal_velocity_mps = tp.longitudinal_velocity_mps;
    pp.lateral_velocity_mps = tp.lateral_velocity_mps;
    pp.heading_rate_rps = tp.heading_rate_rps;
    pp.is_final = tp.is_final;
    path.push_back(pp);
  }
  const Path resampled_path = resamplePathByArcLength(path, target_interval_m);

  Trajectory traj_out;
  traj_out.reserve(resampled_path.size());
  for (const auto & pp : resampled_path) {
    TrajectoryPoint tp;
    tp.pose = pp.pose;
    tp.longitudinal_velocity_mps = pp.longitudinal_velocity_mps;
    tp.lateral_velocity_mps = pp.lateral_velocity_mps;
    tp.heading_rate_rps = pp.heading_rate_rps;
    tp.is_final = pp.is_final;
    traj_out.push_back(tp);
  }
  return traj_out;
}

// ===============================
// 5) calcLateralOffset
// ===============================
double calcLateralOffset(
  const std::vector<TrajectoryPoint> & traj_points,
  const Point & query_point,
  std::size_t seg_idx)
{
  if (traj_points.empty()) {
    return 0.0;
  }

  if (traj_points.size() == 1) {
    const auto & p0 = traj_points.front().pose.position;
    return geometry::calcDistance2d(query_point, p0);
  }

  if (seg_idx >= traj_points.size() - 1) {
    seg_idx = traj_points.size() - 2;
  }

  const auto & p0 = traj_points.at(seg_idx).pose.position;
  const auto & p1 = traj_points.at(seg_idx + 1).pose.position;

  const double dx = p1.x - p0.x;
  const double dy = p1.y - p0.y;
  const double len = std::sqrt(dx * dx + dy * dy);
  if (len < 1e-6) {
    return 0.0;
  }

  // unit tangent / normal
  const double tx = dx / len;
  const double ty = dy / len;
  const double nx = -ty;
  const double ny = tx;

  const double qx = query_point.x - p0.x;
  const double qy = query_point.y - p0.y;

  // 좌측 +, 우측 -
  const double lat = qx * nx + qy * ny;
  return lat;
}

// ===============================
// 6) calcLongitudinalOffsetPoint
// ===============================
std::optional<Point> calcLongitudinalOffsetPoint(
  const std::vector<TrajectoryPoint> & traj_points,
  std::size_t start_index,
  double offset_m)
{
  if (traj_points.size() < 2) {
    return std::nullopt;
  }
  if (start_index >= traj_points.size() - 1) {
    return std::nullopt;
  }
  if (offset_m < 0.0) {
    return std::nullopt;
  }

  double remaining = offset_m;

  for (std::size_t i = start_index; i + 1 < traj_points.size(); ++i) {
    const auto & p0 = traj_points.at(i).pose.position;
    const auto & p1 = traj_points.at(i + 1).pose.position;

    const double seg_len = geometry::calcDistance2d(p0, p1);
    if (seg_len < 1e-6) {
      continue;
    }

    if (remaining <= seg_len) {
      const double ratio = remaining / seg_len;

      Point result;
      result.x = p0.x + (p1.x - p0.x) * ratio;
      result.y = p0.y + (p1.y - p0.y) * ratio;
      result.z = p0.z + (p1.z - p0.z) * ratio;
      return result;
    }

    remaining -= seg_len;
  }

  // offset이 전체 길이보다 길면 실패로 간주
  return std::nullopt;
}

// ===============================
// 7) calcArcLength
// ===============================
double calcArcLength(const std::vector<TrajectoryPoint> & traj_points)
{
  if (traj_points.size() < 2) {
    return 0.0;
  }

  double length = 0.0;
  for (std::size_t i = 1; i < traj_points.size(); ++i) {
    length += geometry::calcDistance2d(
      traj_points.at(i - 1).pose.position,
      traj_points.at(i).pose.position);
  }
  return length;
}

// ===============================
// 8) cropForwardPoints
// ===============================
std::vector<TrajectoryPoint> cropForwardPoints(
  const std::vector<TrajectoryPoint> & traj_points,
  const Pose & ego_pose,
  std::size_t ego_seg_idx,
  double forward_length)
{
  if (traj_points.empty()) {
    return {};
  }

  const std::size_t start_idx = std::min(ego_seg_idx, traj_points.size() - 1);
  std::vector<TrajectoryPoint> cropped;
  cropped.reserve(traj_points.size() - start_idx);

  // ego 위치를 시작점으로 사용
  TrajectoryPoint start_point = traj_points.at(start_idx);
  start_point.pose = ego_pose;
  cropped.push_back(start_point);

  double accumulated = 0.0;
  for (std::size_t i = start_idx + 1; i < traj_points.size(); ++i) {
    const auto & prev = cropped.back().pose.position;
    const auto & next = traj_points.at(i).pose.position;

    accumulated += geometry::calcDistance2d(prev, next);
    cropped.push_back(traj_points.at(i));

    if (accumulated >= forward_length) {
      break;
    }
  }

  return cropped;
}

// ===============================
// 10) cropTrajectoryAroundEgoByLength (Autoware-like windowing)
// ===============================
std::vector<TrajectoryPoint> cropTrajectoryAroundEgoByLength(
  const std::vector<TrajectoryPoint> & traj_points,
  const Pose & ego_pose,
  double backward_length,
  double forward_length)
{
  if (traj_points.empty()) {
    return {};
  }

  // 최근접 인덱스
  const std::size_t nearest_idx = findNearestIndex(traj_points, ego_pose.position);
  const double dist_to_nearest =
    geometry::calcDistance2d(traj_points.at(nearest_idx).pose.position, ego_pose.position);
  const double window_sum = std::max(1.0, backward_length + forward_length);

  // ego가 지나치게 먼 경우(odom 미존재 등) 원본을 그대로 반환해 0,0 덮어씌우기 방지
  if (dist_to_nearest > window_sum + 10.0) {
    return traj_points;
  }

  // backward 방향으로 누적 길이 계산
  std::size_t start_idx = nearest_idx;
  double accum = 0.0;
  while (start_idx > 0) {
    const double seg = geometry::calcDistance2d(
      traj_points.at(start_idx).pose.position, traj_points.at(start_idx - 1).pose.position);
    if (accum + seg > backward_length) {
      break;
    }
    accum += seg;
    --start_idx;
  }

  // forward 방향으로 누적 길이 계산
  std::size_t end_idx = nearest_idx;
  accum = 0.0;
  while (end_idx + 1 < traj_points.size()) {
    const double seg = geometry::calcDistance2d(
      traj_points.at(end_idx).pose.position, traj_points.at(end_idx + 1).pose.position);
    if (accum + seg > forward_length) {
      break;
    }
    accum += seg;
    ++end_idx;
  }

  // 잘라내기
  std::vector<TrajectoryPoint> cropped;
  cropped.reserve(end_idx - start_idx + 1);
  for (std::size_t i = start_idx; i <= end_idx; ++i) {
    cropped.push_back(traj_points.at(i));
  }

  // 시작점은 필요 시에만 ego_pose로 덮어쓴다 (너무 멀면 원본 유지)
  if (!cropped.empty() && dist_to_nearest < 0.5) {
    cropped.front().pose = ego_pose;
  }

  return cropped;
}

// ===============================
// 9) searchZeroVelocityIndex
// ===============================
std::optional<std::size_t> searchZeroVelocityIndex(
  const std::vector<TrajectoryPoint> & traj_points,
  std::size_t src_idx,
  std::size_t dst_idx)
{
  if (traj_points.empty() || src_idx >= traj_points.size()) {
    return std::nullopt;
  }
  dst_idx = std::min(dst_idx, traj_points.size());

  constexpr double epsilon = 1e-3;
  for (std::size_t i = src_idx; i < dst_idx; ++i) {
    if (std::fabs(traj_points.at(i).longitudinal_velocity_mps) < epsilon) {
      return i;
    }
  }

  return std::nullopt;
}

std::optional<std::size_t> searchZeroVelocityIndex(
  const std::vector<TrajectoryPoint> & traj_points,
  std::size_t src_idx)
{
  return searchZeroVelocityIndex(traj_points, src_idx, traj_points.size());
}

std::optional<std::size_t> searchZeroVelocityIndex(const std::vector<TrajectoryPoint> & traj_points)
{
  return searchZeroVelocityIndex(traj_points, 0, traj_points.size());
}

}  // namespace eb::core::trajectory_utils
