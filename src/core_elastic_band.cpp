#include "eb_core/core_elastic_band.hpp"

#include "eb_core/core_geometry.hpp"
#include "eb_core/core_trajectory_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>
#include <vector>

namespace
{
using eb::core::EgoNearestParam;
using eb::core::TrajectoryPoint;
namespace geom = eb::core::geometry;
namespace traj_utils = eb::core::trajectory_utils;

template <typename T>
T cropForwardPoints(
  const T & points, const eb::core::Point & target_pos, const size_t target_seg_idx,
  const double forward_length)
{
  if (points.empty()) {
    return T{};
  }

  double sum_length =
    -traj_utils::calcLongitudinalOffsetToSegment(points, target_seg_idx, target_pos);
  for (size_t i = target_seg_idx + 1; i < points.size(); ++i) {
    sum_length += geom::calcDistance2d(points.at(i), points.at(i - 1));
    if (forward_length < sum_length) {
      const size_t end_idx = i;
      return T{points.begin(), points.begin() + static_cast<std::ptrdiff_t>(end_idx)};
    }
  }

  return points;
}

template <typename T>
T cropBackwardPoints(
  const T & points, const eb::core::Point & target_pos, const size_t target_seg_idx,
  const double backward_length)
{
  if (points.empty()) {
    return T{};
  }

  double sum_length =
    -traj_utils::calcLongitudinalOffsetToSegment(points, target_seg_idx, target_pos);
  for (int i = static_cast<int>(target_seg_idx); 0 < i; --i) {
    sum_length -= geom::calcDistance2d(points.at(i), points.at(i - 1));
    if (sum_length < -backward_length) {
      const size_t begin_idx = static_cast<size_t>(i);
      return T{points.begin() + static_cast<std::ptrdiff_t>(begin_idx), points.end()};
    }
  }

  return points;
}

template <typename T>
T cropPoints(
  const T & points, const eb::core::Point & target_pos, const size_t target_seg_idx,
  const double forward_length, const double backward_length)
{
  if (points.empty()) {
    return T{};
  }

  const auto cropped_forward_points =
    cropForwardPoints(points, target_pos, target_seg_idx, forward_length);

  const size_t modified_target_seg_idx =
    std::min(target_seg_idx, cropped_forward_points.size() - 2);
  const auto cropped_points = cropBackwardPoints(
    cropped_forward_points, target_pos, modified_target_seg_idx, backward_length);

  if (cropped_points.size() < 2) {
    return points;
  }

  return cropped_points;
}

void insertOrientationFromPositions(std::vector<TrajectoryPoint> & points)
{
  if (points.size() < 2) {
    return;
  }

  const bool is_forward = geom::isDrivingForward(points.front().pose, points.at(1).pose);

  if (is_forward) {
    for (size_t i = 0; i + 1 < points.size(); ++i) {
      const auto & src = points.at(i).pose.position;
      const auto & dst = points.at(i + 1).pose.position;
      const double pitch = geom::calcElevationAngle(src, dst);
      const double yaw = geom::calcAzimuthAngle(src, dst);
      points.at(i).pose.orientation = geom::quaternionFromRPY(0.0, pitch, yaw);
    }
    points.back().pose.orientation = points.at(points.size() - 2).pose.orientation;
  } else {
    const size_t N = points.size();
    for (size_t i = N - 1; i > 0; --i) {
      const auto & src = points.at(i).pose.position;
      const auto & dst = points.at(i - 1).pose.position;
      const double pitch = geom::calcElevationAngle(src, dst);
      const double yaw = geom::calcAzimuthAngle(src, dst);
      points.at(i).pose.orientation = geom::quaternionFromRPY(0.0, pitch, yaw);
    }
    points.front().pose.orientation = points.at(1).pose.orientation;
  }
}

}  // namespace

namespace eb::core
{

void EBPathSmoother::EBParam::onParam(const std::vector<Parameter> & parameters)
{
  for (const auto & param : parameters) {
    const auto & name = param.name;
    const double value = param.value;

    if (name == "elastic_band.option.enable_warm_start") {
      enable_warm_start = static_cast<bool>(value);
    } else if (name == "elastic_band.option.enable_optimization_validation") {
      enable_optimization_validation = static_cast<bool>(value);
    } else if (name == "elastic_band.common.delta_arc_length") {
      delta_arc_length = value;
    } else if (name == "elastic_band.common.num_points") {
      num_points = static_cast<int>(value);
    } else if (name == "elastic_band.clearance.num_joint_points") {
      num_joint_points = static_cast<int>(value);
    } else if (name == "elastic_band.clearance.clearance_for_fix") {
      clearance_for_fix = value;
    } else if (name == "elastic_band.clearance.clearance_for_joint") {
      clearance_for_joint = value;
    } else if (name == "elastic_band.clearance.clearance_for_smooth") {
      clearance_for_smooth = value;
    } else if (name == "elastic_band.weight.smooth_weight") {
      smooth_weight = value;
    } else if (name == "elastic_band.weight.lat_error_weight") {
      lat_error_weight = value;
    } else if (name == "elastic_band.qp.max_iteration") {
      qp_param.max_iteration = static_cast<int>(value);
    } else if (name == "elastic_band.qp.eps_abs") {
      qp_param.eps_abs = value;
    } else if (name == "elastic_band.qp.eps_rel") {
      qp_param.eps_rel = value;
    } else if (name == "elastic_band.validation.max_error") {
      max_validation_error = value;
    }
  }
}

EBPathSmoother::EBPathSmoother(
  const bool enable_debug_info, const EgoNearestParam ego_nearest_param,
  const CommonParam & common_param, const std::shared_ptr<TimeKeeper> time_keeper_ptr)
: enable_debug_info_(enable_debug_info),
  ego_nearest_param_(ego_nearest_param),
  common_param_(common_param),
  time_keeper_ptr_(time_keeper_ptr)
{
  // Autoware 기본 파라미터 기준 초기값 설정 (elastic_band_smoother.param.yaml)
  eb_param_.enable_warm_start = true;
  eb_param_.enable_optimization_validation = false;
  eb_param_.delta_arc_length = 1.0;  // elastic_band.common.delta_arc_length
  eb_param_.num_points = 100;        // elastic_band.common.num_points
  eb_param_.num_joint_points = 3;    // clearance.num_joint_points
  eb_param_.clearance_for_fix = 0.0;
  eb_param_.clearance_for_joint = 0.1;
  eb_param_.clearance_for_smooth = 0.1;
  eb_param_.smooth_weight = 1.0;
  eb_param_.lat_error_weight = 0.001;
  eb_param_.qp_param.max_iteration = 10000;
  eb_param_.qp_param.eps_abs = 1e-7;
  eb_param_.qp_param.eps_rel = 1e-7;
  eb_param_.max_validation_error = 3.0;
}

void EBPathSmoother::onParam(const std::vector<Parameter> & parameters)
{
  eb_param_.onParam(parameters);
}

void EBPathSmoother::initialize(const bool enable_debug_info, const CommonParam & common_param)
{
  enable_debug_info_ = enable_debug_info;
  common_param_ = common_param;
}

void EBPathSmoother::resetPreviousData()
{
  prev_eb_traj_points_ptr_ = nullptr;
}

std::vector<TrajectoryPoint> EBPathSmoother::smoothTrajectory(
  const std::vector<TrajectoryPoint> & traj_points, const Pose & ego_pose)
{
  if (time_keeper_ptr_) {
    time_keeper_ptr_->tic(__func__);
  }

  const auto get_prev_eb_traj_points = [&]() {
    if (prev_eb_traj_points_ptr_) {
      return *prev_eb_traj_points_ptr_;
    }
    return traj_points;
  };

  // 1. crop trajectory (Autoware와 동일한 길이 기준)
  const double forward_traj_length = eb_param_.num_points * eb_param_.delta_arc_length;
  const double backward_traj_length = common_param_.output_backward_traj_length;
  const size_t ego_seg_idx =
    traj_utils::findEgoSegmentIndex(traj_points, ego_pose, ego_nearest_param_);
  const auto cropped_traj_points =
    cropPoints(traj_points, ego_pose.position, ego_seg_idx, forward_traj_length, backward_traj_length);

  // 2. insert fixed point (warm start)
  auto traj_points_with_fixed_point = cropped_traj_points;
  if (prev_eb_traj_points_ptr_) {
    traj_utils::updateFrontPointForFix(
      traj_points_with_fixed_point, *prev_eb_traj_points_ptr_, eb_param_.delta_arc_length,
      ego_nearest_param_);
  }

  // 3. resample (stop point 제외)
  const auto resampled_traj_points = [&]() {
    auto tmp = traj_utils::resampleTrajectoryPointsWithoutStopPoint(
      traj_points_with_fixed_point, eb_param_.delta_arc_length);
    if (!tmp.empty()) {
      tmp.front().pose = traj_points_with_fixed_point.front().pose;
    }
    return tmp;
  }();

  // 4. (원본에서는 pad/updateConstraint/calcSmoothedTrajectory 등을 수행)
  //    여기서는 OSQP 없는 코어이므로 resampled 결과를 그대로 사용한다.

  prev_eb_traj_points_ptr_ =
    std::make_shared<std::vector<TrajectoryPoint>>(resampled_traj_points);

  if (time_keeper_ptr_) {
    time_keeper_ptr_->toc(__func__, "      ");
  }
  return resampled_traj_points.empty() ? get_prev_eb_traj_points() : resampled_traj_points;
}

}  // namespace eb::core
