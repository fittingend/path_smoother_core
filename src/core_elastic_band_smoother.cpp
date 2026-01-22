#include "eb_core/core_elastic_band_smoother.hpp"

#include "eb_core/core_elastic_band.hpp"
#include "eb_core/core_geometry.hpp"
#include "eb_core/core_trajectory_utils.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace
{
template <class T>
std::vector<T> concatVectors(const std::vector<T> & prev_vector, const std::vector<T> & next_vector)
{
  std::vector<T> concatenated_vector;
  concatenated_vector.insert(concatenated_vector.end(), prev_vector.begin(), prev_vector.end());
  concatenated_vector.insert(concatenated_vector.end(), next_vector.begin(), next_vector.end());
  return concatenated_vector;
}

void setZeroVelocityAfterStopPoint(std::vector<eb::core::TrajectoryPoint> & traj_points)
{
  const auto opt_zero_vel_idx = eb::core::trajectory_utils::searchZeroVelocityIndex(traj_points);
  if (opt_zero_vel_idx) {
    for (size_t i = opt_zero_vel_idx.value(); i < traj_points.size(); ++i) {
      traj_points.at(i).longitudinal_velocity_mps = 0.0;
    }
  }
}

bool hasZeroVelocity(const eb::core::TrajectoryPoint & traj_point)
{
  constexpr double zero_vel = 0.0001;
  return std::abs(traj_point.longitudinal_velocity_mps) < zero_vel;
}

template <typename T>
T cropForwardPoints(
  const T & points, const eb::core::Point & target_pos, const size_t target_seg_idx,
  const double forward_length)
{
  if (points.empty()) {
    return T{};
  }

  double sum_length =
    -eb::core::trajectory_utils::calcLongitudinalOffsetToSegment(points, target_seg_idx, target_pos);
  for (size_t i = target_seg_idx + 1; i < points.size(); ++i) {
    sum_length += eb::core::geometry::calcDistance2d(points.at(i), points.at(i - 1));
    if (forward_length < sum_length) {
      const size_t end_idx = i;
      return T{points.begin(), points.begin() + static_cast<std::ptrdiff_t>(end_idx)};
    }
  }

  return points;
}
}  // namespace

namespace eb::core
{

bool ElasticBandSmootherCore::DrivingDirectionChecker::isDrivingForward(
  const std::vector<PathPoint> & path_points)
{
  if (path_points.size() < 2) {
    return is_driving_forward_;
  }
  is_driving_forward_ = geometry::isDrivingForward(path_points.front(), path_points.at(1));
  return is_driving_forward_;
}

ElasticBandSmootherCore::ElasticBandSmootherCore(
  const EgoNearestParam & ego_nearest_param, const CommonParam & common_param,
  const ReplanChecker::Config & replan_checker_config,
  const std::shared_ptr<TimeKeeper> & time_keeper_ptr, const bool enable_debug_info)
: driving_direction_checker_(),
  time_keeper_ptr_(time_keeper_ptr),
  enable_debug_info_(enable_debug_info),
  eb_path_smoother_ptr_(nullptr),
  replan_checker_ptr_(nullptr),
  common_param_(common_param),
  ego_nearest_param_(ego_nearest_param),
  replan_checker_config_(replan_checker_config)
{
  // Autoware YAML 기본값 보정
  if (common_param_.output_delta_arc_length <= 0.0) {
    common_param_.output_delta_arc_length = 0.5;
  }
  if (common_param_.output_backward_traj_length <= 0.0) {
    // backward 길이: 기본 3.0m로 조정
    common_param_.output_backward_traj_length = 3.0;
  }

  // ReplanChecker config를 Autoware YAML 값으로 초기화
  replan_checker_config_.enable = true;
  replan_checker_config_.max_path_shape_around_ego_lat_dist = 2.0;
  replan_checker_config_.max_path_shape_forward_lon_dist = 100.0;
  replan_checker_config_.max_path_shape_forward_lat_dist = 0.2;
  replan_checker_config_.max_ego_moving_dist = 5.0;
  replan_checker_config_.max_goal_moving_dist = 15.0;
  replan_checker_config_.max_delta_time_sec = 0.0;

  eb_path_smoother_ptr_ = std::make_shared<EBPathSmoother>(
    enable_debug_info_, ego_nearest_param_, common_param_, time_keeper_ptr_);
  replan_checker_ptr_ = std::make_shared<ReplanChecker>(ego_nearest_param_, replan_checker_config_);

  initializePlanning();
}

void ElasticBandSmootherCore::onParam(const std::vector<Parameter> & parameters)
{
  // TODO: replan_checker_config_ 파라미터 적용 로직 필요
  eb_path_smoother_ptr_->onParam(parameters);

  initializePlanning();
}

void ElasticBandSmootherCore::initializePlanning()
{
  if (eb_path_smoother_ptr_) {
    eb_path_smoother_ptr_->initialize(false, common_param_);
  }
  resetPreviousData();
}

void ElasticBandSmootherCore::resetPreviousData()
{
  if (eb_path_smoother_ptr_) {
    eb_path_smoother_ptr_->resetPreviousData();
  }
  prev_optimized_traj_points_ptr_ = nullptr;
}

std::optional<std::vector<TrajectoryPoint>> ElasticBandSmootherCore::processPath(
  const Path & path, const Odometry & ego_state, double current_time_sec)
{
  if (time_keeper_ptr_) {
    time_keeper_ptr_->init();
    time_keeper_ptr_->tic(__func__);
  }

  if (!isDataReady(path, ego_state)) {
    return std::nullopt;
  }

  const auto is_driving_forward = driving_direction_checker_.isDrivingForward(path);
  if (!is_driving_forward) {
    // TODO: logging backward path unsupported
    const auto traj_points = trajectory_utils::convertToTrajectoryPoints(path);
    return traj_points;
  }

  // 속도 스케일/클램프 없이 입력 프로파일 그대로 사용
  Path clamped_path = path;
  for (auto & p : clamped_path) {
    // 그대로 유지
  }

  const auto input_traj_points = trajectory_utils::convertToTrajectoryPoints(clamped_path);

  PlannerData planner_data(input_traj_points, ego_state.pose, ego_state.longitudinal_velocity_mps);
  // 입력 길이와 이전 EB 길이가 크게 다르면 warm start를 리셋 (원본 ReplanChecker와 유사한 안전장치)
  if (prev_optimized_traj_points_ptr_) {
    const double len_in = trajectory_utils::calcArcLength(input_traj_points);
    const double len_prev = trajectory_utils::calcArcLength(*prev_optimized_traj_points_ptr_);
    if (std::abs(len_in - len_prev) > 10.0) {
      resetPreviousData();
    }
  }

  const bool is_replan_required = [&]() {
    if (replan_checker_ptr_->isResetRequired(planner_data)) {
      resetPreviousData();
      return true;
    }
    return !prev_optimized_traj_points_ptr_ ||
           replan_checker_ptr_->isReplanRequired(planner_data, current_time_sec);
  }();
  replan_checker_ptr_->updateData(planner_data, is_replan_required, current_time_sec);

  if (time_keeper_ptr_) {
    time_keeper_ptr_->tic("smooth");
  }
  auto smoothed_traj_points = is_replan_required ? eb_path_smoother_ptr_->smoothTrajectory(
                                                     input_traj_points, ego_state.pose)
                                                 : *prev_optimized_traj_points_ptr_;
  if (time_keeper_ptr_) {
    time_keeper_ptr_->toc("smooth", "    ");
  }

  prev_optimized_traj_points_ptr_ =
    std::make_shared<std::vector<TrajectoryPoint>>(smoothed_traj_points);

  applyInputVelocity(smoothed_traj_points, input_traj_points, ego_state.pose);

  auto full_traj_points = extendTrajectory(input_traj_points, smoothed_traj_points);

  setZeroVelocityAfterStopPoint(full_traj_points);

  // 최종 출력도 ego 기준 윈도우로 제한 (ref와 동일한 길이 패턴: 뒤 5m, 앞 약 110m)
  constexpr double kForwardOutputLengthM = 105.0;
  full_traj_points = trajectory_utils::cropTrajectoryAroundEgoByLength(
    full_traj_points, ego_state.pose, common_param_.output_backward_traj_length,
    kForwardOutputLengthM);

  if (time_keeper_ptr_) {
    time_keeper_ptr_->toc(__func__, "");
    *time_keeper_ptr_ << "========================================";
    time_keeper_ptr_->endLine();
  }

  return full_traj_points;
}

bool ElasticBandSmootherCore::isDataReady(const Path & path, const Odometry & ego_state) const
{
  (void)ego_state;

  if (path.size() < 2) {
    return false;
  }

  return true;
}

void ElasticBandSmootherCore::applyInputVelocity(
  std::vector<TrajectoryPoint> & output_traj_points,
  const std::vector<TrajectoryPoint> & input_traj_points, const Pose & ego_pose) const
{
  if (time_keeper_ptr_) {
    time_keeper_ptr_->tic(__func__);
  }

  const double output_traj_length = trajectory_utils::calcArcLength(output_traj_points);
  constexpr double margin_traj_length = 50.0;  // 넉넉히 앞쪽까지 고려해 정지점 누락 방지
  const auto forward_cropped_input_traj_points = [&]() {
    const size_t ego_seg_idx =
      trajectory_utils::findEgoSegmentIndex(input_traj_points, ego_pose, ego_nearest_param_);
    return cropForwardPoints(
      input_traj_points, ego_pose.position, ego_seg_idx, output_traj_length + margin_traj_length);
  }();

  size_t input_traj_start_idx = 0;
  for (size_t i = 0; i < output_traj_points.size(); i++) {
    const auto cropped_input_traj_points = std::vector<TrajectoryPoint>{
      forward_cropped_input_traj_points.begin() + static_cast<std::ptrdiff_t>(input_traj_start_idx),
      forward_cropped_input_traj_points.end()};

    const size_t nearest_seg_idx = trajectory_utils::findEgoSegmentIndex(
      cropped_input_traj_points, output_traj_points.at(i).pose, ego_nearest_param_);
    input_traj_start_idx = nearest_seg_idx;

    const double velocity = cropped_input_traj_points.at(nearest_seg_idx).longitudinal_velocity_mps;
    output_traj_points.at(i).longitudinal_velocity_mps = velocity;
  }

  // stop point 삽입: cropped 범위 내에서 우선 검색, 없으면 전체 입력에서 검색
  auto insert_stop_if_found = [&](const std::vector<TrajectoryPoint> & src_points) {
    const auto stop_idx = trajectory_utils::searchZeroVelocityIndex(src_points);
    if (stop_idx) {
      const auto & input_stop_pose = src_points.at(stop_idx.value()).pose;
      const auto stop_seg_idx = trajectory_utils::findEgoSegmentIndex(
        output_traj_points, input_stop_pose, ego_nearest_param_);
      trajectory_utils::insertStopPoint(output_traj_points, input_stop_pose, stop_seg_idx);
      return true;
    }
    return false;
  };
  if (!insert_stop_if_found(forward_cropped_input_traj_points)) {
    insert_stop_if_found(input_traj_points);
  }

  if (time_keeper_ptr_) {
    time_keeper_ptr_->toc(__func__, "    ");
  }
}

std::vector<TrajectoryPoint> ElasticBandSmootherCore::extendTrajectory(
  const std::vector<TrajectoryPoint> & traj_points,
  const std::vector<TrajectoryPoint> & optimized_traj_points) const
{
  if (time_keeper_ptr_) {
    time_keeper_ptr_->tic(__func__);
  }

  if (optimized_traj_points.empty()) {
    return optimized_traj_points;
  }

  const auto & joint_start_pose = optimized_traj_points.back().pose;

  const size_t joint_start_traj_seg_idx =
    trajectory_utils::findEgoSegmentIndex(traj_points, joint_start_pose, ego_nearest_param_);

  constexpr double joint_traj_max_length_for_smoothing = 15.0;
  constexpr double joint_traj_min_length_for_smoothing = 5.0;
  const auto joint_end_traj_point_idx = trajectory_utils::getPointIndexAfter(
    traj_points, joint_start_pose.position, joint_start_traj_seg_idx,
    joint_traj_max_length_for_smoothing, joint_traj_min_length_for_smoothing);
  if (!joint_end_traj_point_idx) {
    auto resampled = trajectory_utils::resampleTrajectoryPoints(
      optimized_traj_points, common_param_.output_delta_arc_length);
    if (time_keeper_ptr_) {
      time_keeper_ptr_->toc(__func__, "  ");
    }
    return resampled;
  }

  const auto full_traj_points = [&]() {
    auto extended_traj_points = std::vector<TrajectoryPoint>{
      traj_points.begin() + static_cast<std::ptrdiff_t>(*joint_end_traj_point_idx),
      traj_points.end()};

    if (!extended_traj_points.empty() && !optimized_traj_points.empty()) {
      extended_traj_points.front().longitudinal_velocity_mps =
        optimized_traj_points.back().longitudinal_velocity_mps;
    }
    return concatVectors(optimized_traj_points, extended_traj_points);
  }();

  auto resampled_traj_points = trajectory_utils::resampleTrajectoryPoints(
    full_traj_points, common_param_.output_delta_arc_length);

  for (size_t i = joint_start_traj_seg_idx + 1; i <= *joint_end_traj_point_idx; ++i) {
    if (hasZeroVelocity(traj_points.at(i))) {
      if (i != 0 && !hasZeroVelocity(traj_points.at(i - 1))) {
        const auto & input_stop_pose = traj_points.at(i).pose;
        const size_t stop_seg_idx = trajectory_utils::findEgoSegmentIndex(
          resampled_traj_points, input_stop_pose, ego_nearest_param_);
        trajectory_utils::insertStopPoint(resampled_traj_points, input_stop_pose, stop_seg_idx);
      }
    }
  }

  if (time_keeper_ptr_) {
    time_keeper_ptr_->toc(__func__, "  ");
  }
  return resampled_traj_points;
}

}  // namespace eb::core
