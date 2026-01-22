#pragma once
// path_smoother_core/include/eb_core/core_elastic_band_smoother.hpp

#include "eb_core/core_elastic_band.hpp"
#include "eb_core/core_params.hpp"
#include "eb_core/core_replan_checker.hpp"
#include "eb_core/core_time_keeper.hpp"
#include "eb_core/core_types.hpp"

#include <memory>
#include <optional>
#include <vector>

namespace eb::core
{

class ElasticBandSmootherCore
{
public:
  ElasticBandSmootherCore(
    const EgoNearestParam & ego_nearest_param, const CommonParam & common_param,
    const ReplanChecker::Config & replan_checker_config,
    const std::shared_ptr<TimeKeeper> & time_keeper_ptr,
    const bool enable_debug_info = false);

  std::shared_ptr<EBPathSmoother> getElasticBandSmoother() const { return eb_path_smoother_ptr_; }

  // parameter update (ROS parameter 콜백 대체)
  void onParam(const std::vector<Parameter> & parameters);

  // reset / init
  void initializePlanning();
  void resetPreviousData();

  // main processing: original onPath 로직 대응
  std::optional<std::vector<TrajectoryPoint>> processPath(
    const Path & path, const Odometry & ego_state, double current_time_sec);

  // utilities exposed for adapter
  bool isDataReady(const Path & path, const Odometry & ego_state) const;
  void applyInputVelocity(
    std::vector<TrajectoryPoint> & output_traj_points,
    const std::vector<TrajectoryPoint> & input_traj_points, const Pose & ego_pose) const;
  std::vector<TrajectoryPoint> extendTrajectory(
    const std::vector<TrajectoryPoint> & traj_points,
    const std::vector<TrajectoryPoint> & optimized_traj_points) const;

private:
  class DrivingDirectionChecker
  {
  public:
    bool isDrivingForward(const std::vector<PathPoint> & path_points);

  private:
    bool is_driving_forward_{true};
  };
  DrivingDirectionChecker driving_direction_checker_{};

  // argument variables
  mutable std::shared_ptr<TimeKeeper> time_keeper_ptr_{nullptr};

  // flags for some functions
  bool enable_debug_info_{false};

  // algorithms
  std::shared_ptr<EBPathSmoother> eb_path_smoother_ptr_{nullptr};
  std::shared_ptr<ReplanChecker> replan_checker_ptr_{nullptr};

  // parameters
  CommonParam common_param_{};
  EgoNearestParam ego_nearest_param_{};
  ReplanChecker::Config replan_checker_config_{};

  // variables for previous information
  std::shared_ptr<std::vector<TrajectoryPoint>> prev_optimized_traj_points_ptr_{nullptr};
};

}  // namespace eb::core
