#pragma once
// path_smoother_core/include/eb_core/core_elastic_band.hpp

#include "eb_core/core_params.hpp"
#include "eb_core/core_time_keeper.hpp"
#include "eb_core/core_types.hpp"

#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace eb::core
{

// TODO: parameter 타입 정의를 실제 설정 소스와 맞게 보완 필요
struct Parameter
{
  std::string name;
  double value{};
};

class EBPathSmoother
{
public:
  EBPathSmoother(
    const bool enable_debug_info, const EgoNearestParam ego_nearest_param,
    const CommonParam & common_param, const std::shared_ptr<TimeKeeper> time_keeper_ptr);

  std::vector<TrajectoryPoint> smoothTrajectory(
    const std::vector<TrajectoryPoint> & traj_points, const Pose & ego_pose);

  void initialize(const bool enable_debug_info, const CommonParam & common_param);
  void resetPreviousData();
  void onParam(const std::vector<Parameter> & parameters);

private:
  struct EBParam
  {
    struct QPParam
    {
      int max_iteration{};
      double eps_abs{};
      double eps_rel{};
    };

    EBParam() = default;

    // TODO: 파라미터 초기화 로직 포팅 필요
    explicit EBParam(void * /*unused*/){};

    void onParam(const std::vector<Parameter> & parameters);

    // option
    bool enable_warm_start{};
    bool enable_optimization_validation{};

    // common
    double delta_arc_length{};
    int num_points{};

    // clearance
    int num_joint_points{};
    double clearance_for_fix{};
    double clearance_for_joint{};
    double clearance_for_smooth{};

    // weight
    double smooth_weight{};
    double lat_error_weight{};

    // qp
    QPParam qp_param;

    // validation
    double max_validation_error{};
  };

  // arguments
  bool enable_debug_info_{false};
  EgoNearestParam ego_nearest_param_;
  CommonParam common_param_;
  EBParam eb_param_;
  mutable std::shared_ptr<TimeKeeper> time_keeper_ptr_;

  std::shared_ptr<std::vector<TrajectoryPoint>> prev_eb_traj_points_ptr_{nullptr};
};

}  // namespace eb::core
