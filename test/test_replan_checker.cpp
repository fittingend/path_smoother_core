// test/test_replan_checker.cpp

#include "eb_core/core_replan_checker.hpp"

#include <iostream>

using namespace eb::core;

int main()
{
  // 1) 가짜 trajectory 생성 (직선 0m ~ 50m)
  std::vector<TrajectoryPoint> traj;
  for (int i = 0; i <= 50; i += 5) {
    TrajectoryPoint tp;
    tp.pose.position.x = static_cast<double>(i);
    tp.pose.position.y = 0.0;
    tp.pose.position.z = 0.0;
    tp.longitudinal_velocity_mps = 5.0;
    traj.push_back(tp);
  }

  // 2) PlannerData 구성
  PlannerData data;
  data.traj_points = traj;
  data.ego_pose.position.x = 0.0;
  data.ego_pose.position.y = 0.0;
  data.ego_pose.position.z = 0.0;
  data.ego_vel = 0.0;

  // 3) ReplanChecker 설정
  EgoNearestParam ego_param;
  ego_param.dist_threshold = 5.0;
  ego_param.yaw_threshold  = 1.0;  // rad

  ReplanChecker::Config cfg;
  cfg.enable                         = true;
  cfg.max_path_shape_around_ego_lat_dist = 0.5;
  cfg.max_path_shape_forward_lat_dist    = 0.5;
  cfg.max_path_shape_forward_lon_dist    = 30.0;
  cfg.max_ego_moving_dist                = 5.0;
  cfg.max_goal_moving_dist               = 2.0;
  cfg.max_delta_time_sec                 = 2.0;

  ReplanChecker checker(ego_param, cfg);

  // 4) 초기 상태에서 reset / replan 여부 확인
  const double t0 = 0.0;

  bool reset_required  = checker.isResetRequired(data);
  bool replan_required = checker.isReplanRequired(data, t0);

  std::cout << "reset_required  = " << std::boolalpha << reset_required  << std::endl;
  std::cout << "replan_required = " << std::boolalpha << replan_required << std::endl;

  // 5) 데이터 업데이트
  checker.updateData(data, replan_required, t0);

  // 6) 시간이 많이 지난 상황으로 다시 호출
  const double t1 = 10.0;  // 10초 후라고 가정
  replan_required = checker.isReplanRequired(data, t1);
  std::cout << "replan_required (after 10s) = "
            << std::boolalpha << replan_required << std::endl;

  return 0;
}
