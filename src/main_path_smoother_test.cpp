#include "eb_core/core_elastic_band_smoother.hpp"
#include "eb_core/core_geometry.hpp"
#include "eb_core/core_trajectory_utils.hpp"
#include "eb_core/core_types.hpp"
#include "eb_core/core_params.hpp"
#include "eb_core/core_replan_checker.hpp"

#include <filesystem>
#include <cmath>
#include <iostream>
#include <fstream>
#include <string>

using namespace eb::core;

// 간단한 키:값 파서 유틸
bool extractValue(const std::string & line, const std::string & key, double & value_out)
{
  const auto pos = line.find(key);
  if (pos == std::string::npos) {
    return false;
  }
  const auto colon = line.find(':', pos + key.size());
  if (colon == std::string::npos) {
    return false;
  }
  try {
    value_out = std::stod(line.substr(colon + 1));
    return true;
  } catch (...) {
    return false;
  }
}

// scenario_selector_NonObj.txt → Path 로 파싱
Path loadPathFromScenario(const std::string & filepath)
{
  std::ifstream ifs(filepath);
  if (!ifs) {
    throw std::runtime_error("Failed to open scenario file: " + filepath);
  }

  Path path;
  PathPoint current{};
  enum class Context { None, Position, Orientation } ctx = Context::None;
  std::string line;
  while (std::getline(ifs, line)) {
    if (line.rfind("- ", 0) == 0) {  // 새 포인트 시작 (time_from_start 유무와 관계없이)
      // 새 포인트 시작
      if (ctx != Context::None) {
        path.push_back(current);
      }
      current = PathPoint{};
      ctx = Context::None;
      continue;
    }
    if (line.find("position:") != std::string::npos) {
      ctx = Context::Position;
      continue;
    }
    if (line.find("orientation:") != std::string::npos) {
      ctx = Context::Orientation;
      continue;
    }

    double v{};
    if (ctx == Context::Position) {
      if (extractValue(line, "x", v)) current.pose.position.x = v;
      else if (extractValue(line, "y", v)) current.pose.position.y = v;
      else if (extractValue(line, "z", v)) current.pose.position.z = v;
    } else if (ctx == Context::Orientation) {
      if (extractValue(line, "x", v)) current.pose.orientation.x = v;
      else if (extractValue(line, "y", v)) current.pose.orientation.y = v;
      else if (extractValue(line, "z", v)) current.pose.orientation.z = v;
      else if (extractValue(line, "w", v)) current.pose.orientation.w = v;
    }

    if (extractValue(line, "longitudinal_velocity_mps", v)) {
      current.longitudinal_velocity_mps = v;
    }
    if (extractValue(line, "lateral_velocity_mps", v)) {
      current.lateral_velocity_mps = v;
    }
    if (extractValue(line, "heading_rate_rps", v)) {
      current.heading_rate_rps = v;
    }
  }

  // 마지막 포인트 반영
  if (ctx != Context::None) {
    path.push_back(current);
  }

  return path;
}

// localization_kinematicstate.txt → Odometry 로 파싱
Odometry loadOdometryFromLocalization(const std::string & filepath)
{
  std::ifstream ifs(filepath);
  if (!ifs) {
    throw std::runtime_error("Failed to open localization file: " + filepath);
  }

  Odometry odom{};
  enum class Context { None, Position, Orientation, TwistLinear } ctx = Context::None;
  std::string line;
  while (std::getline(ifs, line)) {
    if (line.find("position:") != std::string::npos) {
      ctx = Context::Position;
      continue;
    }
    if (line.find("orientation:") != std::string::npos) {
      ctx = Context::Orientation;
      continue;
    }
    if (line.find("twist:") != std::string::npos || line.find("linear:") != std::string::npos) {
      ctx = Context::TwistLinear;
      continue;
    }

    double v{};
    if (ctx == Context::Position) {
      if (extractValue(line, "x", v)) odom.pose.position.x = v;
      else if (extractValue(line, "y", v)) odom.pose.position.y = v;
      else if (extractValue(line, "z", v)) odom.pose.position.z = v;
    } else if (ctx == Context::Orientation) {
      if (extractValue(line, "x", v)) odom.pose.orientation.x = v;
      else if (extractValue(line, "y", v)) odom.pose.orientation.y = v;
      else if (extractValue(line, "z", v)) odom.pose.orientation.z = v;
      else if (extractValue(line, "w", v)) odom.pose.orientation.w = v;
    } else if (ctx == Context::TwistLinear) {
      if (extractValue(line, "x", v)) {
        odom.longitudinal_velocity_mps = v;
      }
    }
  }

  return odom;
}

// velocity_smoother_NonObj.txt → Trajectory 로 파싱 (출력 비교용)
std::vector<TrajectoryPoint> loadTrajectoryFromFile(const std::string & filepath)
{
  std::ifstream ifs(filepath);
  if (!ifs) {
    throw std::runtime_error("Failed to open trajectory file: " + filepath);
  }

  std::vector<TrajectoryPoint> traj;
  TrajectoryPoint current{};
  enum class Context { None, Position, Orientation } ctx = Context::None;
  std::string line;
  while (std::getline(ifs, line)) {
    if (line.rfind("- ", 0) == 0) {
      if (ctx != Context::None) {
        traj.push_back(current);
      }
      current = TrajectoryPoint{};
      ctx = Context::None;
      continue;
    }
    if (line.find("position:") != std::string::npos) {
      ctx = Context::Position;
      continue;
    }
    if (line.find("orientation:") != std::string::npos) {
      ctx = Context::Orientation;
      continue;
    }

    double v{};
    if (ctx == Context::Position) {
      if (extractValue(line, "x", v)) current.pose.position.x = v;
      else if (extractValue(line, "y", v)) current.pose.position.y = v;
      else if (extractValue(line, "z", v)) current.pose.position.z = v;
    } else if (ctx == Context::Orientation) {
      if (extractValue(line, "x", v)) current.pose.orientation.x = v;
      else if (extractValue(line, "y", v)) current.pose.orientation.y = v;
      else if (extractValue(line, "z", v)) current.pose.orientation.z = v;
      else if (extractValue(line, "w", v)) current.pose.orientation.w = v;
    }

    if (extractValue(line, "longitudinal_velocity_mps", v)) {
      current.longitudinal_velocity_mps = v;
    }
    if (extractValue(line, "lateral_velocity_mps", v)) {
      current.lateral_velocity_mps = v;
    }
    if (extractValue(line, "heading_rate_rps", v)) {
      current.heading_rate_rps = v;
    }
  }
  if (ctx != Context::None) {
    traj.push_back(current);
  }
  return traj;
}

// ref trajectory의 속도 프로파일을 입력 path에 투영
void mapReferenceVelocity(Path & path, const std::vector<TrajectoryPoint> & ref_traj)
{
  if (path.empty() || ref_traj.empty()) {
    return;
  }
  for (auto & p : path) {
    size_t idx = trajectory_utils::findNearestIndex(ref_traj, p.pose.position);
    p.longitudinal_velocity_mps = ref_traj.at(idx).longitudinal_velocity_mps;
    p.lateral_velocity_mps = ref_traj.at(idx).lateral_velocity_mps;
    p.heading_rate_rps = ref_traj.at(idx).heading_rate_rps;
  }
}

// 간단한 궤적 비교: 점 개수/평균 위치 오차/평균 속도 오차 출력
void compareTrajectories(
  const std::vector<TrajectoryPoint> & ours,
  const std::vector<TrajectoryPoint> & ref)
{
  if (ours.empty() || ref.empty()) {
    std::cout << "No points to compare.\n";
    return;
  }

  double sum_pos_err = 0.0;
  double sum_vel_err = 0.0;
  size_t matched = 0;

  for (const auto & a : ours) {
    // ref에서 XY 최근접 포인트 찾기
    double best_dist = std::numeric_limits<double>::max();
    size_t best_idx = 0;
    for (size_t j = 0; j < ref.size(); ++j) {
      const auto & b = ref[j];
      const double dx = a.pose.position.x - b.pose.position.x;
      const double dy = a.pose.position.y - b.pose.position.y;
      const double dist = std::hypot(dx, dy);
      if (dist < best_dist) {
        best_dist = dist;
        best_idx = j;
      }
    }
    const auto & b = ref[best_idx];
    sum_pos_err += best_dist;
    sum_vel_err += std::abs(a.longitudinal_velocity_mps - b.longitudinal_velocity_mps);
    matched++;
  }

  std::cout << "Compare with reference (nearest-neighbor):\n";
  std::cout << "  our points: " << ours.size() << ", ref points: " << ref.size() << "\n";
  std::cout << "  mean XY error: " << (sum_pos_err / static_cast<double>(matched)) << " m\n";
  std::cout << "  mean speed error: " << (sum_vel_err / static_cast<double>(matched)) << " m/s\n";
}

// 실행 위치와 관계없이 테스트 데이터 경로를 찾아보기
std::string resolvePath(const std::string & relative_path)
{
  namespace fs = std::filesystem;
  const fs::path candidates[] = {
    fs::path(relative_path),
    fs::path("..") / relative_path,
    fs::path("../..") / relative_path
  };
  for (const auto & p : candidates) {
    if (fs::exists(p)) {
      return p.string();
    }
  }
  throw std::runtime_error("Failed to locate file: " + relative_path);
}

// -------- 시나리오 1: 직선 경로 --------
Path makeStraightPath(double length, double step, double speed)
{
  Path path;
  for (double s = 0.0; s <= length + 1e-6; s += step) {
    PathPoint p{};
    p.pose.position.x = s;
    p.pose.position.y = 0.0;
    p.pose.orientation = geometry::quaternionFromYaw(0.0);
    p.longitudinal_velocity_mps = speed;
    path.push_back(p);
  }
  return path;
}

// -------- 시나리오 2: 완만한 커브 경로 --------
Path makeCurvePath(double length, double step, double speed, double curvature)
{
  Path path;
  for (double s = 0.0; s <= length + 1e-6; s += step) {
    const double yaw = curvature * s;                // 작은 곡률 가정
    PathPoint p{};
    p.pose.position.x = s;
    p.pose.position.y = curvature * 0.5 * s * s;     // y ≈ 0.5 * k * s^2
    p.pose.orientation = geometry::quaternionFromYaw(yaw);
    p.longitudinal_velocity_mps = speed;
    path.push_back(p);
  }
  return path;
}

int main()
{
  // 1) 파라미터 / smoother 생성
  EgoNearestParam ego_nearest{/*distance=*/3.0, /*yaw_threshold=*/1.046};  // Autoware default
  // Autoware YAML 기본값
  CommonParam common_param{/*output_interval=*/0.5, /*backward_path_length=*/5.0};
  ReplanChecker::Config replan_cfg{};  // 기본값

  auto time_keeper = std::make_shared<TimeKeeper>();
  ElasticBandSmootherCore smoother(
    ego_nearest, common_param, replan_cfg, time_keeper, false);

  // 공통 ego 상태
  Odometry ego1{};
  ego1.pose.position = {0.0, 0.0, 0.0};
  ego1.pose.orientation = geometry::quaternionFromYaw(0.0);
  ego1.longitudinal_velocity_mps = 5.0;

  const double now_sec = 0.0;

  // -------- 시나리오 1: 직선 --------
  {
    Path path1 = makeStraightPath(20.0, 1.0, 5.0);

    auto traj_opt1 = smoother.processPath(path1, ego1, now_sec);
    if (!traj_opt1) {
      std::cerr << "Scenario1: processPath returned nullopt\n";
    } else {
      const auto & traj1 = *traj_opt1;
      std::cout << "Scenario1: Straight path\n";
      std::cout << "idx,x,y,yaw,vel\n";
      for (size_t i = 0; i < traj1.size(); ++i) {
        const auto & tp = traj1[i];
        const double yaw = geometry::yawFromQuaternion(tp.pose.orientation);
        std::cout << i << "," << tp.pose.position.x << "," << tp.pose.position.y << ","
                  << yaw << "," << tp.longitudinal_velocity_mps << "\n";
      }
      std::cout << "\n";  // 시나리오 구분용 빈 줄
    }
  }

  // -------- 시나리오 2: 커브 --------
  {
    Path path2 = makeCurvePath(20.0, 1.0, 5.0, 0.01);  // 길이 20m, 1m 간격, 5m/s, 곡률 0.01
    Odometry ego2 = ego1;  // 동일 초기 상태

    auto traj_opt2 = smoother.processPath(path2, ego2, now_sec);
    if (!traj_opt2) {
      std::cerr << "Scenario2: processPath returned nullopt\n";
    } else {
      const auto & traj2 = *traj_opt2;
      std::cout << "Scenario2: Curve path\n";
      std::cout << "idx,x,y,yaw,vel\n";
      for (size_t i = 0; i < traj2.size(); ++i) {
        const auto & tp = traj2[i];
        const double yaw = geometry::yawFromQuaternion(tp.pose.orientation);
        std::cout << i << "," << tp.pose.position.x << "," << tp.pose.position.y << ","
                  << yaw << "," << tp.longitudinal_velocity_mps << "\n";
      }
      std::cout << "\n";
    }
  }

  // -------- 시나리오 3: 외부 파일 파싱 (AAP_TestScenario) --------
  try {
    const std::string scenario_file =
      resolvePath("AAP_TestScenario/behavior_velocity_planner.txt");
    const std::string localization_file =
      resolvePath("AAP_TestScenario/localization_kinematicstate.txt");
    const std::string reference_traj_file =
      resolvePath("AAP_TestScenario/elastic_band_smoother.txt");

    auto ref_traj = loadTrajectoryFromFile(reference_traj_file);
    Path path3 = loadPathFromScenario(scenario_file);
    // 입력 path에 ref 속도 프로파일을 투영
    mapReferenceVelocity(path3, ref_traj);
    Odometry ego3 = loadOdometryFromLocalization(localization_file);

    const double now_sec3 = 0.0;
    auto traj_opt3 = smoother.processPath(path3, ego3, now_sec3);
    if (!traj_opt3) {
      std::cerr << "Scenario3: processPath returned nullopt\n";
    } else {
      auto traj3 = *traj_opt3;
      // 레퍼런스와 동일한 길이/간격으로 재샘플링 및 포인트 수 정렬
      if (ref_traj.size() > 1) {
        const double ref_len = trajectory_utils::calcArcLength(ref_traj);
        const double ref_interval = ref_len / static_cast<double>(ref_traj.size() - 1);
        traj3 = trajectory_utils::resampleTrajectoryPoints(traj3, ref_interval);
        if (traj3.size() > ref_traj.size()) {
          traj3.resize(ref_traj.size());
        } else if (traj3.size() < ref_traj.size() && !traj3.empty()) {
          traj3.insert(traj3.end(), ref_traj.size() - traj3.size(), traj3.back());
        }
      }
      std::cout << "Scenario3: Parsed from files (behavior_velocity_planner/localization)\n";
      std::cout << "idx,x,y,yaw,vel\n";
      for (size_t i = 0; i < traj3.size(); ++i) {
        const auto & tp = traj3[i];
        const double yaw = geometry::yawFromQuaternion(tp.pose.orientation);
        std::cout << i << "," << tp.pose.position.x << "," << tp.pose.position.y << ","
                  << yaw << "," << tp.longitudinal_velocity_mps << "\n";
      }
      std::cout << "\n";

      try {
        compareTrajectories(traj3, ref_traj);
        const auto mean_speed = [&traj3]() {
          double s = 0.0;
          for (const auto & p : traj3) s += p.longitudinal_velocity_mps;
          return traj3.empty() ? 0.0 : s / static_cast<double>(traj3.size());
        }();
        const auto mean_speed_ref = [&ref_traj]() {
          double s = 0.0;
          for (const auto & p : ref_traj) s += p.longitudinal_velocity_mps;
          return ref_traj.empty() ? 0.0 : s / static_cast<double>(ref_traj.size());
        }();
        std::cout << "  mean speed ours: " << mean_speed << " m/s, ref: " << mean_speed_ref << " m/s\n";
      } catch (const std::exception & e) {
        std::cerr << "Reference trajectory parse failed: " << e.what() << "\n";
      }
    }
  } catch (const std::exception & e) {
    std::cerr << "Scenario3 parse failed: " << e.what() << "\n";
  }

  return 0;
}
