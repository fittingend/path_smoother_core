#include "eb_core/core_elastic_band_smoother.hpp"
#include "eb_core/core_geometry.hpp"
#include "eb_core/core_params.hpp"
#include "eb_core/core_time_keeper.hpp"
#include "eb_core/core_trajectory_utils.hpp"
#include "eb_core/core_types.hpp"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>  // stamp 처리 수정: 출력 precision 고정
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

using eb::core::CommonParam;
using eb::core::EgoNearestParam;
using eb::core::ElasticBandSmootherCore;
using eb::core::Odometry;
using eb::core::Path;
using eb::core::PathPoint;
using eb::core::Pose;
using eb::core::ReplanChecker;
namespace traj = eb::core::trajectory_utils;
namespace geom = eb::core::geometry;

// Autoware-like window 크기 (출처: Autoware path_smoother 기본값과 동일하게 설정)
struct WindowConfig
{
  double backward_length_m{5.0};   // CommonParam.output_backward_traj_length 기본값과 일치
  double forward_length_m{80.0};   // Autoware path_smoother forward 길이 기본값(약 80m)
};

struct Sample
{
  // traj별 대표 stamp (입력 CSV의 해당 traj 첫 포인트 stamp 사용)
  double traj_stamp{-1.0};
  int traj_id{0};
  Path path_points{};
  Odometry odom{};
  bool has_odom{false};
};

struct CliArgs
{
  std::string input_csv{"../Simulation_Data/Scenario2/scenario2_input.csv"};
  std::string output_csv{"../Simulation_Data/Scenario2/scenario2_core_output.csv"};
};

std::vector<std::string> splitCsvLine(const std::string & line)
{
  std::vector<std::string> tokens;
  std::stringstream ss(line);
  std::string item;
  while (std::getline(ss, item, ',')) {
    tokens.push_back(item);
  }
  return tokens;
}

std::optional<double> parseOptionalDouble(const std::string & s)
{
  if (s.empty()) {
    return std::nullopt;
  }
  try {
    return std::stod(s);
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

CliArgs parseCli(int argc, char ** argv)
{
  CliArgs args;
  for (int i = 1; i < argc; ++i) {
    const std::string key(argv[i]);
    if (key == "--input" && i + 1 < argc) {
      args.input_csv = argv[++i];
    } else if (key == "--output" && i + 1 < argc) {
      args.output_csv = argv[++i];
    } else {
      std::cerr << "Unknown or incomplete argument: " << key << "\n";
      std::cerr << "Usage: " << argv[0] << " [--input <csv>] [--output <csv>]\n";
      std::exit(1);
    }
  }
  return args;
}

std::vector<Sample> loadSamples(const std::string & csv_path)
{
  std::ifstream ifs(csv_path);
  if (!ifs) {
    throw std::runtime_error("Failed to open input CSV: " + csv_path);
  }

  std::string header_line;
  if (!std::getline(ifs, header_line)) {
    throw std::runtime_error("Input CSV is empty: " + csv_path);
  }
  const auto headers = splitCsvLine(header_line);
  const auto findIndex = [&headers](const std::string & name) -> size_t {
    for (size_t i = 0; i < headers.size(); ++i) {
      if (headers[i] == name) {
        return i;
      }
    }
    throw std::runtime_error("Missing column in CSV: " + name);
  };

  const size_t idx_stamp = findIndex("stamp");
  const size_t idx_traj = findIndex("traj_id");
  const size_t idx_pt = findIndex("point_index");
  const size_t idx_x = findIndex("x");
  const size_t idx_y = findIndex("y");
  const size_t idx_z = findIndex("z");
  const size_t idx_yaw = findIndex("yaw");
  const size_t idx_lon_vel = findIndex("longitudinal_velocity_mps");
  const size_t idx_lat_vel = findIndex("lateral_velocity_mps");
  const size_t idx_heading_rate = findIndex("heading_rate_rps");
  const std::optional<size_t> idx_ego_x =
    (std::find(headers.begin(), headers.end(), "ego_x") != headers.end())
    ? std::optional<size_t>(findIndex("ego_x"))
    : std::nullopt;
  const std::optional<size_t> idx_ego_y =
    (std::find(headers.begin(), headers.end(), "ego_y") != headers.end())
    ? std::optional<size_t>(findIndex("ego_y"))
    : std::nullopt;
  const std::optional<size_t> idx_ego_yaw =
    (std::find(headers.begin(), headers.end(), "ego_yaw") != headers.end())
    ? std::optional<size_t>(findIndex("ego_yaw"))
    : std::nullopt;
  const std::optional<size_t> idx_ego_speed =
    (std::find(headers.begin(), headers.end(), "ego_speed") != headers.end())
    ? std::optional<size_t>(findIndex("ego_speed"))
    : std::nullopt;

  std::map<int, Sample> samples_by_id;
  std::string line;
  while (std::getline(ifs, line)) {
    if (line.empty()) {
      continue;
    }
    const auto cols = splitCsvLine(line);
    if (cols.size() <= idx_heading_rate) {
      continue;
    }

    const double stamp = std::stod(cols.at(idx_stamp));
    const int traj_id = std::stoi(cols.at(idx_traj));
    const int point_idx = std::stoi(cols.at(idx_pt));
    (void)point_idx;

    PathPoint pt{};
    pt.pose.position.x = std::stod(cols.at(idx_x));
    pt.pose.position.y = std::stod(cols.at(idx_y));
    pt.pose.position.z = std::stod(cols.at(idx_z));
    const double yaw = std::stod(cols.at(idx_yaw));
    pt.pose.orientation = geom::quaternionFromYaw(yaw);
    pt.longitudinal_velocity_mps = std::stod(cols.at(idx_lon_vel));
    pt.lateral_velocity_mps = std::stod(cols.at(idx_lat_vel));
    pt.heading_rate_rps = std::stod(cols.at(idx_heading_rate));

    auto & sample = samples_by_id[traj_id];
    sample.traj_id = traj_id;
    // stamp 처리 변경: 해당 traj의 첫 포인트 stamp를 traj_stamp로 보존
    if (sample.traj_stamp < 0.0) {
      sample.traj_stamp = stamp;
    }
    sample.path_points.push_back(pt);

    if (!sample.has_odom && idx_ego_x && idx_ego_y && idx_ego_speed) {
      const auto ex = parseOptionalDouble(cols.at(*idx_ego_x));
      const auto ey = parseOptionalDouble(cols.at(*idx_ego_y));
      const auto eyaw = idx_ego_yaw ? parseOptionalDouble(cols.at(*idx_ego_yaw)) : std::optional<double>();
      const auto ev = parseOptionalDouble(cols.at(*idx_ego_speed));
      if (ex && ey && ev) {
        sample.odom.pose.position.x = *ex;
        sample.odom.pose.position.y = *ey;
        sample.odom.pose.orientation = geom::quaternionFromYaw(eyaw.value_or(0.0));
        sample.odom.longitudinal_velocity_mps = *ev;
        sample.has_odom = true;
      }
    }
  }

  std::vector<Sample> samples;
  samples.reserve(samples_by_id.size());
  for (auto & kv : samples_by_id) {
    samples.push_back(std::move(kv.second));
  }
  return samples;
}

void writeOutputHeader(std::ofstream & ofs)
{
  ofs << "stamp,traj_id,point_index,x,y,z,yaw,longitudinal_velocity_mps,"
         "lateral_velocity_mps,heading_rate_rps\n";
}

void appendOutput(
  std::ofstream & ofs, const Sample & sample, const eb::core::Trajectory & traj_points)
{
  for (size_t i = 0; i < traj_points.size(); ++i) {
    const auto & tp = traj_points.at(i);
    const double yaw = geom::yawFromQuaternion(tp.pose.orientation);
    ofs << sample.traj_stamp << "," << sample.traj_id << "," << i << ","
        << tp.pose.position.x << "," << tp.pose.position.y << "," << tp.pose.position.z << ","
        << yaw << "," << tp.longitudinal_velocity_mps << ","
        << tp.lateral_velocity_mps << "," << tp.heading_rate_rps << "\n";
  }
}

// ego 위치를 기준으로 입력 path 시작을 잘라내어 차량 진행에 따라 시작점이 이동하도록 보정
Path trimPathToEgo(const Path & in, const Odometry & ego)
{
  if (in.empty()) {
    return in;
  }
  Path out = in;
  try {
    const size_t nearest = traj::findNearestIndex(out, ego.pose.position);
    if (nearest > 0 && nearest < out.size()) {
      out.erase(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(nearest));
    }
  } catch (const std::exception &) {
    // 실패 시 원본 반환
  }
  return out;
}

int main(int argc, char ** argv)
{
  const auto args = parseCli(argc, argv);
  std::cout << "[run_scenario2_from_csv] input: " << args.input_csv
            << ", output: " << args.output_csv << "\n";

  std::vector<Sample> samples;
  try {
    samples = loadSamples(args.input_csv);
  } catch (const std::exception & e) {
    std::cerr << "Failed to load samples: " << e.what() << "\n";
    return 1;
  }
  if (samples.empty()) {
    std::cerr << "No samples loaded from CSV.\n";
    return 1;
  }

  EgoNearestParam ego_nearest{/*distance=*/3.0, /*yaw_threshold=*/1.046};
  CommonParam common_param{/*output_interval=*/0.5, /*backward_path_length=*/5.0};
  ReplanChecker::Config replan_cfg{};
  auto time_keeper = std::make_shared<eb::core::TimeKeeper>();
  ElasticBandSmootherCore smoother(
    ego_nearest, common_param, replan_cfg, time_keeper, false);
  smoother.initializePlanning();
  WindowConfig window_cfg{};
  window_cfg.backward_length_m = common_param.output_backward_traj_length;
  // forward length은 Autoware 기본(약 80m)을 사용 (별도 param 없으므로 상수 유지)

  std::ofstream ofs(args.output_csv);
  if (!ofs) {
    std::cerr << "Failed to open output CSV: " << args.output_csv << "\n";
    return 1;
  }
  // stamp 처리 수정: 소수 9자리로 고정 출력
  ofs << std::fixed << std::setprecision(9);
  writeOutputHeader(ofs);

  size_t success_count = 0;
  for (const auto & sample : samples) {
    // stamp 처리 수정: traj_stamp가 유효한지 확인
    if (sample.traj_stamp < 0.0) {
      std::cerr << "[WARN] traj_id " << sample.traj_id << " has invalid traj_stamp\n";
    }

    const Odometry odom = sample.has_odom ? sample.odom : Odometry{};
    // 차량 진행에 따라 path 시작점이 따라오도록 ego 근방까지 잘라서 전달
    const Path trimmed = sample.has_odom ? trimPathToEgo(sample.path_points, odom) : sample.path_points;

    const auto traj_opt = smoother.processPath(trimmed, odom, sample.traj_stamp);
    if (!traj_opt) {
      std::cerr << "[run_scenario2_from_csv] processPath failed for traj_id="
                << sample.traj_id << "\n";
      continue;
    }
    // /// trimming around ego (Autoware-like windowing)
    // odom이 없으면 0,0 pose로 덮어써지는 걸 방지하기 위해 트리밍을 건너뜀
    if (sample.has_odom) {
      const auto trimmed_out = traj::cropTrajectoryAroundEgoByLength(
        *traj_opt,
        odom.pose,
        window_cfg.backward_length_m,
        window_cfg.forward_length_m);
      appendOutput(ofs, sample, trimmed_out);
    } else {
      appendOutput(ofs, sample, *traj_opt);
    }
    success_count++;
  }

  std::cout << "[run_scenario2_from_csv] processed " << success_count
            << " / " << samples.size() << " trajectories.\n";
  return 0;
}
