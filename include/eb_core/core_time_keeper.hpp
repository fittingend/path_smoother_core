#pragma once
// path_smoother_core/include/eb_core/core_time_keeper.hpp

#include <chrono>
#include <sstream>
#include <string>
#include <unordered_map>

namespace eb::core
{

// autoware::universe_utils::StopWatch 대체용 간단 StopWatch
class StopWatch
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  // 이름별로 tic 시각 저장
  void tic(const std::string & name)
  {
    start_times_[name] = Clock::now();
  }

  // tic~toc 사이 경과시간(ms) 리턴
  double toc(const std::string & name)
  {
    const auto it = start_times_.find(name);
    if (it == start_times_.end()) {
      return 0.0;
    }
    const auto elapsed = Clock::now() - it->second;
    return std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(elapsed).count();
  }

private:
  std::unordered_map<std::string, TimePoint> start_times_;
};

// autoware::path_smoother::TimeKeeper 대체
struct TimeKeeper
{
  void init()
  {
    accumulated_msg = "\n";
    accumulated_time = 0.0;
  }

  template <typename T>
  TimeKeeper & operator<<(const T & msg)
  {
    latest_stream << msg;
    return *this;
  }

  void endLine()
  {
    const auto msg = latest_stream.str();
    accumulated_msg += msg + "\n";
    latest_stream.str("");
    latest_stream.clear();
  }

  void tic(const std::string & func_name) { stop_watch_.tic(func_name); }

  void toc(const std::string & func_name, const std::string & white_spaces)
  {
    const double elapsed_time = stop_watch_.toc(func_name);
    *this << white_spaces << func_name << ":= " << elapsed_time << " [ms]";
    accumulated_time = elapsed_time;
    endLine();
  }

  std::string getLog() const { return accumulated_msg; }

  double getAccumulatedTime() const { return accumulated_time; }

  // 원본과 같은 이름/의미 유지
  std::string accumulated_msg = "\n";
  std::stringstream latest_stream;
  double accumulated_time{0.0};

  StopWatch stop_watch_;
};

}  // namespace eb::core
