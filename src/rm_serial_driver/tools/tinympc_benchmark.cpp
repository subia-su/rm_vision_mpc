#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

#include "rm_serial_driver/mpc_planner.hpp"

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kFrameDt = 0.02;
constexpr std::size_t kHorizon = 100;
constexpr std::size_t kFrames = 200;

struct Target
{
  double yaw;
  double pitch;
};

struct Scenario
{
  std::string name;
  std::function<Target(double)> target_at;
};

struct SolveSample
{
  double solve_us;
  rm_serial_driver::PlannedState command;
};

double wrapped(double angle) { return std::remainder(angle, 2.0 * kPi); }

std::vector<Scenario> make_scenarios()
{
  return {
    {
      "fixed",
      [](double) {
        return Target{0.0, -0.10};
      },
    },
    {
      "uniform_rotation",
      [](double time) {
        return Target{wrapped(0.40 * time), -0.10};
      },
    },
    {
      "sinusoidal",
      [](double time) {
        return Target{
          wrapped(0.25 * std::sin(2.0 * kPi * 0.40 * time)),
          -0.10 + 0.03 * std::sin(2.0 * kPi * 0.20 * time)};
      },
    },
    {
      "step_jump",
      [](double time) {
        return time < 1.0 ? Target{-0.30, -0.20} : Target{0.30, -0.05};
      },
    },
  };
}

double percentile95(std::vector<double> values)
{
  if (values.empty()) {
    throw std::runtime_error("cannot summarize an empty benchmark");
  }
  std::sort(values.begin(), values.end());
  const auto index =
    static_cast<std::size_t>(std::ceil(0.95 * static_cast<double>(values.size()))) - 1U;
  return values.at(std::min(index, values.size() - 1U));
}

void print_summary(const std::string & scenario, const std::vector<SolveSample> & samples)
{
  std::vector<double> solve_us;
  solve_us.reserve(samples.size());
  for (const auto & sample : samples) {
    solve_us.push_back(sample.solve_us);
  }
  const double mean_us = std::accumulate(solve_us.begin(), solve_us.end(), 0.0) / solve_us.size();
  const auto maximum = std::max_element(solve_us.begin(), solve_us.end());
  std::cout << std::left << std::setw(18) << scenario << " frames=" << samples.size()
            << " mean_us=" << std::fixed << std::setprecision(1) << mean_us
            << " p95_us=" << percentile95(solve_us) << " max_us=" << *maximum << '\n';
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string output_path = argc > 1 ? argv[1] : "tinympc_benchmark_results.csv";

  rm_serial_driver::MpcLimits limits;
  rm_serial_driver::MpcWeights weights;
  const auto scenarios = make_scenarios();

  std::ofstream output(output_path);
  if (!output) {
    std::cerr << "cannot open benchmark output: " << output_path << '\n';
    return 1;
  }
  output << "scenario,frame,sim_time_s,target_yaw_rad,target_pitch_rad,"
            "command_yaw_rad,command_pitch_rad,command_yaw_speed_rad_s,"
            "command_pitch_speed_rad_s,command_yaw_acc_rad_s2,"
            "command_pitch_acc_rad_s2,solve_us\n";
  output << std::setprecision(12);

  std::cout << std::setprecision(1) << std::fixed;
  for (const auto & scenario : scenarios) {
    const auto construction_start = std::chrono::steady_clock::now();
    rm_serial_driver::MpcPlanner planner(kHorizon, 0.01, limits, weights, 0.04);
    const auto construction_stop = std::chrono::steady_clock::now();
    const double construction_us =
      std::chrono::duration<double, std::micro>(construction_stop - construction_start).count();

    rm_serial_driver::MpcInitialState plant;
    std::vector<SolveSample> samples;
    samples.reserve(kFrames);

    for (std::size_t frame = 0; frame < kFrames; ++frame) {
      const double time = static_cast<double>(frame) * kFrameDt;
      const Target current_target = scenario.target_at(time);
      std::vector<rm_serial_driver::AimReference> reference;
      reference.reserve(kHorizon);
      for (std::size_t index = 0; index < kHorizon; ++index) {
        const double reference_time = time + static_cast<double>(index + 1U) * 0.01;
        const Target future_target = scenario.target_at(reference_time);
        reference.emplace_back(future_target.yaw, future_target.pitch);
      }

      const auto solve_start = std::chrono::steady_clock::now();
      const auto command = planner.solve(reference, plant);
      const auto solve_stop = std::chrono::steady_clock::now();
      const double solve_us =
        std::chrono::duration<double, std::micro>(solve_stop - solve_start).count();
      if (
        !std::isfinite(command.yaw) || !std::isfinite(command.pitch) ||
        !std::isfinite(command.yaw_speed) || !std::isfinite(command.pitch_speed) ||
        !std::isfinite(command.yaw_acc) || !std::isfinite(command.pitch_acc)) {
        throw std::runtime_error("TinyMPC benchmark produced a non-finite command");
      }
      if (
        std::abs(command.yaw_speed) > limits.yaw_speed ||
        std::abs(command.pitch_speed) > limits.pitch_speed ||
        std::abs(command.yaw_acc) > limits.yaw_acc ||
        std::abs(command.pitch_acc) > limits.pitch_acc) {
        throw std::runtime_error("TinyMPC benchmark command exceeds configured limit");
      }
      samples.push_back({solve_us, command});

      output << scenario.name << ',' << frame << ',' << time << ',' << current_target.yaw << ','
             << current_target.pitch << ',' << command.yaw << ',' << command.pitch << ','
             << command.yaw_speed << ',' << command.pitch_speed << ',' << command.yaw_acc << ','
             << command.pitch_acc << ',' << solve_us << '\n';

      plant.yaw = wrapped(
        plant.yaw + plant.yaw_speed * kFrameDt + 0.5 * command.yaw_acc * kFrameDt * kFrameDt);
      plant.pitch += plant.pitch_speed * kFrameDt + 0.5 * command.pitch_acc * kFrameDt * kFrameDt;
      plant.yaw_speed = std::clamp(
        plant.yaw_speed + command.yaw_acc * kFrameDt, -limits.yaw_speed, limits.yaw_speed);
      plant.pitch_speed = std::clamp(
        plant.pitch_speed + command.pitch_acc * kFrameDt, -limits.pitch_speed, limits.pitch_speed);
    }

    std::cout << "construction scenario=" << scenario.name << " us=" << construction_us << "\n";
    print_summary(scenario.name, samples);
  }

  std::cout << "CSV=" << output_path << '\n';
  return 0;
}
