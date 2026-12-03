#include "rm_serial_driver/mpc_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tinympc/tiny_api.hpp>
#include <vector>

namespace rm_serial_driver
{
namespace
{
constexpr int kStateCount = 3;
constexpr int kInputCount = 1;
constexpr double kUnbounded = 1.0e17;
constexpr int kMaxIterations = 100;

double clamp(double value, double lower, double upper)
{
  return std::max(lower, std::min(upper, value));
}

double wrap(double angle) { return std::remainder(angle, 2.0 * std::acos(-1.0)); }

bool finite(double value) { return std::isfinite(value); }

void release(TinySolver *& solver)
{
  if (solver != nullptr) {
    delete solver->solution;
    delete solver->settings;
    delete solver->cache;
    delete solver->work;
    delete solver;
    solver = nullptr;
  }
}

struct AxisSolver
{
  TinySolver * solver = nullptr;
  double speed_limit = 0.0;
  double acceleration_limit = 0.0;

  ~AxisSolver() { release(solver); }

  void setup(
    std::size_t horizon, double dt, double speed_max, double acceleration_max,
    const MpcWeights & weights)
  {
    if (solver != nullptr) {
      return;
    }
    if (
      horizon < 2 || !finite(dt) || dt <= 0.0 || !finite(speed_max) || speed_max <= 0.0 ||
      !finite(acceleration_max) || acceleration_max <= 0.0) {
      throw std::invalid_argument("invalid TinyMPC axis configuration");
    }

    speed_limit = speed_max;
    acceleration_limit = acceleration_max;

    tinyMatrix A = tinyMatrix::Zero(kStateCount, kStateCount);
    A(0, 0) = 1.0;
    A(0, 1) = dt;
    A(0, 2) = 0.5 * dt * dt;
    A(1, 1) = 1.0;
    A(1, 2) = dt;
    A(2, 2) = 1.0;

    tinyMatrix B = tinyMatrix::Zero(kStateCount, kInputCount);
    B(0, 0) = 0.5 * dt * dt;
    B(1, 0) = dt;
    B(2, 0) = 1.0;

    tinyVector f = tinyVector::Zero(kStateCount);
    tinyMatrix Q = tinyMatrix::Zero(kStateCount, kStateCount);
    Q(0, 0) = weights.angle;
    Q(1, 1) = weights.speed;
    Q(2, 2) = weights.acceleration;
    tinyMatrix R = tinyMatrix::Zero(kInputCount, kInputCount);
    R(0, 0) = std::max(weights.acceleration_delta, 1.0e-9);

    std::ostringstream suppressed;
    auto * old_buffer = std::cout.rdbuf(suppressed.rdbuf());
    const int setup_status = tiny_setup(
      &solver, A, B, f, Q, R, 1.0, kStateCount, kInputCount, static_cast<int>(horizon), 0);
    std::cout.rdbuf(old_buffer);
    if (setup_status != 0 || solver == nullptr) {
      release(solver);
      throw std::runtime_error("TinyMPC tiny_setup failed");
    }

    tinyMatrix x_min = tinyMatrix::Constant(kStateCount, horizon, kUnbounded);
    tinyMatrix x_max = tinyMatrix::Constant(kStateCount, horizon, -kUnbounded);
    x_min.row(0).setConstant(-kUnbounded);
    x_max.row(0).setConstant(kUnbounded);
    x_min.row(1).setConstant(-speed_limit);
    x_max.row(1).setConstant(speed_limit);
    x_min.row(2).setConstant(-acceleration_limit);
    x_max.row(2).setConstant(acceleration_limit);

    const double delta_limit = 2.0 * acceleration_limit;
    tinyMatrix u_min = tinyMatrix::Constant(kInputCount, horizon - 1, -delta_limit);
    tinyMatrix u_max = tinyMatrix::Constant(kInputCount, horizon - 1, delta_limit);
    if (tiny_set_bound_constraints(solver, x_min, x_max, u_min, u_max) != 0) {
      release(solver);
      throw std::runtime_error("TinyMPC bound constraints failed");
    }
    solver->settings->max_iter = kMaxIterations;
  }

  std::array<double, kStateCount> solve(
    double angle, double speed, double previous_acceleration,
    const std::vector<double> & angle_reference, const std::vector<double> & speed_reference,
    bool periodic, std::size_t output_index)
  {
    if (solver == nullptr) {
      throw std::logic_error("TinyMPC solver is not initialized");
    }
    if (!finite(angle) || !finite(speed) || !finite(previous_acceleration)) {
      throw std::domain_error("TinyMPC initial state is not finite");
    }
    if (std::abs(speed) > speed_limit + 1.0e-9) {
      throw std::domain_error("TinyMPC initial speed exceeds limit");
    }
    if (std::abs(previous_acceleration) > acceleration_limit + 1.0e-9) {
      throw std::domain_error("TinyMPC previous acceleration exceeds limit");
    }
    const std::size_t horizon = static_cast<std::size_t>(solver->work->N);
    if (angle_reference.size() != horizon || speed_reference.size() != horizon) {
      throw std::invalid_argument("TinyMPC reference horizon mismatch");
    }
    if (output_index >= horizon) {
      throw std::invalid_argument("TinyMPC output index outside horizon");
    }

    tinyMatrix x_ref = tinyMatrix::Zero(kStateCount, solver->work->N);
    double accumulated_yaw = angle;
    for (std::size_t k = 0; k < horizon; ++k) {
      if (!finite(angle_reference[k]) || !finite(speed_reference[k])) {
        throw std::invalid_argument("TinyMPC reference is not finite");
      }
      if (periodic) {
        accumulated_yaw += wrap(angle_reference[k] - accumulated_yaw);
        x_ref(0, static_cast<int>(k)) = accumulated_yaw;
      } else {
        x_ref(0, static_cast<int>(k)) = angle_reference[k];
      }
      x_ref(1, static_cast<int>(k)) = clamp(speed_reference[k], -speed_limit, speed_limit);
      x_ref(2, static_cast<int>(k)) = 0.0;
    }

    tinyVector x0 = tinyVector::Zero(kStateCount);
    x0 << angle, speed, previous_acceleration;
    if (tiny_set_x0(solver, x0) != 0 || tiny_set_x_ref(solver, x_ref) != 0) {
      throw std::runtime_error("TinyMPC solver data setup failed");
    }

    std::ostringstream suppressed;
    auto * old_buffer = std::cout.rdbuf(suppressed.rdbuf());
    const int solve_status = tiny_solve(solver);
    std::cout.rdbuf(old_buffer);
    if (solve_status != 0 || solver->solution == nullptr || !solver->solution->solved) {
      throw std::runtime_error(
        "TinyMPC solve failed with status " + std::to_string(solve_status) + " after " +
        std::to_string(solver->solution ? solver->solution->iter : 0) + " iterations");
    }

    std::array<double, kStateCount> result = {
      solver->solution->x(0, static_cast<int>(output_index)),
      solver->solution->x(1, static_cast<int>(output_index)),
      solver->solution->x(2, static_cast<int>(output_index))};
    if (
      !finite(result[0]) || !finite(result[1]) || !finite(result[2]) ||
      std::abs(result[1]) > speed_limit + 1.0e-7 ||
      std::abs(result[2]) > acceleration_limit + 1.0e-7) {
      throw std::runtime_error("TinyMPC output is outside speed/acceleration bounds");
    }
    return result;
  }
};
}  // namespace

struct MpcPlanner::Impl
{
  explicit Impl(
    std::size_t horizon, double dt, const MpcLimits & limits, const MpcWeights & weights)
  {
    yaw.setup(horizon, dt, limits.yaw_speed, limits.yaw_acc, weights);
    pitch.setup(horizon, dt, limits.pitch_speed, limits.pitch_acc, weights);
  }
  AxisSolver yaw;
  AxisSolver pitch;
};

MpcPlanner::MpcPlanner(
  std::size_t horizon, double dt, MpcLimits limits, MpcWeights weights, double command_hold_seconds)
: impl_(std::make_unique<Impl>(horizon, dt, limits, weights)),
  horizon_(horizon),
  dt_(dt),
  command_hold_seconds_(command_hold_seconds),
  limits_(limits),
  weights_(weights)
{
  if (
    horizon < 2 || !finite(dt) || dt <= 0.0 || !finite(command_hold_seconds) ||
    command_hold_seconds <= 0.0 || command_hold_seconds > 0.05 || !finite(limits.yaw_speed) ||
    limits.yaw_speed <= 0.0 || !finite(limits.pitch_speed) || limits.pitch_speed <= 0.0 ||
    !finite(limits.yaw_acc) || limits.yaw_acc <= 0.0 || !finite(limits.pitch_acc) ||
    limits.pitch_acc <= 0.0 || !finite(weights.angle) || weights.angle < 0.0 ||
    !finite(weights.speed) || weights.speed < 0.0 || !finite(weights.acceleration) ||
    weights.acceleration < 0.0 || !finite(weights.acceleration_delta) ||
    weights.acceleration_delta < 0.0) {
    throw std::invalid_argument("invalid MPC configuration");
  }
}

MpcPlanner::~MpcPlanner() = default;

MpcControlHistory MpcPlanner::control_history() const
{
  return {have_previous_control_, previous_yaw_acc_, previous_pitch_acc_};
}

void MpcPlanner::restore_control_history(MpcControlHistory history)
{
  if (
    !finite(history.yaw_acc) || !finite(history.pitch_acc) ||
    std::abs(history.yaw_acc) > limits_.yaw_acc ||
    std::abs(history.pitch_acc) > limits_.pitch_acc) {
    throw std::invalid_argument("invalid recorded MPC control history");
  }
  have_previous_control_ = history.valid;
  previous_yaw_acc_ = history.yaw_acc;
  previous_pitch_acc_ = history.pitch_acc;
}

void MpcPlanner::reset()
{
  have_previous_control_ = false;
  previous_yaw_acc_ = previous_pitch_acc_ = 0.0;
}

PlannedState MpcPlanner::solve(const std::vector<AimReference> & reference)
{
  return solve_reference(reference, nullptr);
}

PlannedState MpcPlanner::solve(
  const std::vector<AimReference> & reference, const MpcInitialState & initial)
{
  if (
    !finite(initial.yaw) || !finite(initial.pitch) || !finite(initial.yaw_speed) ||
    !finite(initial.pitch_speed) || std::abs(initial.yaw_speed) > limits_.yaw_speed ||
    std::abs(initial.pitch_speed) > limits_.pitch_speed) {
    throw std::domain_error("invalid feedback MPC initial state");
  }
  return solve_reference(reference, &initial);
}

PlannedState MpcPlanner::solve_reference(
  const std::vector<AimReference> & reference, const MpcInitialState * initial)
{
  if (reference.size() < horizon_) {
    throw std::invalid_argument("short MPC reference");
  }

  std::vector<double> yaw_reference(horizon_);
  std::vector<double> pitch_reference(horizon_);
  std::vector<double> yaw_speed_reference(horizon_);
  std::vector<double> pitch_speed_reference(horizon_);
  double unwrapped_yaw = initial ? initial->yaw : reference.front().yaw;
  for (std::size_t k = 0; k < horizon_; ++k) {
    if (!finite(reference[k].yaw) || !finite(reference[k].pitch)) {
      throw std::invalid_argument("non-finite MPC reference");
    }
    unwrapped_yaw += wrap(reference[k].yaw - unwrapped_yaw);
    yaw_reference[k] = unwrapped_yaw;
    pitch_reference[k] = reference[k].pitch;
  }
  for (std::size_t k = 0; k + 1 < horizon_; ++k) {
    yaw_speed_reference[k] =
      clamp((yaw_reference[k + 1] - yaw_reference[k]) / dt_, -limits_.yaw_speed, limits_.yaw_speed);
    pitch_speed_reference[k] = clamp(
      (pitch_reference[k + 1] - pitch_reference[k]) / dt_, -limits_.pitch_speed,
      limits_.pitch_speed);
  }
  yaw_speed_reference.back() = yaw_speed_reference[horizon_ - 2];
  pitch_speed_reference.back() = pitch_speed_reference[horizon_ - 2];

  const double yaw0 = initial ? initial->yaw : reference.front().yaw;
  const double pitch0 = initial ? initial->pitch : reference.front().pitch;
  const double yaw_speed0 = initial ? initial->yaw_speed : yaw_speed_reference.front();
  const double pitch_speed0 = initial ? initial->pitch_speed : pitch_speed_reference.front();
  const double previous_yaw_acc = have_previous_control_ ? previous_yaw_acc_ : 0.0;
  const double previous_pitch_acc = have_previous_control_ ? previous_pitch_acc_ : 0.0;

  const std::size_t output_index = initial ? 1u : horizon_ / 2u;
  const auto yaw_result = impl_->yaw.solve(
    yaw0, yaw_speed0, previous_yaw_acc, yaw_reference, yaw_speed_reference, true, output_index);
  const auto pitch_result = impl_->pitch.solve(
    pitch0, pitch_speed0, previous_pitch_acc, pitch_reference, pitch_speed_reference, false,
    output_index);

  PlannedState output;
  if (initial) {
    // Preserve the existing ReferenceState contract: the serial driver owns the
    // 40 ms command hold, while TinyMPC supplies the next absolute acceleration.
    output.yaw = wrap(initial->yaw);
    output.pitch = initial->pitch;
    output.yaw_speed = initial->yaw_speed;
    output.pitch_speed = initial->pitch_speed;
  } else {
    output.yaw = wrap(yaw_result[0]);
    output.pitch = pitch_result[0];
    output.yaw_speed = yaw_result[1];
    output.pitch_speed = pitch_result[1];
  }
  output.yaw_acc = yaw_result[2];
  output.pitch_acc = pitch_result[2];

  if (initial) {
    previous_yaw_acc_ = output.yaw_acc;
    previous_pitch_acc_ = output.pitch_acc;
    have_previous_control_ = true;
  }
  return output;
}
}  // namespace rm_serial_driver
