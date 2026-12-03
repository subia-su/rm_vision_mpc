// Copyright 2022 Chen Jun

#include "armor_tracker/extended_kalman_filter.hpp"

#include <algorithm>
#include <stdexcept>

namespace rm_auto_aim
{
ExtendedKalmanFilter::ExtendedKalmanFilter(
  const VecVecFunc & f, const VecVecFunc & h, const VecMatFunc & j_f, const VecMatFunc & j_h,
  const VoidMatFunc & u_q, const VecMatFunc & u_r, const Eigen::MatrixXd & P0)
: f(f),
  h(h),
  jacobian_f(j_f),
  jacobian_h(j_h),
  update_Q(u_q),
  update_R(u_r),
  P_post(P0),
  n(P0.rows()),
  I(Eigen::MatrixXd::Identity(n, n)),
  x_pri(n),
  x_post(n)
{
}

void ExtendedKalmanFilter::setState(const Eigen::VectorXd & x0) { x_post = x0; }

Eigen::MatrixXd ExtendedKalmanFilter::predict()
{
  F = jacobian_f(x_post), Q = update_Q();

  x_pri = f(x_post);
  P_pri = F * P_post * F.transpose() + Q;

  // handle the case when there will be no measurement before the next predict
  x_post = x_pri;
  P_post = P_pri;

  return x_pri;
}

Eigen::MatrixXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, double measurement_scale)
{
  H = jacobian_h(x_pri), R = update_R(z) * std::max(measurement_scale, 1e-6);

  K = P_pri * H.transpose() * (H * P_pri * H.transpose() + R).inverse();
  x_post = x_pri + K * (z - h(x_pri));
  P_post = (I - K * H) * P_pri;

  return x_post;
}

Eigen::VectorXd ExtendedKalmanFilter::updateWeighted(
  const Eigen::VectorXd & z, const Eigen::VectorXd & variance_scale)
{
  H = jacobian_h(x_pri);
  R = update_R(z);
  if (
    variance_scale.size() != R.rows() || variance_scale.size() != R.cols() ||
    z.size() != R.rows())
  {
    throw std::invalid_argument("Measurement scale dimension mismatch");
  }
  for (int index = 0; index < variance_scale.size(); ++index) {
    R(index, index) *= std::max(variance_scale(index), 1.0e-6);
  }

  K = P_pri * H.transpose() * (H * P_pri * H.transpose() + R).inverse();
  x_post = x_pri + K * (z - h(x_pri));
  P_post = (I - K * H) * P_pri;

  return x_post;
}

Eigen::VectorXd ExtendedKalmanFilter::updateWithVariance(
  const Eigen::VectorXd & z, const Eigen::VectorXd & variance)
{
  H = jacobian_h(x_pri);
  R = update_R(z);
  if (
    variance.size() != R.rows() || variance.size() != R.cols() ||
    z.size() != R.rows())
  {
    throw std::invalid_argument("Measurement variance dimension mismatch");
  }
  for (int index = 0; index < variance.size(); ++index) {
    R(index, index) += std::max(variance(index), 0.0);
  }

  K = P_pri * H.transpose() * (H * P_pri * H.transpose() + R).inverse();
  x_post = x_pri + K * (z - h(x_pri));
  P_post = (I - K * H) * P_pri;

  return x_post;
}

}  // namespace rm_auto_aim
