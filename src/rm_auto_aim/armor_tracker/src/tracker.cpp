// Copyright 2022 Chen Jun

#include "armor_tracker/tracker.hpp"

#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>

#include <rclcpp/logger.hpp>
#include <rclcpp/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "armor_tracker/measurement_noise.hpp"

// STD
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

namespace rm_auto_aim
{
Tracker::Tracker(
  double max_match_distance, double max_match_yaw_diff, double confidence_reference,
  double confidence_min_scale, double confidence_max_scale, std::size_t pending_confirmations,
  double pending_max_age_seconds, double min_pnp_quality, double pnp_position_std_reference_m,
  double pnp_yaw_std_reference_rad, double max_z_innovation_m, double jump_min_pnp_quality,
  bool use_core_estimator, double armor_switch_score_margin, std::size_t armor_switch_confirmations)
: tracker_state(LOST),
  tracked_id(std::string("")),
  measurement(Eigen::VectorXd::Zero(4)),
  target_state(Eigen::VectorXd::Zero(9)),
  max_match_distance_(max_match_distance),
  max_match_yaw_diff_(max_match_yaw_diff),
  confidence_reference_(confidence_reference),
  confidence_min_scale_(confidence_min_scale),
  confidence_max_scale_(confidence_max_scale),
  pending_confirmations_(std::max<std::size_t>(pending_confirmations, 1)),
  pending_max_age_seconds_(pending_max_age_seconds),
  min_pnp_quality_(min_pnp_quality),
  pnp_position_std_reference_m_(pnp_position_std_reference_m),
  pnp_yaw_std_reference_rad_(pnp_yaw_std_reference_rad),
  max_z_innovation_m_(max_z_innovation_m),
  jump_min_pnp_quality_(jump_min_pnp_quality),
  use_core_estimator_(use_core_estimator),
  armor_switch_score_margin_(armor_switch_score_margin),
  armor_switch_confirmations_(armor_switch_confirmations),
  last_yaw_(0.0)
{
  if (
    !std::isfinite(max_match_distance_) || max_match_distance_ <= 0.0 ||
    !std::isfinite(max_match_yaw_diff_) || max_match_yaw_diff_ <= 0.0 ||
    !std::isfinite(pending_max_age_seconds_) || pending_max_age_seconds_ <= 0.0 ||
    !std::isfinite(min_pnp_quality_) || min_pnp_quality_ < 0.0 || min_pnp_quality_ > 1.0 ||
    !std::isfinite(pnp_position_std_reference_m_) || pnp_position_std_reference_m_ <= 0.0 ||
    !std::isfinite(pnp_yaw_std_reference_rad_) || pnp_yaw_std_reference_rad_ <= 0.0 ||
    !std::isfinite(max_z_innovation_m_) || max_z_innovation_m_ <= 0.0 ||
    !std::isfinite(jump_min_pnp_quality_) || jump_min_pnp_quality_ < 0.0 ||
    jump_min_pnp_quality_ > 1.0 || !std::isfinite(armor_switch_score_margin_) ||
    armor_switch_score_margin_ < 0.0 || armor_switch_score_margin_ > 1.0 ||
    armor_switch_confirmations_ == 0 || armor_switch_confirmations_ > 10) {
    throw std::invalid_argument("Invalid tracker matching or PnP quality parameters");
  }
}

void Tracker::init(const Armors::SharedPtr & armors_msg)
{
  measurement_accepted = false;
  measurement_quality = 0.0;
  if (armors_msg->armors.empty()) {
    return;
  }

  // Simply choose the armor that is closest to image center
  double min_distance = DBL_MAX;
  tracked_armor = armors_msg->armors[0];
  for (const auto & armor : armors_msg->armors) {
    if (armorQuality(armor) >= min_pnp_quality_ && armor.distance_to_image_center < min_distance) {
      min_distance = armor.distance_to_image_center;
      tracked_armor = armor;
    }
  }
  if (min_distance == DBL_MAX) {
    return;
  }

  if (use_core_estimator_) {
    tracked_id = tracked_armor.number;
    updateArmorsNum(tracked_armor);
    const double stamp_seconds = rclcpp::Time(armors_msg->header.stamp).seconds();
    initCoreEstimator(tracked_armor, stamp_seconds);
    tracker_state = DETECTING;
    detect_count_ = 0;
    lost_count_ = 0;
    resetPending();
    return;
  }

  initEKF(tracked_armor);
  RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "Init EKF!");

  tracked_id = tracked_armor.number;
  tracker_state = DETECTING;

  updateArmorsNum(tracked_armor);
  resetPending();
}

void Tracker::update(const Armors::SharedPtr & armors_msg)
{
  if (use_core_estimator_) {
    updateCoreEstimator(armors_msg);
    return;
  }

  // KF predict
  Eigen::VectorXd ekf_prediction = ekf.predict();
  RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "EKF predict");

  measurement_accepted = false;
  measurement_quality = 0.0;
  bool matched = false;
  // Use KF prediction as default target state if no matched armor is found
  target_state = ekf_prediction;
  const double stamp_seconds = rclcpp::Time(armors_msg->header.stamp).seconds();

  const Eigen::Vector3d predicted_position = getArmorPositionFromState(ekf_prediction);
  bool have_best = false;
  Armor best_armor;
  double best_yaw = 0.0;
  double best_quality = 0.0;
  double best_position_diff = DBL_MAX;
  double best_yaw_diff = DBL_MAX;
  double best_score = DBL_MAX;
  int same_id_armors_count = 0;

  for (const auto & armor : armors_msg->armors) {
    if (armor.number != tracked_id) {
      continue;
    }
    const double quality = armorQuality(armor);
    if (quality < min_pnp_quality_) {
      continue;
    }
    const geometry_msgs::msg::Point & p = armor.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }

    same_id_armors_count++;
    const double candidate_yaw = armorYaw(armor.pose.orientation, ekf_prediction(6));
    const double position_diff = (predicted_position - Eigen::Vector3d(p.x, p.y, p.z)).norm();
    const double yaw_diff =
      std::abs(angles::shortest_angular_distance(ekf_prediction(6), candidate_yaw));
    const double position_std = std::max(0.0, static_cast<double>(armor.pnp_position_std_m));
    const double yaw_std = std::max(0.0, static_cast<double>(armor.pnp_yaw_std_rad));
    const double position_gate = max_match_distance_ + 2.0 * position_std;
    const double yaw_gate = max_match_yaw_diff_ + 2.0 * yaw_std;
    const double score =
      position_diff / std::max(position_gate, 1.0e-3) + yaw_diff / std::max(yaw_gate, 1.0e-3);
    if (score < best_score) {
      best_score = score;
      best_position_diff = position_diff;
      best_yaw_diff = yaw_diff;
      best_yaw = candidate_yaw;
      best_quality = quality;
      best_armor = armor;
      have_best = true;
    }
  }

  info_position_diff = best_position_diff;
  info_yaw_diff = best_yaw_diff;
  info_pnp_quality = best_quality;

  if (have_best) {
    const double position_std = std::max(0.0, static_cast<double>(best_armor.pnp_position_std_m));
    const double yaw_std = std::max(0.0, static_cast<double>(best_armor.pnp_yaw_std_rad));
    const double position_gate = max_match_distance_ + 2.5 * position_std;
    const double yaw_gate = max_match_yaw_diff_ + 2.5 * yaw_std;
    const double z_innovation = std::abs(best_armor.pose.position.z - predicted_position.z());

    if (
      best_position_diff <= position_gate && best_yaw_diff <= yaw_gate &&
      z_innovation <= max_z_innovation_m_) {
      tracked_armor = best_armor;
      const auto & p = tracked_armor.pose.position;
      measurement = Eigen::Vector4d(p.x, p.y, p.z, best_yaw);
      target_state = ekf.updateWithVariance(measurement, measurementVariance(tracked_armor));
      last_yaw_ = best_yaw;
      matched = true;
      measurement_accepted = true;
      measurement_quality = best_quality;
      resetPending();
      RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "EKF weighted update");
    } else if (
      same_id_armors_count == 1 && best_position_diff <= position_gate &&
      best_yaw_diff > yaw_gate && best_quality >= jump_min_pnp_quality_ &&
      !best_armor.pnp_ambiguous && z_innovation <= max_z_innovation_m_) {
      tracked_armor = best_armor;
      handleArmorJump(tracked_armor);
      matched = true;
      measurement_accepted = true;
      measurement_quality = best_quality;
      resetPending();
    } else if (best_armor.pnp_ambiguous || best_quality < jump_min_pnp_quality_) {
      resetPending();
      if (
        stamp_seconds < last_jump_reject_stamp_ || stamp_seconds - last_jump_reject_stamp_ >= 0.5) {
        RCLCPP_WARN(
          rclcpp::get_logger("armor_tracker"),
          "Rejected PnP target jump: position_diff=%.3f yaw_diff=%.3f quality=%.2f "
          "z_innovation=%.3f ambiguous=%d",
          best_position_diff, best_yaw_diff, best_quality, z_innovation,
          best_armor.pnp_ambiguous ? 1 : 0);
        last_jump_reject_stamp_ = stamp_seconds;
      }
    } else if (pendingMatches(best_armor, stamp_seconds)) {
      pending_frames_++;
      if (pending_frames_ >= pending_confirmations_) {
        tracked_armor = best_armor;
        tracked_id = tracked_armor.number;
        updateArmorsNum(tracked_armor);
        initEKF(tracked_armor);
        const auto & p = tracked_armor.pose.position;
        measurement = Eigen::Vector4d(p.x, p.y, p.z, pending_yaw_);
        tracker_state = TRACKING;
        detect_count_ = 0;
        lost_count_ = 0;
        matched = true;
        measurement_accepted = true;
        measurement_quality = best_quality;
        resetPending();
        RCLCPP_WARN(
          rclcpp::get_logger("armor_tracker"), "Confirmed PnP target jump after %zu frames",
          pending_confirmations_);
      } else {
        pending_armor_ = best_armor;
        pending_yaw_ = best_yaw;
        pending_stamp_seconds_ = stamp_seconds;
      }
    } else {
      pending_valid_ = true;
      pending_armor_ = best_armor;
      pending_yaw_ = best_yaw;
      pending_stamp_seconds_ = stamp_seconds;
      pending_frames_ = 1;
      RCLCPP_WARN(
        rclcpp::get_logger("armor_tracker"),
        "PnP candidate pending confirmation: position_diff=%.3f yaw_diff=%.3f quality=%.2f",
        best_position_diff, best_yaw_diff, best_quality);
    }
  } else {
    resetPending();
  }

  // Prevent radius from spreading
  if (target_state(8) < 0.12) {
    target_state(8) = 0.12;
    ekf.setState(target_state);
  } else if (target_state(8) > 0.4) {
    target_state(8) = 0.4;
    ekf.setState(target_state);
  }

  // Tracking state machine
  if (tracker_state == DETECTING) {
    if (matched) {
      detect_count_++;
      if (detect_count_ > tracking_thres) {
        detect_count_ = 0;
        tracker_state = TRACKING;
      }
    } else {
      detect_count_ = 0;
      tracker_state = LOST;
    }
  } else if (tracker_state == TRACKING) {
    if (!matched) {
      tracker_state = TEMP_LOST;
      lost_count_++;
    }
  } else if (tracker_state == TEMP_LOST) {
    if (!matched) {
      lost_count_++;
      if (lost_count_ > lost_thres) {
        lost_count_ = 0;
        tracker_state = LOST;
      }
    } else {
      tracker_state = TRACKING;
      lost_count_ = 0;
    }
  }
}

rm_auto_aim_core::TrackingHealth Tracker::coreHealth() const
{
  if (!core_estimator_) {
    return {};
  }
  return core_estimator_->health();
}

void Tracker::initEKF(const Armor & a)
{
  double xa = a.pose.position.x;
  double ya = a.pose.position.y;
  double za = a.pose.position.z;
  last_yaw_ = 0;
  double yaw = orientationToYaw(a.pose.orientation);

  // Set initial position at 0.2m behind the target
  target_state = Eigen::VectorXd::Zero(9);
  double r = 0.26;
  double xc = xa + r * cos(yaw);
  double yc = ya + r * sin(yaw);
  dz = 0, another_r = r;
  target_state << xc, 0, yc, 0, za, 0, yaw, 0, r;

  ekf.setState(target_state);
}

void Tracker::initCoreEstimator(const Armor & armor, double stamp_seconds)
{
  rm_auto_aim_core::TargetEstimatorConfig config;
  config.armors_num = static_cast<std::size_t>(tracked_armors_num);
  config.initial_radius_m = 0.20;
  config.default_position_std_m = pnp_position_std_reference_m_;
  config.default_yaw_std_rad = pnp_yaw_std_reference_rad_;
  config.armor_switch_score_margin = armor_switch_score_margin_;
  config.armor_switch_confirmations = armor_switch_confirmations_;
  core_estimator_ = std::make_unique<rm_auto_aim_core::TargetEstimator>(config);

  rm_auto_aim_core::WorldArmor world;
  world.id = armor.number;
  world.size =
    armor.type == "large" ? rm_auto_aim_core::ArmorSize::LARGE : rm_auto_aim_core::ArmorSize::SMALL;
  world.position =
    Eigen::Vector3d(armor.pose.position.x, armor.pose.position.y, armor.pose.position.z);
  world.yaw = armorYaw(armor.pose.orientation, 0.0);
  world.stamp_seconds = stamp_seconds;
  world.position_std_m = armor.pnp_position_std_m;
  world.yaw_std_rad = armor.pnp_yaw_std_rad;
  world.quality = armorQuality(armor);
  world.ambiguous = armor.pnp_ambiguous;
  core_estimator_->init(world, stamp_seconds);
  core_stamp_seconds_ = stamp_seconds;
  syncCoreState();
}

bool Tracker::updateCoreEstimator(const Armors::SharedPtr & armors_msg)
{
  measurement_accepted = false;
  measurement_quality = 0.0;
  if (!core_estimator_) {
    tracker_state = LOST;
    return false;
  }

  const double stamp_seconds = rclcpp::Time(armors_msg->header.stamp).seconds();
  const double dt = stamp_seconds - core_stamp_seconds_;
  if (!std::isfinite(dt) || dt <= 1.0e-6 || dt > 0.5) {
    core_estimator_.reset();
    tracker_state = LOST;
    return false;
  }

  core_estimator_->predict(dt);
  core_stamp_seconds_ = stamp_seconds;
  syncCoreState();
  const auto predicted_armors = core_estimator_->armors();
  const auto predicted_state = core_estimator_->state();

  bool have_best = false;
  Armor best_armor;
  rm_auto_aim_core::WorldArmor best_world;
  double best_score = DBL_MAX;
  double best_position_diff = DBL_MAX;
  double best_yaw_diff = DBL_MAX;
  for (const auto & armor : armors_msg->armors) {
    if (armor.number != tracked_id) {
      continue;
    }
    const double quality = armorQuality(armor);
    if (quality < min_pnp_quality_) {
      continue;
    }
    const geometry_msgs::msg::Point & point = armor.pose.position;
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }

    const double yaw = armorYaw(armor.pose.orientation, predicted_state.yaw);
    rm_auto_aim_core::WorldArmor world;
    world.id = armor.number;
    world.size = armor.type == "large" ? rm_auto_aim_core::ArmorSize::LARGE
                                       : rm_auto_aim_core::ArmorSize::SMALL;
    world.position = Eigen::Vector3d(point.x, point.y, point.z);
    world.yaw = yaw;
    world.stamp_seconds = stamp_seconds;
    world.position_std_m = armor.pnp_position_std_m;
    world.yaw_std_rad = armor.pnp_yaw_std_rad;
    world.quality = quality;
    world.ambiguous = armor.pnp_ambiguous;

    double candidate_score = DBL_MAX;
    double candidate_position_diff = DBL_MAX;
    double candidate_yaw_diff = DBL_MAX;
    for (const auto & predicted : predicted_armors) {
      const double position_diff = (world.position - predicted.position).norm();
      const double yaw_diff = std::abs(angles::shortest_angular_distance(world.yaw, predicted.yaw));
      const double score = position_diff / std::max(0.10, world.position_std_m) +
                           yaw_diff / std::max(0.10, world.yaw_std_rad);
      if (score < candidate_score) {
        candidate_score = score;
        candidate_position_diff = position_diff;
        candidate_yaw_diff = yaw_diff;
      }
    }
    if (candidate_score < best_score) {
      best_score = candidate_score;
      best_armor = armor;
      best_world = world;
      best_position_diff = candidate_position_diff;
      best_yaw_diff = candidate_yaw_diff;
      info_position_diff = best_position_diff;
      info_yaw_diff = best_yaw_diff;
      info_pnp_quality = quality;
      have_best = true;
    }
  }

  bool matched = false;
  if (have_best) {
    core_estimator_->update(best_world);
    const auto health = core_estimator_->health();
    measurement_accepted = health.measurement_accepted;
    syncCoreState();
    if (health.diverged) {
      core_estimator_.reset();
      tracker_state = LOST;
      return false;
    }
    if (health.measurement_accepted) {
      tracked_armor = best_armor;
      const geometry_msgs::msg::Point & point = best_armor.pose.position;
      measurement = Eigen::Vector4d(point.x, point.y, point.z, best_world.yaw);
      measurement_quality = health.measurement_accepted ? armorQuality(best_armor) : 0.0;
      matched = true;
    }
  }

  if (tracker_state == DETECTING) {
    if (matched) {
      ++detect_count_;
      lost_count_ = 0;
      if (detect_count_ > tracking_thres) {
        detect_count_ = 0;
        tracker_state = TRACKING;
      }
    } else {
      detect_count_ = std::max(0, detect_count_ - 1);
      ++lost_count_;
      if (lost_count_ > lost_thres) {
        detect_count_ = 0;
        lost_count_ = 0;
        tracker_state = LOST;
        core_estimator_.reset();
      }
    }
  } else if (tracker_state == TRACKING) {
    if (!matched) {
      tracker_state = TEMP_LOST;
      lost_count_ = 1;
    }
  } else if (tracker_state == TEMP_LOST) {
    if (!matched) {
      ++lost_count_;
      if (lost_count_ > lost_thres) {
        lost_count_ = 0;
        tracker_state = LOST;
        core_estimator_.reset();
      }
    } else {
      tracker_state = TRACKING;
      lost_count_ = 0;
    }
  }
  return matched;
}

void Tracker::syncCoreState()
{
  if (!core_estimator_) {
    return;
  }
  const auto state = core_estimator_->state();
  target_state = Eigen::VectorXd::Zero(9);
  target_state << state.center.x(), state.velocity.x(), state.center.y(), state.velocity.y(),
    state.center.z(), state.velocity.z(), state.yaw, state.yaw_rate, state.radius;
  another_r = state.radius + state.radius_delta;
  dz = state.z_delta;
}

void Tracker::updateArmorsNum(const Armor & armor)
{
  if (armor.type == "large" && (tracked_id == "3" || tracked_id == "4" || tracked_id == "5")) {
    tracked_armors_num = ArmorsNum::BALANCE_2;
  } else if (tracked_id == "outpost") {
    tracked_armors_num = ArmorsNum::OUTPOST_3;
  } else {
    tracked_armors_num = ArmorsNum::NORMAL_4;
  }
}

void Tracker::handleArmorJump(const Armor & current_armor)
{
  double yaw = orientationToYaw(current_armor.pose.orientation);
  const auto & p = current_armor.pose.position;
  measurement = Eigen::Vector4d(p.x, p.y, p.z, yaw);
  target_state(6) = yaw;
  updateArmorsNum(current_armor);
  // Only 4 armors has 2 radius and height
  if (tracked_armors_num == ArmorsNum::NORMAL_4) {
    dz = target_state(4) - current_armor.pose.position.z;
    target_state(4) = current_armor.pose.position.z;
    std::swap(target_state(8), another_r);
  }
  RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "Armor jump!");

  // If position difference is larger than max_match_distance_,
  // take this case as the ekf diverged, reset the state
  Eigen::Vector3d current_p(p.x, p.y, p.z);
  Eigen::Vector3d infer_p = getArmorPositionFromState(target_state);
  if ((current_p - infer_p).norm() > max_match_distance_) {
    double r = target_state(8);
    target_state(0) = p.x + r * cos(yaw);  // xc
    target_state(1) = 0;                   // vxc
    target_state(2) = p.y + r * sin(yaw);  // yc
    target_state(3) = 0;                   // vyc
    target_state(4) = p.z;                 // za
    target_state(5) = 0;                   // vza
    RCLCPP_ERROR(rclcpp::get_logger("armor_tracker"), "Reset State!");
  }

  ekf.setState(target_state);
}

double Tracker::orientationToYaw(const geometry_msgs::msg::Quaternion & q)
{
  // Get armor yaw
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
  // Make yaw change continuous (-pi~pi to -inf~inf)
  yaw = last_yaw_ + angles::shortest_angular_distance(last_yaw_, yaw);
  last_yaw_ = yaw;
  return yaw;
}

double Tracker::armorQuality(const Armor & armor) const
{
  if (std::isfinite(armor.pnp_quality) && armor.pnp_quality > 0.0F) {
    return std::min(1.0, static_cast<double>(armor.pnp_quality));
  }
  if (std::isfinite(armor.reprojection_error) && armor.reprojection_error >= 0.0F) {
    return 1.0 / (1.0 + static_cast<double>(armor.reprojection_error));
  }
  return 1.0;
}

double Tracker::armorYaw(const geometry_msgs::msg::Quaternion & q, double reference) const
{
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
  return reference + angles::shortest_angular_distance(reference, yaw);
}

Eigen::VectorXd Tracker::measurementVariance(const Armor & armor) const
{
  const double confidence_scale = confidenceNoiseScale(
    armor.confidence, confidence_reference_, confidence_min_scale_, confidence_max_scale_);
  double position_variance = 0.0;
  double yaw_variance = 0.0;
  if (
    std::isfinite(armor.pnp_position_std_m) && armor.pnp_position_std_m > 0.0F &&
    pnp_position_std_reference_m_ > 0.0) {
    position_variance = std::pow(static_cast<double>(armor.pnp_position_std_m), 2.0);
  } else if (armorQuality(armor) < 1.0) {
    position_variance = std::pow(pnp_position_std_reference_m_, 2.0);
  }
  if (
    std::isfinite(armor.pnp_yaw_std_rad) && armor.pnp_yaw_std_rad > 0.0F &&
    pnp_yaw_std_reference_rad_ > 0.0) {
    yaw_variance = std::pow(static_cast<double>(armor.pnp_yaw_std_rad), 2.0);
  } else if (armorQuality(armor) < 1.0) {
    yaw_variance = std::pow(pnp_yaw_std_reference_rad_, 2.0);
  }
  if (armor.pnp_ambiguous) {
    position_variance += std::pow(2.0 * pnp_position_std_reference_m_, 2.0);
    yaw_variance += std::pow(2.0 * pnp_yaw_std_reference_rad_, 2.0);
  }
  position_variance = std::min(25.0, position_variance * confidence_scale);
  yaw_variance = std::min(25.0, yaw_variance * confidence_scale);

  Eigen::Vector4d variance;
  variance << position_variance, position_variance, position_variance, yaw_variance;
  return variance;
}

bool Tracker::pendingMatches(const Armor & armor, double stamp_seconds) const
{
  if (
    !pending_valid_ || armor.pnp_ambiguous || armorQuality(armor) < jump_min_pnp_quality_ ||
    !std::isfinite(stamp_seconds) || stamp_seconds <= pending_stamp_seconds_) {
    return false;
  }
  if (stamp_seconds - pending_stamp_seconds_ > pending_max_age_seconds_) {
    return false;
  }

  const auto & current = armor.pose.position;
  const auto & previous = pending_armor_.pose.position;
  const Eigen::Vector3d delta(
    current.x - previous.x, current.y - previous.y, current.z - previous.z);
  const double position_std = std::max(
    static_cast<double>(armor.pnp_position_std_m),
    static_cast<double>(pending_armor_.pnp_position_std_m));
  const double yaw_std = std::max(
    static_cast<double>(armor.pnp_yaw_std_rad),
    static_cast<double>(pending_armor_.pnp_yaw_std_rad));
  if (delta.norm() > max_match_distance_ + 2.0 * position_std) {
    return false;
  }
  if (std::abs(delta.z()) > max_z_innovation_m_) {
    return false;
  }

  const double yaw = armorYaw(armor.pose.orientation, pending_yaw_);
  return std::abs(angles::shortest_angular_distance(pending_yaw_, yaw)) <=
         max_match_yaw_diff_ + 2.0 * yaw_std;
}

void Tracker::resetPending()
{
  pending_valid_ = false;
  pending_stamp_seconds_ = 0.0;
  pending_frames_ = 0;
}

Eigen::Vector3d Tracker::getArmorPositionFromState(const Eigen::VectorXd & x)
{
  // Calculate predicted position of the current armor
  double xc = x(0), yc = x(2), za = x(4);
  double yaw = x(6), r = x(8);
  double xa = xc - r * cos(yaw);
  double ya = yc - r * sin(yaw);
  return Eigen::Vector3d(xa, ya, za);
}

}  // namespace rm_auto_aim
