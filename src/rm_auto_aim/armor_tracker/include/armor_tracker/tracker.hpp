// Copyright 2022 Chen Jun

#ifndef ARMOR_PROCESSOR__TRACKER_HPP_
#define ARMOR_PROCESSOR__TRACKER_HPP_

// Eigen
#include <Eigen/Eigen>

// ROS
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>

// STD
#include <cstddef>
#include <memory>
#include <string>

#include "armor_tracker/extended_kalman_filter.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "rm_auto_aim_core/target_estimator.hpp"

namespace rm_auto_aim
{

enum class ArmorsNum { NORMAL_4 = 4, BALANCE_2 = 2, OUTPOST_3 = 3 };

class Tracker
{
public:
  Tracker(
    double max_match_distance, double max_match_yaw_diff, double confidence_reference = 0.7,
    double confidence_min_scale = 0.25, double confidence_max_scale = 4.0,
    std::size_t pending_confirmations = 4, double pending_max_age_seconds = 0.25,
    double min_pnp_quality = 0.15, double pnp_position_std_reference_m = 0.10,
    double pnp_yaw_std_reference_rad = 0.10, double max_z_innovation_m = 0.12,
    double jump_min_pnp_quality = 0.45, bool use_core_estimator = false,
    double armor_switch_score_margin = 0.25, std::size_t armor_switch_confirmations = 2);

  using Armors = auto_aim_interfaces::msg::Armors;
  using Armor = auto_aim_interfaces::msg::Armor;

  void init(const Armors::SharedPtr & armors_msg);

  void update(const Armors::SharedPtr & armors_msg);

  rm_auto_aim_core::TrackingHealth coreHealth() const;

  ExtendedKalmanFilter ekf;

  int tracking_thres;
  int lost_thres;

  enum State {
    LOST,
    DETECTING,
    TRACKING,
    TEMP_LOST,
  } tracker_state;

  std::string tracked_id;
  Armor tracked_armor;
  ArmorsNum tracked_armors_num;

  double info_position_diff = 0.0;
  double info_yaw_diff = 0.0;
  double info_pnp_quality = 0.0;
  bool measurement_accepted = false;
  double measurement_quality = 0.0;

  Eigen::VectorXd measurement;

  Eigen::VectorXd target_state;

  // To store another pair of armors message
  double dz, another_r;

private:
  void initEKF(const Armor & a);

  void initCoreEstimator(const Armor & armor, double stamp_seconds);

  bool updateCoreEstimator(const Armors::SharedPtr & armors_msg);

  void syncCoreState();

  void updateArmorsNum(const Armor & a);

  void handleArmorJump(const Armor & a);

  double orientationToYaw(const geometry_msgs::msg::Quaternion & q);

  double armorQuality(const Armor & a) const;

  double armorYaw(const geometry_msgs::msg::Quaternion & q, double reference) const;

  Eigen::VectorXd measurementVariance(const Armor & a) const;

  bool pendingMatches(const Armor & a, double stamp_seconds) const;

  void resetPending();

  Eigen::Vector3d getArmorPositionFromState(const Eigen::VectorXd & x);

  double max_match_distance_;
  double max_match_yaw_diff_;
  double confidence_reference_;
  double confidence_min_scale_;
  double confidence_max_scale_;
  std::size_t pending_confirmations_;
  double pending_max_age_seconds_;
  double min_pnp_quality_;
  double pnp_position_std_reference_m_;
  double pnp_yaw_std_reference_rad_;
  double max_z_innovation_m_;
  double jump_min_pnp_quality_;
  bool use_core_estimator_;
  double armor_switch_score_margin_;
  std::size_t armor_switch_confirmations_;
  double core_stamp_seconds_ = 0.0;
  std::unique_ptr<rm_auto_aim_core::TargetEstimator> core_estimator_;

  int detect_count_ = 0;
  int lost_count_ = 0;

  double last_yaw_;

  bool pending_valid_ = false;
  Armor pending_armor_;
  double pending_yaw_ = 0.0;
  double pending_stamp_seconds_ = 0.0;
  std::size_t pending_frames_ = 0;
  double last_jump_reject_stamp_ = -1.0;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_PROCESSOR__TRACKER_HPP_
