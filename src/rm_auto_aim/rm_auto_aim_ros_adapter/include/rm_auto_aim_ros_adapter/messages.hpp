// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#ifndef RM_AUTO_AIM_ROS_ADAPTER__MESSAGES_HPP_
#define RM_AUTO_AIM_ROS_ADAPTER__MESSAGES_HPP_

#include <std_msgs/msg/header.hpp>
#include <string>

#include "auto_aim_interfaces/msg/armor.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "auto_aim_interfaces/msg/yolo_box.hpp"
#include "rm_auto_aim_core/ballistic_aim_solver.hpp"
#include "rm_auto_aim_core/pnp_solver.hpp"
#include "rm_auto_aim_core/target_estimator.hpp"

namespace rm_auto_aim_ros_adapter
{

struct ArmorMapping
{
  std::string id;
  std::string type;
  float confidence = 0.0F;
  float distance_to_image_center = 0.0F;
};

struct AimAngles
{
  bool accepted = false;
  std::string reason;
  double yaw = 0.0;
  double pitch = 0.0;
  double fly_time_s = 0.0;
  int armor_index = -1;
};

rm_auto_aim_core::PnpObservation makePnpObservation(
  const auto_aim_interfaces::msg::YoloBox & box, rm_auto_aim_core::ArmorSize size);

auto_aim_interfaces::msg::Armor makeArmorMessage(
  const rm_auto_aim_core::PnpResult & result, const ArmorMapping & mapping);

rm_auto_aim_core::WorldArmor makeWorldArmor(
  const auto_aim_interfaces::msg::Armor & armor, double stamp_seconds);

auto_aim_interfaces::msg::Target makeTargetMessage(
  const rm_auto_aim_core::TargetState & state, const std_msgs::msg::Header & header,
  const std::string & id, bool tracking, bool measurement_accepted, float pnp_quality);

rm_auto_aim_core::TargetState makeTargetState(const auto_aim_interfaces::msg::Target & target);

AimAngles solveTargetAim(
  const auto_aim_interfaces::msg::Target & target, double observation_age, double bullet_speed,
  const rm_auto_aim_core::AimConfig & config);

}  // namespace rm_auto_aim_ros_adapter

#endif  // RM_AUTO_AIM_ROS_ADAPTER__MESSAGES_HPP_
