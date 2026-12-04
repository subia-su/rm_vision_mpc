// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#include "rm_auto_aim_ros_adapter/messages.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rm_auto_aim_ros_adapter
{
namespace
{
geometry_msgs::msg::Quaternion quaternionFromRotation(const Eigen::Matrix3d & rotation)
{
  Eigen::Quaterniond quaternion(rotation);
  quaternion.normalize();
  geometry_msgs::msg::Quaternion message;
  message.x = quaternion.x();
  message.y = quaternion.y();
  message.z = quaternion.z();
  message.w = quaternion.w();
  return message;
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & message)
{
  Eigen::Quaterniond quaternion(message.w, message.x, message.y, message.z);
  if (
    !std::isfinite(quaternion.w()) || !std::isfinite(quaternion.x()) ||
    !std::isfinite(quaternion.y()) || !std::isfinite(quaternion.z()) ||
    quaternion.norm() <= 1.0e-9) {
    throw std::invalid_argument("invalid armor orientation");
  }
  quaternion.normalize();
  const Eigen::Matrix3d rotation = quaternion.toRotationMatrix();
  return std::atan2(rotation(1, 0), rotation(0, 0));
}
}  // namespace

rm_auto_aim_core::PnpObservation makePnpObservation(
  const auto_aim_interfaces::msg::YoloBox & box, rm_auto_aim_core::ArmorSize size)
{
  rm_auto_aim_core::PnpObservation observation;
  observation.key = box.class_name + ":" + box.number;
  observation.size = size;
  for (std::size_t index = 0; index < observation.image_points.size(); ++index) {
    observation.image_points[index] = {
      static_cast<float>(box.corners[index].x), static_cast<float>(box.corners[index].y)};
  }
  return observation;
}

auto_aim_interfaces::msg::Armor makeArmorMessage(
  const rm_auto_aim_core::PnpResult & result, const ArmorMapping & mapping)
{
  auto_aim_interfaces::msg::Armor armor;
  armor.number = mapping.id;
  armor.type = mapping.type;
  armor.confidence = mapping.confidence;
  armor.distance_to_image_center = mapping.distance_to_image_center;
  armor.reprojection_error = static_cast<float>(result.reprojection_error_px);
  armor.pnp_position_std_m = static_cast<float>(result.position_std_m);
  armor.pnp_yaw_std_rad = static_cast<float>(result.yaw_std_rad);
  armor.pnp_ambiguity_rad = static_cast<float>(result.ambiguity_rad);
  armor.pnp_quality = static_cast<float>(result.quality);
  armor.pnp_ambiguous = result.ambiguous;
  armor.pose.position.x = result.camera_t_armor.x();
  armor.pose.position.y = result.camera_t_armor.y();
  armor.pose.position.z = result.camera_t_armor.z();
  armor.pose.orientation = quaternionFromRotation(result.camera_from_armor);
  return armor;
}

rm_auto_aim_core::WorldArmor makeWorldArmor(
  const auto_aim_interfaces::msg::Armor & armor, double stamp_seconds)
{
  rm_auto_aim_core::WorldArmor world;
  world.id = armor.number;
  world.size =
    armor.type == "large" ? rm_auto_aim_core::ArmorSize::LARGE : rm_auto_aim_core::ArmorSize::SMALL;
  world.position =
    Eigen::Vector3d(armor.pose.position.x, armor.pose.position.y, armor.pose.position.z);
  world.yaw = yawFromQuaternion(armor.pose.orientation);
  world.stamp_seconds = stamp_seconds;
  world.position_std_m = armor.pnp_position_std_m;
  world.yaw_std_rad = armor.pnp_yaw_std_rad;
  world.quality = armor.pnp_quality;
  world.ambiguous = armor.pnp_ambiguous;
  return world;
}

auto_aim_interfaces::msg::Target makeTargetMessage(
  const rm_auto_aim_core::TargetState & state, const std_msgs::msg::Header & header,
  const std::string & id, bool tracking, bool measurement_accepted, float pnp_quality)
{
  auto_aim_interfaces::msg::Target target;
  target.header = header;
  target.tracking = tracking;
  target.measurement_accepted = measurement_accepted;
  target.pnp_quality = pnp_quality;
  target.id = id;
  target.armors_num = static_cast<int>(state.armors_num);
  target.position.x = state.center.x();
  target.position.y = state.center.y();
  target.position.z = state.center.z();
  target.velocity.x = state.velocity.x();
  target.velocity.y = state.velocity.y();
  target.velocity.z = state.velocity.z();
  target.yaw = state.yaw;
  target.v_yaw = state.yaw_rate;
  target.radius_1 = state.radius;
  target.radius_2 = state.radius + state.radius_delta;
  target.dz = state.z_delta;
  return target;
}

rm_auto_aim_core::TargetState makeTargetState(const auto_aim_interfaces::msg::Target & target)
{
  rm_auto_aim_core::TargetState state;
  state.center = Eigen::Vector3d(target.position.x, target.position.y, target.position.z);
  state.velocity = Eigen::Vector3d(target.velocity.x, target.velocity.y, target.velocity.z);
  state.armors_num = static_cast<std::size_t>(std::max(0, target.armors_num));
  state.yaw = target.yaw;
  state.yaw_rate = target.v_yaw;
  state.radius = target.radius_1;
  state.radius_delta = target.radius_2 - target.radius_1;
  state.z_delta = target.dz;
  return state;
}

AimAngles solveTargetAim(
  const auto_aim_interfaces::msg::Target & target, double observation_age, double bullet_speed,
  const rm_auto_aim_core::AimConfig & config)
{
  const rm_auto_aim_core::BallisticAimSolver solver;
  const auto solution =
    solver.solve(makeTargetState(target), observation_age, bullet_speed, config);
  AimAngles result;
  result.accepted = solution.accepted;
  result.reason = solution.reason;
  result.yaw = solution.yaw;
  result.pitch = solution.pitch;
  result.fly_time_s = solution.fly_time_s;
  result.armor_index = solution.armor_index;
  return result;
}

}  // namespace rm_auto_aim_ros_adapter
