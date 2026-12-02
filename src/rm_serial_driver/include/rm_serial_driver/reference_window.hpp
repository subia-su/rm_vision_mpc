#ifndef RM_SERIAL_DRIVER__REFERENCE_WINDOW_HPP_
#define RM_SERIAL_DRIVER__REFERENCE_WINDOW_HPP_

#include <limits>
#include <vector>
#include "rm_serial_driver/aim_reference.hpp"

namespace rm_serial_driver
{
struct ReferenceTarget
{
  double x=0, y=0, z=0, vx=0, vy=0, vz=0;
  double yaw=0, v_yaw=0, radius_1=0, radius_2=0, dz=0;
  int armors_num=0;
};
struct ReferenceConfig
{
  std::size_t horizon=100;
  double dt=.01, delay=.03, bullet_speed=25, gravity=9.80665;
  AimReferenceMode mode=AimReferenceMode::Ballistic;
};
struct ReferenceTrace {std::vector<int> armor_indices;};

// Shared by production and the offline replay. Geometry, iteration count,
// centered time window, candidate selection and coordinate signs are unchanged.
inline std::vector<AimReference> build_reference_window(
  const ReferenceTarget & target, double message_age, const ReferenceConfig & config,
  ReferenceTrace * trace=nullptr)
{
  std::vector<AimReference> reference;
  reference.reserve(config.horizon);
  if (trace) {trace->armor_indices.clear(); trace->armor_indices.reserve(config.horizon);}
  for (std::size_t k=0; k<config.horizon; ++k) {
    double flight=0, x=0, y=0, z=0;
    int selected=-1;
    const unsigned iterations=config.mode==AimReferenceMode::Ballistic ? 3u : 1u;
    for (unsigned iteration=0; iteration<iterations; ++iteration) {
      const double t=reference_prediction_time(message_age, config.delay,
        (static_cast<double>(k)-static_cast<double>(config.horizon/2))*config.dt,
        flight, config.mode);
      const double center_x=target.x+target.vx*t;
      const double center_y=target.y+target.vy*t;
      const double center_z=target.z+target.vz*t;
      double best_distance=std::numeric_limits<double>::infinity();
      for (int armor=0; armor<target.armors_num; ++armor) {
        const double armor_yaw=target.yaw+target.v_yaw*t+
          armor*2.0*std::acos(-1.0)/target.armors_num;
        const bool alternate=target.armors_num==4 && (armor & 1);
        const double radius=alternate ? target.radius_2 : target.radius_1;
        const double candidate_x=center_x-radius*std::cos(armor_yaw);
        const double candidate_y=center_y-radius*std::sin(armor_yaw);
        const double candidate_z=center_z+(alternate ? target.dz : 0.0);
        const double distance=candidate_x*candidate_x+candidate_y*candidate_y+
          candidate_z*candidate_z;
        if (distance<best_distance) {
          best_distance=distance; x=candidate_x; y=candidate_y; z=candidate_z;
          selected=armor;
        }
      }
      if (config.mode==AimReferenceMode::Ballistic) {
        flight=std::hypot(std::hypot(x,y),z)/config.bullet_speed;
      }
    }
    reference.push_back(make_aim_reference(x,y,z,config.mode,config.bullet_speed,config.gravity));
    if (trace) {trace->armor_indices.push_back(selected);}
  }
  return reference;
}
}  // namespace rm_serial_driver
#endif
