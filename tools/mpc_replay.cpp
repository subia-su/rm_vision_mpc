// Offline only: production geometry, solver, A6 policy and packer; no ROS/USB.
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "rm_serial_driver/mpc_frame_diagnostics.hpp"
#include "rm_serial_driver/trajectory_packet.hpp"
using namespace rm_serial_driver;
int main()
{
  std::string line;
  while (std::getline(std::cin,line)) {
    try {
      std::istringstream input(line); std::vector<std::string> tokens; std::string token;
      while (input>>token) {tokens.push_back(token);}
      std::size_t index=0;
      const auto number=[&]() {return std::stod(tokens.at(index++));};
      const auto integer=[&]() {return std::stoull(tokens.at(index++));};
      MpcFrameDiagnostics f;
      f.frame_id=integer(); f.config.horizon=integer(); f.config.dt=number();
      f.config.delay=number(); f.config.bullet_speed=number(); f.config.gravity=number();
      f.config.mode=integer()?AimReferenceMode::LineOfSight:AimReferenceMode::Ballistic;
      f.message_age=number(); f.tracking=integer(); f.target.armors_num=integer();
      f.target.x=number(); f.target.y=number(); f.target.z=number();
      f.target.vx=number(); f.target.vy=number(); f.target.vz=number();
      f.target.yaw=number(); f.target.v_yaw=number();
      f.target.radius_1=number(); f.target.radius_2=number(); f.target.dz=number();
      f.policy.limits.yaw_speed=number(); f.policy.limits.pitch_speed=number();
      f.policy.limits.yaw_acc=number(); f.policy.limits.pitch_acc=number();
      f.weights.angle=number(); f.weights.speed=number();
      f.weights.acceleration=number(); f.weights.acceleration_delta=number();
      f.policy.ttl_ms=integer(); f.policy.transport_age_ms=integer();
      f.policy.pitch_min=number(); f.policy.pitch_max=number();
      f.policy.target_timeout_ms=number(); f.elapsed_ms=number();
      f.wire.sequence=static_cast<std::uint16_t>(integer());
      f.wire.host_ms=static_cast<std::uint32_t>(integer());
      if (index!=tokens.size()) {throw std::invalid_argument("extra replay columns");}
      f.reason="no_tracking_target";
      validate_world_policy(f.policy,"world");
      MpcPlanner planner(f.config.horizon,f.config.dt,f.policy.limits,f.weights);
      try {
        if (f.tracking && (f.target.armors_num==2 || f.target.armors_num==3 || f.target.armors_num==4)) {
          const auto error=target_age_error(f.message_age,f.policy);
          if (!error.empty()) {throw std::domain_error(error);}
          f.reference=build_reference_window(f.target,f.message_age,f.config,&f.trace);
          f.plan=planner.solve(f.reference); f.plan_ready=true;
          f.wire.valid=true;
          f.wire.yaw=static_cast<float>(f.plan.yaw); f.wire.pitch=static_cast<float>(f.plan.pitch);
          f.wire.yaw_speed=static_cast<float>(f.plan.yaw_speed);
          f.wire.pitch_speed=static_cast<float>(f.plan.pitch_speed);
          f.wire.yaw_acc=static_cast<float>(f.plan.yaw_acc);
          f.wire.pitch_acc=static_cast<float>(f.plan.pitch_acc);
          f.reason=f.config.mode==AimReferenceMode::LineOfSight?
            "ok_line_of_sight_world_pitch":"ok_world_pitch";
        } else if (f.tracking) {f.reason="invalid_armor_count";}
      } catch (const std::logic_error & ex) {revoke_trajectory(f.wire); f.reason=ex.what();}
      const auto error=finalize_world_trajectory(f.wire,f.policy,f.elapsed_ms);
      if (!error.empty()) {f.reason=error;}
      const auto bytes=pack_trajectory(f.wire);
      f.wire_bytes.assign(bytes.begin(),bytes.end());
      std::cout<<frame_json(f)<<'\n';
    } catch (const std::exception & ex) {std::cerr<<ex.what()<<'\n'; return 1;}
  }
}
