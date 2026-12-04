#ifndef RM_AUTO_AIM_CORE__PNP_SOLVER_HPP_
#define RM_AUTO_AIM_CORE__PNP_SOLVER_HPP_

#include "rm_auto_aim_core/types.hpp"

namespace rm_auto_aim_core
{

class PnpSolver
{
public:
  PnpSolver(
    CameraCalibration camera, Transform3d gimbal_from_camera, Transform3d world_from_gimbal,
    ArmorGeometry small_armor, ArmorGeometry large_armor, PnpConfig config = {});

  PnpResult solve(const PnpObservation & observation) const;

private:
  CameraCalibration camera_;
  Transform3d gimbal_from_camera_;
  Transform3d world_from_gimbal_;
  ArmorGeometry small_armor_;
  ArmorGeometry large_armor_;
  PnpConfig config_;
};

}  // namespace rm_auto_aim_core

#endif  // RM_AUTO_AIM_CORE__PNP_SOLVER_HPP_
