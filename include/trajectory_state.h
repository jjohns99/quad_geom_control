#pragma once

#include <Eigen/Dense>

namespace geom_ctrl
{

struct TrajectoryState
{
  // position of desired frame wrt inertial frame,
  // expressed in inertial frame
  Eigen::Vector3d pd;

  // desired velocity
  Eigen::Vector3d pd_dot;
  
  // desired acceleration
  Eigen::Vector3d pd_ddot;

  // desired jerk
  Eigen::Vector3d pd_dddot;

  // desired heading (to constrain rotation matrix)
  double psid;

  // desired heading rate
  double psid_dot;
};

} // namespace geom_ctrl
