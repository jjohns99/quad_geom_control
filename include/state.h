#pragma once

#include <Eigen/Dense>

namespace geom_ctrl
{

// The state of the quadrotor used in the controller.
// Doesn't include angular velocity because it is assumed
// to be achieved instantaneously by the flight controller
struct State
{
  // position of the body frame w.r.t. the inertial frame, 
  // expressed in the inertial frame
  Eigen::Vector3d p = Eigen::Vector3d::Zero();

  // rotation from body frame to inertial frame
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

  // velocity of body frame wrt inertial frame,
  // exptressed in inertial frame
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
};

// The output of the geometric controller
struct Outputs
{
  // commanded angular rate (body wrt inertial expressed in inertial)
  Eigen::Vector3d omega_c = Eigen::Vector3d::Zero();

  // average rotor throttle
  double throttle = 0.0;
};

} // namespace geom_ctrl
