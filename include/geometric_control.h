#pragma once

#include <Eigen/Dense>
#include "state.h"
#include "trajectory_state.h"
#include "utils.h"

namespace geom_ctrl 
{

struct GeomCtrlParams
{
  // gravity
  double g = 9.81;

  // mass
  double m = 0.0;

  // max total thrust the rotors can produce
  double max_thrust = 0.0;

  // linear controller gains (solved beforehand with LQR)
  Eigen::Matrix<double, 3, 9> Kp = Eigen::Matrix<double, 3, 9>::Zero();

  // rotation gains (used in geometric controller)
  Eigen::Matrix3d Kr = Eigen::Matrix3d::Zero();
};


class GeometricControl 
{
public:
  GeometricControl(const GeomCtrlParams &params);

  Outputs update(const State &current_state, const TrajectoryState &traj_state, double dt);

  void reset_integrators();

private:
  GeomCtrlParams params_;

  Eigen::Vector3d p_err_int_;
  Eigen::Vector3d p_err_prev_;
};

} // namespace geom_ctrl
