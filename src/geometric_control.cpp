#include "geometric_control.h"

using namespace Eigen;

using Vec3 = Vector3d;
using Vec9 = Matrix<double, 9, 1>;
using Mat3 = Matrix3d;
using Mat6 = Matrix<double, 6, 6>;

namespace geom_ctrl
{

GeometricControl::GeometricControl(const GeomCtrlParams &params) : 
  params_{std::move(params)},
  p_err_int_{Vec3::Zero()},
  p_err_prev_{Vec3::Zero()}
{}

Outputs GeometricControl::update(const State &state, const TrajectoryState &traj_state, double dt)
{
  // compute error for linear controller
  Vec3 p_err = (Vec3() << state.p - traj_state.pd).finished();

  p_err_int_ += dt/2.0 * (p_err + p_err_prev_);
  p_err_prev_ = p_err;

  Vec9 traj_err = (Vec9() << p_err, state.v - traj_state.pd_dot, p_err_int_).finished();

  // set up desired heading vector
  Vec3 sd = (Vec3() << std::cos(traj_state.psid), std::sin(traj_state.psid), 0.0).finished();
  Vec3 sd_dot = traj_state.psid_dot * (Vec3() << -std::sin(traj_state.psid), std::cos(traj_state.psid), 0.0).finished();

  // compute desired force vector using linear controller (gains computed offline with LQR)
  Vec3 e3 = (Vec3() << 0.0, 0.0, 1.0).finished();
  Vec3 f = -params_.Kp * traj_err + params_.m*(params_.g*e3 - traj_state.pd_ddot);

  double thrust = f.norm();

  // find desired rotation and derivatives
  Vec3 k_d = f/thrust;
  Vec3 kxs = k_d.cross(sd);
  Vec3 j_d = kxs/kxs.norm();
  Vec3 i_d = j_d.cross(k_d);

  Mat3 R_d;
  R_d.col(0) = i_d;
  R_d.col(1) = j_d;
  R_d.col(2) = k_d;

  Matrix<double, 9, 9> Ap = Matrix<double, 9, 9>::Zero();
  Ap.block<3,3>(0,3).setIdentity();
  Ap.bottomLeftCorner(3,3).setIdentity();
  Matrix<double, 9, 3> Bp = Matrix<double, 9, 3>::Zero();
  Bp.block<3,3>(3,0) = -1.0/params_.m * Mat3::Identity();

  Vec3 k_d_dot = utils::projection(k_d) / thrust * (-params_.m*traj_state.pd_dddot - params_.Kp*(Ap - Bp*params_.Kp)*traj_err);
  Vec3 j_d_dot = utils::projection(j_d) / kxs.norm() * (k_d.cross(sd_dot) + k_d_dot.cross(sd));
  Vec3 i_d_dot = j_d.cross(k_d_dot) + j_d_dot.cross(k_d);

  Mat3 R_d_dot;
  R_d_dot.col(0) = i_d_dot;
  R_d_dot.col(1) = j_d_dot;
  R_d_dot.col(2) = k_d_dot;
  
  // find desired angular velocity
  Vec3 om_d = utils::vee(R_d.transpose() * R_d_dot);

  Mat3 R_db = state.R.transpose() * R_d;
  Vec3 r_err = utils::Log(R_db);

  // compute angular velocity command using geometric controller
  Vec3 om_c = R_db * om_d + utils::J_l(r_err) * params_.Kr * r_err;

  Outputs out;
  out.omega_c = om_c;
  out.throttle = std::min(thrust/params_.max_thrust, 1.0);

  return out;
}

void GeometricControl::reset_integrators()
{
  p_err_int_ = Vec3::Zero();
}

} // namespace geom_ctrl