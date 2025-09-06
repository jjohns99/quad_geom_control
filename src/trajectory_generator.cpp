#include "trajectory_generator.h"

using namespace Eigen;

using Vec3 = Vector3d;

namespace geom_ctrl
{

TrajectoryGenerator::TrajectoryGenerator(const TrajGenParams &params) : 
  params_{std::move(params)}, current_waypoint_index_{0}
{}

void TrajectoryGenerator::get_desired_state(const State &current_state, TrajectoryState &traj_state, double t)
{
  if (params_.traj_type == TrajType::WAYPOINT)
  {
    double dist_from_waypoint = (current_state.p - params_.waypoints[current_waypoint_index_]).norm();
    if (dist_from_waypoint < params_.min_waypoint_dist)
    {
      if (current_waypoint_index_ < params_.waypoints.size())
        current_waypoint_index_++;
    }

    traj_state.pd = params_.waypoints[current_waypoint_index_];
    traj_state.pd_dot = Vec3::Zero();
    traj_state.pd_ddot = Vec3::Zero();
    traj_state.pd_dddot = Vec3::Zero();

    traj_state.psid = 0.0;
    traj_state.psid_dot = 0.0;
    // TODO: add support for heading_type == FORWARD
  }

  else if (params_.traj_type == TrajType::SINUSOIDAL)
  {
    traj_state.pd = params_.amplitude.cwiseProduct(Eigen::sin((2.0*M_PI*params_.frequency*t + params_.phase).array()).matrix()) + params_.offset;
    traj_state.pd_dot = params_.amplitude.cwiseProduct(2.0*M_PI*params_.frequency.cwiseProduct(Eigen::cos((2.0*M_PI*params_.frequency*t + params_.phase).array()).matrix()));
    traj_state.pd_ddot = -params_.amplitude.cwiseProduct(Eigen::square((2.0*M_PI*params_.frequency).array()).matrix().cwiseProduct(Eigen::sin((2.0*M_PI*params_.frequency*t + params_.phase).array()).matrix()));
    traj_state.pd_dddot = -params_.amplitude.cwiseProduct(Eigen::cube((2.0*M_PI*params_.frequency).array()).matrix().cwiseProduct(Eigen::cos((2.0*M_PI*params_.frequency*t + params_.phase).array()).matrix()));

    if (params_.heading_type == HeadingType::FORWARD)
    {
      double vx = traj_state.pd_dot(0);
      double vy = traj_state.pd_dot(1);
      double ax = traj_state.pd_ddot(0);
      double ay = traj_state.pd_ddot(1);
      traj_state.psid = std::atan2(vy, vx);
      traj_state.psid_dot = (vx*ay + vy*ax)/(vx*vx + vy*vy);
    }
    else if (params_.heading_type == HeadingType::ZERO)
    {
      traj_state.psid = 0.0;
      traj_state.psid_dot = 0.0;
    }
  }

  else if (params_.traj_type == TrajType::BSPLINE)
  {
    // TODO
  }
}

}