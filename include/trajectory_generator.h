#pragma once

#include <cmath>
#include <vector>
#include <Eigen/Dense>
#include "state.h"
#include "trajectory_state.h"

namespace geom_ctrl
{

enum TrajType
{
  WAYPOINT = 0,
  SINUSOIDAL = 1,
  BSPLINE = 2
};

enum HeadingType
{
  FORWARD = 0,
  ZERO = 1
};

struct TrajGenParams
{
  TrajType traj_type;

  HeadingType heading_type;

  // parameters for waypoint trajectory
  // only used if type == WAYPOINT
  std::vector<Eigen::Vector3d> waypoints;
  double min_waypoint_dist = 0.0;

  // parameters for sinusoidal trajectory
  // only used if traj_type == SINUSOIDAL
  Eigen::Vector3d frequency = Eigen::Vector3d::Zero();
  Eigen::Vector3d amplitude = Eigen::Vector3d::Zero();
  Eigen::Vector3d phase = Eigen::Vector3d::Zero();
  Eigen::Vector3d offset = Eigen::Vector3d::Zero();

  // TODO: add support for bsplines
};

class TrajectoryGenerator
{
public:
  TrajectoryGenerator(const TrajGenParams &params);

  void get_desired_state(const State &current_state, TrajectoryState &traj_state, double t);
  
private:
  TrajGenParams params_;

  int current_waypoint_index_;
};

} // namespace geom_ctrl
