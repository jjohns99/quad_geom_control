#pragma once

#include "geometric_control.h"
#include "state.h"
// #include "trajectory_generator.h"
#include "trajectory_state.h"
#include "utils.h"

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <ros/ros.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <rosflight_msgs/Command.h>
#include <rosflight_msgs/Status.h>
#include "geom_ctrl/TrajCmd.h"

namespace geom_ctrl
{

class GeometricControlNode
{
public:
  GeometricControlNode();
  ~GeometricControlNode();

private:
  ros::NodeHandle nh_;
  ros::NodeHandle nh_private_;
  ros::Subscriber state_sub_;
  ros::Subscriber status_sub_;
  ros::Subscriber traj_sub_;
  ros::Publisher command_pub_;
  ros::Publisher desired_traj_pub_;

  void state_callback(const nav_msgs::OdometryConstPtr &msg);
  void status_callback(const rosflight_msgs::StatusConstPtr &msg);
  void traj_callback(const geom_ctrl::TrajCmd &msg);

  void setup_controller();
  // void setup_traj_gen();

  void publish_command(const Outputs &command);
  // void publish_traj(const TrajectoryState& traj_state);

  std::unique_ptr<GeometricControl> controller_;
  // std::unique_ptr<TrajectoryGenerator> traj_gen_;

  bool is_armed_;
  bool offboard_control_;

  TrajectoryState last_traj_state_;
  bool traj_initialized_;
  // double traj_start_time_;

  double prev_time_;
};

} // geom_ctrl