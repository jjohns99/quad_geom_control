#include "geometric_control_node.h"

namespace geom_ctrl
{

GeometricControlNode::GeometricControlNode() :
  nh_(),
  nh_private_("~"),
  is_armed_(false),
  traj_initialized_(false)
  // traj_start_time_(-1.0)
{
  state_sub_ = nh_.subscribe("estimate", 1, &GeometricControlNode::state_callback, this);
  status_sub_ = nh_.subscribe("status", 1, &GeometricControlNode::status_callback, this);
  traj_sub_ = nh_.subscribe("traj_state", 1, &GeometricControlNode::traj_callback, this);
  command_pub_ = nh_.advertise<rosflight_msgs::Command>("command", 1);
  // desired_traj_pub_ = nh_.advertise<geometry_msgs::Vector3Stamped>("desired_traj", 1);

  setup_controller();
  // setup_traj_gen();
}

void GeometricControlNode::setup_controller()
{
  GeomCtrlParams control_params;

  std::string ns = ros::this_node::getNamespace();
  nh_private_.param<double>(ns+"/quad/g", control_params.g, 9.81);
  nh_private_.param<double>(ns+"/quad/m", control_params.m, 1.0);
  nh_private_.param<double>(ns+"/quad/max_thrust", control_params.max_thrust, 20.0);

  bool use_integrator = true;
  nh_private_.param<bool>(ns+"/ctrl/use_integrator", use_integrator, true);

  std::vector<double> linear_gain_list;
  if (!nh_private_.getParam(ns+"/ctrl/Kp", linear_gain_list))
  {
    ROS_FATAL("Failed to retrieve Kp matrix!");
  }
  control_params.Kp = Eigen::Map<Eigen::Matrix<double, 3, 9, Eigen::RowMajor>>(linear_gain_list.data());

  if (!use_integrator)
  {
    control_params.Kp.block<3,3>(0,6).setZero();
  }

  std::vector<double> geom_gain_list;
  if (!nh_private_.getParam(ns+"/ctrl/Kr", geom_gain_list))
  {
    ROS_FATAL("Failed to retrieve Kr matrix!");
  }
  control_params.Kr = Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(geom_gain_list.data());

  controller_ = std::make_unique<GeometricControl>(control_params);
}

// void GeometricControlNode::setup_traj_gen()
// {
//   TrajGenParams traj_params;

//   int traj_type, heading_type;
//   nh_private_.param<int>(ns+"/traj/traj_type", traj_type, 0);
//   nh_private_.param<int>(ns+"/traj/heading_type", heading_type, 0);
//   traj_params.traj_type = static_cast<TrajType>(traj_type);
//   traj_params.heading_type = static_cast<HeadingType>(heading_type);

//   if (traj_params.traj_type == TrajType::WAYPOINT)
//   {
//     std::vector<double> waypoint_data;
//     if (!nh_private_.getParam(ns+"/traj/waypoints", waypoint_data))
//     {
//       ROS_FATAL("Waypoint traj specified but can't find waypoints!");
//     }

//     traj_params.waypoints.clear();
//     for (size_t i = 0; i < waypoint_data.size() / 3; ++i)
//     {
//       traj_params.waypoints.push_back((Eigen::Vector3d() << waypoint_data[3*i], 
//                                                             waypoint_data[3*i+1], 
//                                                             waypoint_data[3*i+2]).finished());
//     }

//     nh_private_.param<double>(ns+"/traj/min_waypoint_dist", traj_params.min_waypoint_dist, 0.2);
//   }

//   else if (traj_params.traj_type == TrajType::SINUSOIDAL)
//   {
//     std::vector<double> amplitude_list;
//     if (!nh_private_.getParam(ns+"/traj/amplitude", amplitude_list))
//     {
//       ROS_FATAL("Sin traj specified but can't find amplitude!");
//     }
//     traj_params.amplitude = Eigen::Map<Eigen::Vector3d>(amplitude_list.data());

//     std::vector<double> frequency_list;
//     if (!nh_private_.getParam(ns+"/traj/frequency", frequency_list))
//     {
//       ROS_FATAL("Sin traj specified but can't find frequency!");
//     }
//     traj_params.frequency = Eigen::Map<Eigen::Vector3d>(frequency_list.data());

//     std::vector<double> phase_list;
//     if (!nh_private_.getParam(ns+"/traj/phase", phase_list))
//     {
//       ROS_FATAL("Sin traj specified but can't find phase!");
//     }
//     traj_params.phase = Eigen::Map<Eigen::Vector3d>(phase_list.data());

//     std::vector<double> offset_list;
//     if (!nh_private_.getParam(ns+"/traj/offset", offset_list))
//     {
//       ROS_FATAL("Sin traj specified but can't find offset!");
//     }
//     traj_params.offset = Eigen::Map<Eigen::Vector3d>(offset_list.data());
//   }

//   else if (traj_params.traj_type == TrajType::BSPLINE)
//   {
//     //TODO
//   }

//   traj_gen_ = std::make_unique<TrajectoryGenerator>(traj_params);
// }

void GeometricControlNode::state_callback(const nav_msgs::OdometryConstPtr &msg)
{
  if (!is_armed_ || !traj_initialized_)
  {
    return;
  }

  State current_state;
  current_state.p = (Eigen::Vector3d() << msg->pose.pose.position.x,
                                          msg->pose.pose.position.y,
                                          msg->pose.pose.position.z).finished();

  Eigen::Vector4d quat = (Eigen::Vector4d() << msg->pose.pose.orientation.w,
                                               msg->pose.pose.orientation.x,
                                               msg->pose.pose.orientation.y,
                                               msg->pose.pose.orientation.z).finished();

  current_state.R = utils::quat_to_rot(quat);

  current_state.v = current_state.R * (Eigen::Vector3d() << msg->twist.twist.linear.x,
                                                            msg->twist.twist.linear.y,
                                                            msg->twist.twist.linear.z).finished();

  // double now = msg->header.stamp.toSec();
  // if (!traj_initialized_)
  // {
  //   traj_start_time_ = now;
  //   traj_initialized_ = true;
  // }

  // double trajectory_time = now - traj_start_time_;

  // TrajectoryState desired_state;
  // traj_gen_->get_desired_state(current_state, desired_state, trajectory_time);

  double time = ros::Time::now().toSec();
  Outputs out = controller_->update(current_state, last_traj_state_, time - prev_time_);
  prev_time_ = time;

  publish_command(out);
  // publish_traj(desired_state);
}

void GeometricControlNode::status_callback(const rosflight_msgs::StatusConstPtr &msg)
{
  // reset the integrators whenever the quad is armed or rosflight returns to offboard control
  if ((!is_armed_ && msg->armed) || (!offboard_control_ && msg->offboard))
  {
    controller_->reset_integrators();
  }
  is_armed_ = msg->armed;
  offboard_control_ = msg->offboard;
}

void GeometricControlNode::traj_callback(const geom_ctrl::TrajCmd &msg)
{
  last_traj_state_.pd = (Eigen::Vector3d() << msg.pd.x, msg.pd.y, msg.pd.z).finished();
  last_traj_state_.pd_dot = (Eigen::Vector3d() << msg.pd_dot.x, msg.pd_dot.y, msg.pd_dot.z).finished();
  last_traj_state_.pd_ddot = (Eigen::Vector3d() << msg.pd_ddot.x, msg.pd_ddot.y, msg.pd_ddot.z).finished();
  last_traj_state_.pd_dddot = (Eigen::Vector3d() << msg.pd_dddot.x, msg.pd_dddot.y, msg.pd_dddot.z).finished();
  last_traj_state_.psid = msg.psid;
  last_traj_state_.psid_dot = msg.psid_dot;

  if (!traj_initialized_)
  {
    traj_initialized_ = true;
  }
}

void GeometricControlNode::publish_command(const Outputs &command)
{
  rosflight_msgs::Command msg;
  msg.header.stamp = ros::Time::now();
  msg.mode = rosflight_msgs::Command::MODE_ROLLRATE_PITCHRATE_YAWRATE_THROTTLE;
  msg.ignore = rosflight_msgs::Command::IGNORE_NONE;
  msg.x = command.omega_c(0);
  msg.y = command.omega_c(1);
  msg.z = command.omega_c(2);
  msg.F = command.throttle;

  command_pub_.publish(msg);
}

// void GeometricControlNode::publish_traj(const TrajectoryState &traj_state)
// {
//   geometry_msgs::Vector3Stamped msg;
//   msg.header.stamp = ros::Time::now();
//   msg.vector.x = traj_state.pd(0);
//   msg.vector.y = traj_state.pd(1);
//   msg.vector.z = traj_state.pd(2);

//   desired_traj_pub_.publish(msg);
// }

} // namespace geom_ctrl



int main(int argc, char **argv)
{
  ros::init(argc, argv, "geometric_controller");
  geom_ctrl::GeometricControlNode *ctrl = new geom_ctrl::GeometricControlNode();

  ros::spin();

  return 0;
}