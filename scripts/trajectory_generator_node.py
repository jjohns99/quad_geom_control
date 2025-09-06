#!/usr/bin/env python3

import numpy as np
import rospy
from std_srvs.srv import Trigger, TriggerResponse
from rosflight_msgs.msg import Status
from nav_msgs.msg import Odometry
from geom_ctrl.msg import TrajCmd
from trajectory_generator import DesiredState, TrajectoryGenerator

class TrajectoryGeneratorNode:
  def __init__(self):

    rospy.Subscriber("estimate", Odometry, self.state_callback, queue_size=1)
    rospy.Subscriber("status", Status, self.status_callback, queue_size=1)

    self.traj_pub = rospy.Publisher("traj_state", TrajCmd, queue_size=1)

    self.start_traj_srv = rospy.Service("start_trajectory", Trigger, self.start_traj_callback)
    self.send_home_srv = rospy.Service("send_home", Trigger, self.send_home_callback)

    self.armed = False
    self.go_home = False
    self.trajectory_started = False

    self.trajectory_generator = TrajectoryGenerator()
    self.setup_traj_gen()

  def setup_traj_gen(self):
    ns = rospy.get_namespace() + "/traj/"
    traj_type = rospy.get_param(ns+'traj_type')
    heading_type = rospy.get_param(ns+'heading_type')
    self.home = np.array([rospy.get_param(ns+'home')]).T
    
    if traj_type == 0: #waypoints
      waypoint_list = rospy.get_param(ns+'waypoints')
      waypoints = [np.array([waypoint_list[3*i:3*i+3]]).T for i in range(len(waypoint_list)//3)]
      min_waypoint_dist = rospy.get_param(ns+'min_waypoint_dist')
      cycle = rospy.get_param(ns+'cycle')

      self.trajectory_generator.create_waypoint_traj(waypoints, min_waypoint_dist, cycle=cycle)

    elif traj_type == 1: #sinusoidal
      amplitude = np.array([rospy.get_param(ns+'amplitude')]).T
      frequency = np.array([rospy.get_param(ns+'frequency')]).T
      phase = np.array([rospy.get_param(ns+'phase')]).T
      offset = np.array([rospy.get_param(ns+'offset')]).T
      
      self.trajectory_generator.create_sin_traj(frequency, amplitude, phase, offset, heading_type)

    elif traj_type == 2: #bspline
      knots = np.array(rospy.get_param(ns+'knots'))
      coeffs_list = rospy.get_param(ns+'coeffs')
      coeffs = np.array(coeffs_list).reshape((len(coeffs_list)//2, 2)).T
      degree = rospy.get_param(ns+'degree')

      self.trajectory_generator.create_bspline_traj(degree, knots, coeffs, heading_type)
    
    else:
      rospy.logfatal("Unknown trajectory type!")

  def run(self):
    rospy.spin()

  def status_callback(self, msg):
    self.armed = msg.armed

  def state_callback(self, msg):
    if not self.armed or not (self.trajectory_started or self.go_home):
      return

    if self.go_home:
      desired_state = DesiredState(self.home, np.zeros((3,1)), np.zeros((3,1)), np.zeros((3,1)), 0.0, 0.0)
    
    else:
      t = rospy.get_time() - self.start_time

      pos = msg.pose.pose.position
      self.pos = np.array([[pos.x, pos.y, pos.z]]).T

      desired_state = self.trajectory_generator.get_state(t, self.pos)

    traj_cmd = TrajCmd()
    traj_cmd.pd.x = desired_state.pd.item(0)
    traj_cmd.pd.y = desired_state.pd.item(1)
    traj_cmd.pd.z = desired_state.pd.item(2)

    traj_cmd.pd_dot.x = desired_state.pd_dot.item(0)
    traj_cmd.pd_dot.y = desired_state.pd_dot.item(1)
    traj_cmd.pd_dot.z = desired_state.pd_dot.item(2)

    traj_cmd.pd_ddot.x = desired_state.pd_ddot.item(0)
    traj_cmd.pd_ddot.y = desired_state.pd_ddot.item(1)
    traj_cmd.pd_ddot.z = desired_state.pd_ddot.item(2)

    traj_cmd.pd_dddot.x = desired_state.pd_dddot.item(0)
    traj_cmd.pd_dddot.y = desired_state.pd_dddot.item(1)
    traj_cmd.pd_dddot.z = desired_state.pd_dddot.item(2)

    traj_cmd.psid = desired_state.psid
    traj_cmd.psid_dot = desired_state.psid_dot

    self.traj_pub.publish(traj_cmd)

  def start_traj_callback(self, request):
    if not self.armed:
      return TriggerResponse(success=False, message="FC not armed!")

    self.start_time = rospy.get_time()
    self.trajectory_started = True
    self.go_home = False
    return TriggerResponse(success=True)

  def send_home_callback(self, request):
    if not self.armed:
      return TriggerResponse(success=False, message="FC not armed!")

    self.go_home = True
    self.trajectory_started = False
    return TriggerResponse(success=True)


if __name__ == '__main__':
    rospy.init_node('trajectory_generator', anonymous=True)
    try:
        ros_node = TrajectoryGeneratorNode()
        ros_node.run()
    except rospy.ROSInterruptException:
        pass
