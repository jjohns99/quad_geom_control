import numpy as np
from scipy.interpolate import BSpline

class DesiredState:
  def __init__(self, pd, pd_dot, pd_ddot, pd_dddot, psid, psid_dot):
    self.pd = pd
    self.pd_dot = pd_dot
    self.pd_ddot = pd_ddot
    self.pd_dddot = pd_dddot
    self.psid = psid
    self.psid_dot = psid_dot

class TrajectoryGenerator:
  def __init__(self):
    pass

  def create_waypoint_traj(self, waypoints, min_waypoint_dist, cycle=False):
    self.type = "waypoints"
    self.waypoints = waypoints
    self.min_waypoint_dist = min_waypoint_dist
    self.cycle_waypoints = cycle
    self.current_waypoint_index = 0

  def create_sin_traj(self, frequency, amplitude, phase, offset, heading_type):
    self.type = "sinusoid"
    self.frequency = frequency
    self.amplitude = amplitude
    self.phase = phase
    self.offset = offset
    self.heading_type = heading_type # 0 for zero heading, 1 for forward

  def create_bspline_traj(self, degree, knots, coeffs, heading_type):
    self.type = "bspline"
    self.knots = knots
    self.x_spline = BSpline(knots, coeffs[0,:], degree)
    self.z_spline = BSpline(knots, coeffs[1,:], degree)
    self.x_derivs = []
    self.z_derivs = []
    for i in range(3):
      self.x_derivs.append(self.x_spline.derivative(i+1))
      self.z_derivs.append(self.z_spline.derivative(i+1))
    self.heading_type = heading_type # 0 for zero heading, 1 for forward

  def get_state(self, t, pos):
    if self.type == "waypoints":
      if np.linalg.norm(self.waypoints[self.current_waypoint_index] - pos) < self.min_waypoint_dist:
        self.current_waypoint_index += 1
        if self.current_waypoint_index >= len(self.waypoints):
          if self.cycle_waypoints:
            self.current_waypoint_index = 0
          else:
            self.current_waypoint_index = len(self.waypoints) - 1
      
      return DesiredState(self.waypoints[self.current_waypoint_index], np.zeros((3,1)), np.zeros((3,1)), np.zeros((3,1)), 0.0, 0.0)


    elif self.type == "sinusoid":
      p = self.amplitude * np.sin(2.0*np.pi*self.frequency*t + self.phase) + self.offset
      p_dot = self.amplitude * (2.0*np.pi*self.frequency) * np.cos(2.0*np.pi*self.frequency*t + self.phase)
      p_ddot = -self.amplitude * (2.0*np.pi*self.frequency)**2 * np.sin(2.0*np.pi*self.frequency*t + self.phase)
      p_dddot = -self.amplitude * (2.0*np.pi*self.frequency)**3 * np.cos(2.0*np.pi*self.frequency*t + self.phase)

      if self.heading_type == 0:
        psi = 0.0
        psi_dot = 0.0
      elif self.heading_type == 1:
        vx = p_dot.item(0)
        vy = p_dot.item(1)
        ax = p_ddot.item(0)
        ay = p_ddot.item(1)
        psi = np.arctan2(vy, vx)
        if (vx**2 + vy**2) == 0:
          psi_dot = 0.0
        else:
          psi_dot = (vx*ay + vy*ax)/(vx**2 + vy**2)

      return DesiredState(p, p_dot, p_ddot, p_dddot, psi, psi_dot)

    elif self.type == "bspline":
      if t > self.knots[-1]:
        # p = np.array([[self.x_spline(self.knots[-1]).item(0), 0.0, self.z_spline(self.knots[-1]).item(0)]]).T
        p = np.array([[0.0, self.x_spline(self.knots[-1]).item(0), self.z_spline(self.knots[-1]).item(0)]]).T
        derivs = []
        for i in range(3):
          derivs.append(np.zeros((3,1)))
      else:
        # p = np.array([[self.x_spline(t).item(0), 0.0, self.z_spline(t).item(0)]]).T
        p = np.array([[0.0, self.x_spline(t).item(0), self.z_spline(t).item(0)]]).T
        derivs = []
        for i in range(3):
          # derivs.append(np.array([[self.x_derivs[i](t).item(0), 0.0, self.z_derivs[i](t).item(0)]]).T)
          derivs.append(np.array([[0.0, self.x_derivs[i](t).item(0), self.z_derivs[i](t).item(0)]]).T)

      if self.heading_type == 0:
        psi = 0.0
        psi_dot = 0.0
      elif self.heading_type == 1:
        vx = p_dot.item(0)
        vy = p_dot.item(1)
        ax = p_ddot.item(0)
        ay = p_ddot.item(1)
        psi = np.arctan2(vy, vx)
        if (vx**2 + vy**2) == 0:
          psi_dot = 0.0
        else:
          psi_dot = (vx*ay + vy*ax)/(vx**2 + vy**2)

      return DesiredState(p, derivs[0], derivs[1], derivs[2], psi, psi_dot)
