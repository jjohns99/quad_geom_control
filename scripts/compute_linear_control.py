# This script is for computing the LQR gain matrix Kp.
# Set the parameters as needed, then run the script
# and copy and paste the gain matrix into your yaml file
# TODO: make this process more automated (or do online)

import numpy as np
import control

def main():
  m = 0.527 # mass of the aircraft

  Ap = np.block([[np.zeros((3,3)), np.eye(3), np.zeros((3,3))], [np.zeros((3,3)), np.zeros((3,3)), np.zeros((3,3))], [np.eye(3), np.zeros((3,3)), np.zeros((3,3))]])
  Bp = np.vstack([np.zeros((3,3)), -1.0/m*np.eye(3), np.zeros((3,3))])

  # aggressive, sim
  # Qp = np.diag([2.0, 2.0, 2.0, 1.0, 1.0, 1.0, 0.01, 0.01, 0.1])
  # Rp = np.diag([0.1, 0.1, 0.6])

  # not very aggressive, hw
  Qp = np.diag([0.5, 0.5, 0.5, 0.2, 0.2, 0.2, 0.1, 0.1, 0.1])
  Rp = np.diag([0.1, 0.1, 0.3])

  Kp, _, _ = control.lqr(Ap, Bp, Qp, Rp)

  print("Mass: ", m)
  print("Copy and paste this to your yaml file:")
  print("Kp: ", Kp.flatten().tolist())


if __name__ == "__main__":
  main()