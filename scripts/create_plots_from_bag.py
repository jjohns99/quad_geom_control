import sys
import numpy as np
import matplotlib.pyplot as plt
from bagpy import bagreader
import pandas as pd
from so3 import *
from mpl_toolkits import mplot3d

def main():
  bag_name = sys.argv[1]
  br = bagreader(bag_name)

  pose_csv = pd.read_csv(br.message_by_topic('/odom/'))
  traj_csv = pd.read_csv(br.message_by_topic('/traj_state/'))
  cmd_csv = pd.read_csv(br.message_by_topic('/output_raw/'))

  min_time = 25
  max_time = 35

  t_pose = pose_csv['Time'].to_numpy()
  time_offset = min(t_pose)
  t_pose = t_pose - time_offset
  
  min_ind = np.argmin(abs(t_pose - min_time))
  max_ind = np.argmin(abs(t_pose - max_time))
  
  t_pose = t_pose[min_ind:max_ind]

  pos_x = pose_csv['pose.pose.position.x'].to_numpy()[min_ind:max_ind]
  pos_y = pose_csv['pose.pose.position.y'].to_numpy()[min_ind:max_ind]
  pos_z = pose_csv['pose.pose.position.z'].to_numpy()[min_ind:max_ind]

  quat_w = pose_csv['pose.pose.orientation.w'].to_numpy()[min_ind:max_ind]
  quat_x = pose_csv['pose.pose.orientation.x'].to_numpy()[min_ind:max_ind]
  quat_y = pose_csv['pose.pose.orientation.y'].to_numpy()[min_ind:max_ind]
  quat_z = pose_csv['pose.pose.orientation.z'].to_numpy()[min_ind:max_ind]

  print(quat_w.shape)

  qs = [np.array([[quat_w[i],quat_x[i],quat_y[i],quat_z[i]]]) for i in range(quat_w.shape[0])]

  euler = np.zeros((len(qs),3))
  for i,q in enumerate(qs):
    euler[i,:] = np.degrees(Quat2Euler(q).T)
  phi = euler[:,0]
  theta = euler[:,1]
  psi = euler[:,2]


  t_traj = traj_csv['Time'].to_numpy()
  t_traj = t_traj - time_offset

  min_ind_traj = np.argmin(abs(t_traj - min_time))
  max_ind_traj = np.argmin(abs(t_traj - max_time))

  t_traj = t_traj[min_ind_traj:max_ind_traj]
  traj_x = traj_csv['pd.x'].to_numpy()[min_ind_traj:max_ind_traj]
  traj_y = traj_csv['pd.y'].to_numpy()[min_ind_traj:max_ind_traj]
  traj_z = traj_csv['pd.z'].to_numpy()[min_ind_traj:max_ind_traj]

  # grab outputs
  t_cmd = cmd_csv['Time'].to_numpy()
  t_cmd = t_cmd - time_offset

  min_ind_cmd = np.argmin(abs(t_cmd - min_time))
  max_ind_cmd = np.argmin(abs(t_cmd - max_time))

  t_cmd = t_cmd[min_ind_cmd:max_ind_cmd]
  rot_0 = cmd_csv['values_0'][min_ind_cmd:max_ind_cmd]
  rot_1 = cmd_csv['values_1'][min_ind_cmd:max_ind_cmd]
  rot_2 = cmd_csv['values_2'][min_ind_cmd:max_ind_cmd]
  rot_3 = cmd_csv['values_3'][min_ind_cmd:max_ind_cmd]

  fig, ax = plt.subplots(6, 1)
  ax[0].set_title("Hardware Circles Trajectory")

  ax[0].plot(t_pose, pos_x)
  ax[0].plot(t_traj, traj_x)
  ax[0].set_ylabel("px (m)", fontsize=8)
  ax[1].plot(t_pose, pos_y)
  ax[1].plot(t_traj, traj_y)
  ax[1].set_ylabel("py (m)", fontsize=8)
  ax[2].plot(t_pose, pos_z)
  ax[2].plot(t_traj, traj_z)
  ax[2].set_ylabel("pz (m)", fontsize=8)

  ax[3].plot(t_pose, phi)
  ax[3].set_ylabel("roll (deg)", fontsize=8)
  ax[4].plot(t_pose, theta)
  ax[4].set_ylabel("pitch (deg)", fontsize=8)
  ax[5].plot(t_pose, psi)
  ax[5].plot(min_time,0)
  ax[5].set_ylabel("yaw (deg)", fontsize=8)
  ax[5].set_xlabel("time (seconds)")
  ax[5].legend(["actual", "desired"], loc="lower right")

  plt.savefig("hardware_flip_loop.png", bbox_inches='tight', dpi=300)


  # fig, ax = plt.subplots(4, 1)
  # ax[0].plot(t_cmd, rot_0)
  # ax[1].plot(t_cmd, rot_1)
  # ax[2].plot(t_cmd, rot_2)
  # ax[3].plot(t_cmd, rot_3)


  # fig, ax = plt.subplots(6,1)
  # ax[0].plot(t_pose, pos_x)
  # ax[0].plot(t_traj, traj_x)
  # ax[0].title("x")

  # plt.figure()
  # plt.plot(t_pose, pos_y)
  # plt.plot(t_traj, traj_y)
  # plt.title("y")

  # plt.figure()
  # plt.plot(t_pose, -pos_z)
  # plt.plot(t_traj, -traj_z)
  # plt.title("-z")

  # plt.figure()
  # plt.plot(pos_x, pos_y)
  # plt.plot(traj_x, traj_y)
  # plt.title("xy")

  # plt.figure()
  # plt.plot(pos_y, -pos_z)
  # plt.plot(traj_y, -traj_z)
  # plt.title("yz")

  # plt.figure()
  # ax = plt.axes(projection='3d')
  # ax.plot3D(pos_x, pos_y, -pos_z)
  # ax.plot3D(traj_x, traj_y, -traj_z)
  # ax.set_xlabel("x (m)")
  # ax.set_ylabel("y (m)")
  # ax.set_zlabel("z (m)")

  plt.show()

if __name__=="__main__":
  main()