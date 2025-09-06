#include "utils.h"

namespace geom_ctrl
{
namespace utils
{

Eigen::Matrix3d projection(Eigen::Vector3d v)
{
  return Eigen::Matrix3d::Identity() - v * v.transpose();
}

Eigen::Matrix3d hat(Eigen::Vector3d theta)
{
  return (Eigen::Matrix3d() << 0.0, -theta(2), theta(1),
                               theta(2), 0.0, -theta(0),
                               -theta(1), theta(0), 0.0).finished();
}

Eigen::Vector3d vee(Eigen::Matrix3d m)
{
  return (Eigen::Vector3d() << m(2,1), m(0,2), m(1,0)).finished();
}

Eigen::Matrix3d log(Eigen::Matrix3d R)
{
  Eigen::Matrix3d om_skew = std::acos((R.trace()-1.0)/2.0)/std::sqrt((3.0-R.trace())*(1.0+R.trace()))*(R-R.transpose());
  if ((om_skew.array() != om_skew.array()).any())
  {
    return Eigen::Matrix3d::Zero();
  }
  return om_skew;
}

Eigen::Vector3d Log(Eigen::Matrix3d R)
{
  // double theta = std::acos((R.trace() - 1.0)/2.0);
  // Eigen::Matrix3d om_skew;

  // Eigen::Vector3d log = (theta * vee(R - R.transpose()))/(2.0 * std::sin(theta));

  // // check if log has nans
  // if ((log.array() != log.array()).any())
  // {
  //   return Eigen::Vector3d::Zero();
  // }
  // return log;
  return vee(log(R));
}

Eigen::Matrix3d J_l(Eigen::Vector3d theta)
{
  double th = theta.norm();
  Eigen::Matrix3d th_skew = hat(theta);
  if (th < 1e-5)
  {
    return Eigen::Matrix3d::Identity();
  }
  return Eigen::Matrix3d::Identity() + (1.0-std::cos(th))/(th*th) * th_skew + (th-std::sin(th))/(th*th*th) * (th_skew*th_skew);
}

Eigen::Matrix3d quat_to_rot(Eigen::Vector4d quat)
{
  double q0 = quat(0);
  Eigen::Vector3d q_bar = quat.tail<3>();
  Eigen::Matrix3d q_bar_hat = hat(q_bar);

  return Eigen::Matrix3d::Identity() + 2.0*q0*q_bar_hat + 2.0*q_bar_hat*q_bar_hat;
}

} // namespace utils
} // namespace geom_ctrl