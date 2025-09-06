#pragma once

#include <Eigen/Dense>
#include <cmath>

namespace geom_ctrl
{
namespace utils
{

// returns projection matrix that projects vector onto v
Eigen::Matrix3d projection(Eigen::Vector3d v);

// hat operator for so(3) (skew symmetric matrix)
Eigen::Matrix3d hat(Eigen::Vector3d theta);

// inverse of hat operator (for so(3))
Eigen::Vector3d vee(Eigen::Matrix3d m);

// Log function for SO(3) -> R3
Eigen::Vector3d Log(Eigen::Matrix3d R);

// Left jacobian for SO(3)
Eigen::Matrix3d J_l(Eigen::Vector3d theta);

// converts a quaternion to a rotation matrix
Eigen::Matrix3d quat_to_rot(Eigen::Vector4d quat);

} // namespace utils
} // namespace geom_ctrl
