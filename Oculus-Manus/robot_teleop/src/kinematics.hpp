#pragma once

// Planar forward kinematics of one robot finger (index, middle, ring, pinky).
//
// Each finger has three revolute joints (mcp, pip, dip) that all rotate about the palm x axis
// (robot_hand.urdf). A positive angle curls the finger toward -y, the palm side. Because every
// axis is x, the finger moves in a plane, and the cumulative angles add:
//   phi1 = q1,  phi2 = q1 + q2,  phi3 = q1 + q2 + q3
//   y = -(L1 sin phi1 + L2 sin phi2 + L3 sin phi3)
//   z =   L1 cos phi1 + L2 cos phi2 + L3 cos phi3
//
// Coordinates are LOCAL to the finger's own knuckle (MCP joint): (y, z) in the palm frame, with
// the MCP at the origin. The x coordinate is constant for a finger with no abduction, so it is
// dropped. Fingers are ordered index, middle, ring, pinky (finger 0..3, knuckle landmarks
// 5, 9, 13, 17).

#include <algorithm>
#include <array>
#include <cmath>

#include <Eigen/Dense>

namespace retarget
{
struct FingerModel
{
  std::array<double, 3> len;      // L1, L2, L3 in metres (proximal, middle, distal)
  std::array<double, 3> lower;    // joint limits in radians (mcp, pip, dip)
  std::array<double, 3> upper;
};

// Constants below are copied from robot_hand.urdf and verified by
// scripts/check_urdf_constants.py.
// L1, L2 are the pip/dip joint offsets; L3 is the distal cylinder length (the tip is its end).
// Keep each definition free of comments: the checker reads the numbers up to the semicolon.
inline const FingerModel kIndex = {
  {{0.05, 0.045, 0.035}}, {{0.0, 0.0, 0.0}}, {{1.57, 1.57, 1.57}}};
inline const FingerModel kMiddle = {
  {{0.055, 0.048, 0.036}}, {{0.0, 0.0, 0.0}}, {{1.57, 1.57, 1.57}}};
inline const FingerModel kRing = {
  {{0.05, 0.045, 0.032}}, {{0.0, 0.0, 0.0}}, {{1.57, 1.57, 1.57}}};
inline const FingerModel kPinky = {
  {{0.045, 0.036, 0.028}}, {{0.0, 0.0, 0.0}}, {{1.57, 1.57, 1.57}}};

inline const std::array<FingerModel, 4> kFingers = {{kIndex, kMiddle, kRing, kPinky}};

// The DIP joint follows the PIP joint: q3 = kDipCoupling * q2 (a human finger cannot bend them
// independently). Used by the IK so that a 2-D fingertip target has a unique answer.
inline constexpr double kDipCoupling = 2.0 / 3.0;

inline double totalLength(const FingerModel & m)
{
  return m.len[0] + m.len[1] + m.len[2];
}

// u = (q1, q2)  ->  q = (q1, q2, coupling * q2)
inline Eigen::Vector3d coupledJoints(const Eigen::Vector2d & u, double coupling = kDipCoupling)
{
  return Eigen::Vector3d(u[0], u[1], coupling * u[1]);
}

inline Eigen::Vector3d clampToLimits(const FingerModel & m, const Eigen::Vector3d & q)
{
  Eigen::Vector3d out;
  for (int k = 0; k < 3; ++k) {
    out[k] = std::clamp(q[k], m.lower[k], m.upper[k]);
  }
  return out;
}

// Fingertip position (y, z) relative to the knuckle, in the palm frame. q = (mcp, pip, dip).
inline Eigen::Vector2d fingerTip(const FingerModel & m, const Eigen::Vector3d & q)
{
  double phi = 0.0;
  Eigen::Vector2d tip = Eigen::Vector2d::Zero();
  for (int k = 0; k < 3; ++k) {
    phi += q[k];
    tip[0] -= m.len[k] * std::sin(phi);
    tip[1] += m.len[k] * std::cos(phi);
  }
  return tip;
}

// d(tip)/d(q): 2x3, rows (y, z), columns (mcp, pip, dip). Joint j moves every link k >= j.
inline Eigen::Matrix<double, 2, 3> fingerJacobian(const FingerModel & m, const Eigen::Vector3d & q)
{
  const double phi[3] = {q[0], q[0] + q[1], q[0] + q[1] + q[2]};
  Eigen::Matrix<double, 2, 3> J = Eigen::Matrix<double, 2, 3>::Zero();
  for (int j = 0; j < 3; ++j) {
    for (int k = j; k < 3; ++k) {
      J(0, j) -= m.len[k] * std::cos(phi[k]);
      J(1, j) -= m.len[k] * std::sin(phi[k]);
    }
  }
  return J;
}
}  // namespace retarget
