#pragma once

// Damped least squares (DLS) inverse kinematics for one finger.
//
// Unknowns are u = (q1, q2) with q3 = coupling * q2, so the 2-D fingertip target (y, z) has a
// unique solution (no leftover freedom). With J_u = d(tip)/du (2x2) each iteration takes
//   du = J_u^T (J_u J_u^T + lambda^2 I)^-1 * error
// The lambda^2 term keeps the step finite when J_u loses rank (finger fully straight, or the
// target at the edge of reach). Larger lambda = safer near singularities but slower convergence.

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

#include "kinematics.hpp"

namespace retarget
{
struct IkParams
{
  double damping = 0.01;          // lambda, in metres (J has units m/rad)
  double tolerance = 1e-5;        // stop when the fingertip error is below this (m)
  int maxIterations = 100;
  double maxStep = 0.5;           // cap on |du| per iteration (rad)
  double coupling = kDipCoupling;   // q3 = coupling * q2
};

struct IkResult
{
  Eigen::Vector3d q = Eigen::Vector3d::Zero();   // (mcp, pip, dip), always inside the limits
  double error = 0.0;                            // |target - tip(q)| in metres
  int iterations = 0;
  bool converged = false;
};

// target: desired fingertip (y, z) relative to the knuckle, in metres.
// qStart: warm start (only q[0] and q[1] are used). Pass the previous frame's result.
inline IkResult solveFingerIk(
  const FingerModel & m, const Eigen::Vector2d & target, const Eigen::Vector3d & qStart,
  const IkParams & p = IkParams())
{
  const double c = p.coupling;

  // Bounds for u = (q1, q2). q3 = c*q2 must also stay inside its own limits.
  const double lo1 = m.lower[0], hi1 = m.upper[0];
  double lo2 = m.lower[1], hi2 = m.upper[1];
  if (c > 0.0) {
    lo2 = std::max(lo2, m.lower[2] / c);
    hi2 = std::min(hi2, m.upper[2] / c);
  }

  Eigen::Vector2d u(std::clamp(qStart[0], lo1, hi1), std::clamp(qStart[1], lo2, hi2));
  const Eigen::Matrix2d lambda2 = p.damping * p.damping * Eigen::Matrix2d::Identity();

  IkResult r;
  for (r.iterations = 0; r.iterations < p.maxIterations; ++r.iterations) {
    const Eigen::Vector3d q = coupledJoints(u, c);
    const Eigen::Vector2d err = target - fingerTip(m, q);
    r.error = err.norm();
    if (r.error < p.tolerance) {
      r.converged = true;
      break;
    }

    const Eigen::Matrix<double, 2, 3> J = fingerJacobian(m, q);
    Eigen::Matrix2d Ju;                         // chain rule through q3 = c * q2
    Ju.col(0) = J.col(0);
    Ju.col(1) = J.col(1) + c * J.col(2);

    const Eigen::Matrix2d A = Ju * Ju.transpose() + lambda2;
    Eigen::Vector2d du = Ju.transpose() * A.ldlt().solve(err);
    const double n = du.norm();
    if (n > p.maxStep) {du *= p.maxStep / n;}

    u[0] = std::clamp(u[0] + du[0], lo1, hi1);
    u[1] = std::clamp(u[1] + du[1], lo2, hi2);
  }

  r.q = coupledJoints(u, c);
  if (!r.converged) {r.error = (target - fingerTip(m, r.q)).norm();}
  return r;
}
}  // namespace retarget
