#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Dense>

#include "dls_ik.hpp"
#include "kinematics.hpp"

namespace
{
// Joint pose (mcp, pip, dip) of a reachable, in-limits finger posture with q3 = coupling * q2.
Eigen::Vector3d pose(double q1, double q2)
{
  return retarget::coupledJoints(Eigen::Vector2d(q1, q2));
}

void expectInLimits(const retarget::FingerModel & m, const Eigen::Vector3d & q)
{
  for (int k = 0; k < 3; ++k) {
    EXPECT_GE(q[k], m.lower[k] - 1e-12);
    EXPECT_LE(q[k], m.upper[k] + 1e-12);
  }
}

// Tight settings for tests that compare joint angles. Joint error is roughly tip error divided by
// the smallest singular value of the Jacobian (about 0.005 m/rad near a straight finger), so the
// default 1e-5 m tip tolerance only pins the joints to about 2e-3 rad.
retarget::IkParams tight()
{
  retarget::IkParams p;
  p.tolerance = 1e-9;
  p.maxIterations = 300;
  return p;
}
}  // namespace

// Every in-limits coupled posture: IK from the straight pose must recover the same joints.
TEST(DlsIk, RecoversJointsFromForwardKinematics) {
  for (const retarget::FingerModel & m : retarget::kFingers) {
    for (double q1 = 0.1; q1 <= 1.5; q1 += 0.35) {
      for (double q2 = 0.1; q2 <= 1.5; q2 += 0.35) {
        const Eigen::Vector3d qTrue = pose(q1, q2);
        const Eigen::Vector2d target = retarget::fingerTip(m, qTrue);
        const retarget::IkResult r =
          retarget::solveFingerIk(m, target, Eigen::Vector3d::Zero(), tight());
        ASSERT_TRUE(r.converged) << "q1=" << q1 << " q2=" << q2 << " err=" << r.error;
        EXPECT_LT(r.error, 1e-9);
        EXPECT_LT((r.q - qTrue).norm(), 1e-5) << "q1=" << q1 << " q2=" << q2;
        expectInLimits(m, r.q);
      }
    }
  }
}

// Starting exactly at the straight (singular) pose must still make progress.
TEST(DlsIk, EscapesTheStraightSingularity) {
  const retarget::FingerModel & m = retarget::kIndex;
  const Eigen::Vector3d qTrue = pose(1.0, 0.8);
  const retarget::IkResult r = retarget::solveFingerIk(
    m, retarget::fingerTip(m, qTrue), Eigen::Vector3d::Zero(), tight());
  EXPECT_TRUE(r.converged);
  EXPECT_LT((r.q - qTrue).norm(), 1e-5);
}

// Already at the target: converges immediately.
TEST(DlsIk, ZeroIterationsWhenAlreadyThere) {
  const retarget::FingerModel & m = retarget::kMiddle;
  const Eigen::Vector3d qTrue = pose(0.6, 0.9);
  const retarget::IkResult r = retarget::solveFingerIk(m, retarget::fingerTip(m, qTrue), qTrue);
  EXPECT_TRUE(r.converged);
  EXPECT_EQ(r.iterations, 0);
}

// A target farther than the finger can reach: no convergence, but a sane, in-limits answer
// that points toward the target.
TEST(DlsIk, UnreachableTargetFailsGracefully) {
  const retarget::FingerModel & m = retarget::kIndex;
  const Eigen::Vector2d target(0.0, 0.5);    // 0.5 m straight out; reach is 0.13 m
  const retarget::IkResult r = retarget::solveFingerIk(m, target, Eigen::Vector3d::Zero());
  EXPECT_FALSE(r.converged);
  expectInLimits(m, r.q);
  EXPECT_GT(r.error, 0.3);
  EXPECT_TRUE(std::isfinite(r.q.norm()));
  // the finger ends up fully extended, the closest it can get
  EXPECT_NEAR(retarget::fingerTip(m, r.q).norm(), retarget::totalLength(m), 1e-3);
}

// A target that needs more bend than the joints allow: the answer saturates at the limit.
TEST(DlsIk, RespectsJointLimits) {
  const retarget::FingerModel & m = retarget::kIndex;
  const Eigen::Vector2d target(-0.12, -0.12);   // behind the knuckle, beyond the limits
  const retarget::IkResult r = retarget::solveFingerIk(m, target, Eigen::Vector3d::Zero());
  expectInLimits(m, r.q);
  EXPECT_LE(r.q[0], m.upper[0] + 1e-12);
}

// Tracking a smoothly moving target from the previous solution: the joints move smoothly.
TEST(DlsIk, WarmStartTrackingIsSmooth) {
  const retarget::FingerModel & m = retarget::kRing;
  Eigen::Vector3d q = Eigen::Vector3d::Zero();
  Eigen::Vector3d prev = q;
  double maxJump = 0.0;
  for (int i = 0; i <= 200; ++i) {
    const double s = i / 200.0;
    const Eigen::Vector3d qTrue = pose(1.2 * s, 1.4 * s);
    const retarget::IkResult r = retarget::solveFingerIk(m, retarget::fingerTip(m, qTrue), q);
    ASSERT_TRUE(r.converged) << "step " << i;
    q = r.q;
    maxJump = std::max(maxJump, (q - prev).norm());
    prev = q;
  }
  // true joint travel per step is about 0.01 rad; allow a generous margin
  EXPECT_LT(maxJump, 0.05);
}

// Near the solution the update should be close to a Newton step: only a handful of iterations.
// This catches a wrong Jacobian (such as one that forgets q3 follows q2), which still reaches the
// right answer but converges much more slowly.
TEST(DlsIk, ConvergesQuicklyNearTheSolution) {
  const retarget::FingerModel & m = retarget::kIndex;
  for (double q1 : {0.3, 0.7, 1.1}) {
    for (double q2 : {0.4, 0.8, 1.2}) {
      const Eigen::Vector3d qTrue = pose(q1, q2);
      const Eigen::Vector3d qStart = pose(q1 + 0.1, q2 - 0.1);
      const retarget::IkResult r =
        retarget::solveFingerIk(m, retarget::fingerTip(m, qTrue), qStart);
      ASSERT_TRUE(r.converged);
      EXPECT_LE(r.iterations, 6) << "q1=" << q1 << " q2=" << q2;
    }
  }
}

// The damping term is what keeps a step small when the finger is almost straight and the
// target lies in the direction the finger can barely move. Without it this single step would
// be almost 2 rad.
TEST(DlsIk, DampingBoundsTheStepNearTheSingularity) {
  const retarget::FingerModel & m = retarget::kIndex;
  retarget::IkParams p;
  p.maxIterations = 1;
  p.maxStep = 100.0;        // disable the step cap so only the damping limits the step
  p.tolerance = 1e-12;
  const Eigen::Vector3d qStart = pose(0.0, 0.01);
  const Eigen::Vector2d target = retarget::fingerTip(m, qStart) + Eigen::Vector2d(0.0, -1e-3);
  const retarget::IkResult r = retarget::solveFingerIk(m, target, qStart, p);
  EXPECT_LT((r.q - qStart).norm(), 0.05);
}
