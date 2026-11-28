#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include <Eigen/Dense>

#include "kinematics.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;

void expectTip(
  const retarget::FingerModel & m, const Eigen::Vector3d & q, double y, double z)
{
  const Eigen::Vector2d tip = retarget::fingerTip(m, q);
  EXPECT_NEAR(tip[0], y, 1e-9);
  EXPECT_NEAR(tip[1], z, 1e-9);
}
}  // namespace

// Straight finger: all links along +z, so the tip is (0, sum of lengths).
TEST(Kinematics, ZeroPose) {
  expectTip(retarget::kIndex, Eigen::Vector3d(0, 0, 0), 0.0, 0.13);
  expectTip(retarget::kPinky, Eigen::Vector3d(0, 0, 0), 0.0, 0.109);
}

// 90 deg at the knuckle only: every link points along -y.
TEST(Kinematics, NinetyAtMcp) {
  expectTip(retarget::kIndex, Eigen::Vector3d(kPi / 2, 0, 0), -0.13, 0.0);
  expectTip(retarget::kPinky, Eigen::Vector3d(kPi / 2, 0, 0), -0.109, 0.0);
}

TEST(Kinematics, QuarterPi) {
  const double s = std::sqrt(0.5);
  expectTip(retarget::kIndex, Eigen::Vector3d(kPi / 4, 0, 0), -0.13 * s, 0.13 * s);
  expectTip(retarget::kPinky, Eigen::Vector3d(kPi / 4, 0, 0), -0.109 * s, 0.109 * s);
}

// Angles accumulate: link 1 points -y, links 2 and 3 point -z.
TEST(Kinematics, CumulativeAngles) {
  expectTip(retarget::kIndex, Eigen::Vector3d(kPi / 2, kPi / 2, 0), -0.05, -0.08);
  expectTip(retarget::kPinky, Eigen::Vector3d(kPi / 2, kPi / 2, 0), -0.045, -0.064);
}

TEST(Kinematics, ReachBound) {
  for (const retarget::FingerModel & m : retarget::kFingers) {
    const double reach = retarget::totalLength(m);
    // straight finger at any knuckle angle: the tip is exactly at full reach
    for (double a : {0.0, 0.3, 1.0, 1.57}) {
      EXPECT_NEAR(retarget::fingerTip(m, Eigen::Vector3d(a, 0, 0)).norm(), reach, 1e-12);
    }
    // any bend shortens it
    for (const Eigen::Vector3d & q :
      {Eigen::Vector3d(0.3, 0.4, 0.2), Eigen::Vector3d(1.0, 1.0, 1.0), Eigen::Vector3d(0, 0.5, 0)})
    {
      EXPECT_LT(retarget::fingerTip(m, q).norm(), reach);
    }
  }
}

// At the straight pose every joint moves the tip along -y only, and the z row vanishes: this
// is the singularity the damping in the IK exists for.
TEST(Kinematics, JacobianAtZero) {
  for (const retarget::FingerModel & m : retarget::kFingers) {
    const Eigen::Matrix<double, 2, 3> J = retarget::fingerJacobian(m, Eigen::Vector3d::Zero());
    EXPECT_NEAR(J(0, 0), -(m.len[0] + m.len[1] + m.len[2]), 1e-12);
    EXPECT_NEAR(J(0, 1), -(m.len[1] + m.len[2]), 1e-12);
    EXPECT_NEAR(J(0, 2), -m.len[2], 1e-12);
    EXPECT_EQ(J.row(1).norm(), 0.0);
  }
}

// The Jacobian must be the derivative of fingerTip: compare with central differences.
TEST(Kinematics, JacobianMatchesFiniteDifference) {
  const std::array<Eigen::Vector3d, 5> poses = {
    Eigen::Vector3d(0.3, 0.4, 0.2), Eigen::Vector3d(1.0, 0.5, 0.1),
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(1.2, 1.1, 0.9),
    Eigen::Vector3d(0.7, 0.0, 1.3)};
  const double h = 1e-6;
  for (const retarget::FingerModel & m : retarget::kFingers) {
    for (const Eigen::Vector3d & q : poses) {
      const Eigen::Matrix<double, 2, 3> J = retarget::fingerJacobian(m, q);
      for (int j = 0; j < 3; ++j) {
        Eigen::Vector3d qp = q, qm = q;
        qp[j] += h;
        qm[j] -= h;
        const Eigen::Vector2d numeric =
          (retarget::fingerTip(m, qp) - retarget::fingerTip(m, qm)) / (2.0 * h);
        EXPECT_LT((J.col(j) - numeric).norm(), 1e-8) << "joint " << j;
      }
    }
  }
}

TEST(Kinematics, ClampToLimits) {
  const Eigen::Vector3d q = retarget::clampToLimits(retarget::kIndex, Eigen::Vector3d(-1, 0.5, 9));
  EXPECT_EQ(q[0], 0.0);
  EXPECT_EQ(q[1], 0.5);
  EXPECT_EQ(q[2], 1.57);
}

TEST(Kinematics, CoupledJoints) {
  const Eigen::Vector3d q = retarget::coupledJoints(Eigen::Vector2d(0.4, 0.9), 0.5);
  EXPECT_EQ(q[0], 0.4);
  EXPECT_EQ(q[1], 0.9);
  EXPECT_NEAR(q[2], 0.45, 1e-15);
}
