// End-to-end check of the whole chain, with no ROS involved:
//   joint angles -> synthetic landmarks (as the fake hand publishes them)
//   -> rigid motion in the camera -> palm frame -> fingertip targets -> IK -> joint angles
// The recovered angles must equal the ones we started from.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>

#include <Eigen/Dense>

#include "dls_ik.hpp"
#include "finger_target.hpp"
#include "kinematics.hpp"
#include "palm_frame.hpp"

namespace
{
using Landmarks = std::array<double, 63>;

// Layout shared with robot_vision/fake_hand_node.py (palm frame: x across, y back, z fingers).
constexpr std::array<double, 4> kKnuckleX = {0.03, 0.0, -0.02, -0.03};
constexpr double kKnuckleZ = 0.09;

void set(Landmarks & h, int i, const Eigen::Vector3d & palmPoint)
{
  // palm (x, y, z) -> camera (x, z, -y): the columns of R in the KnownPose test
  h[3 * i] = palmPoint.x();
  h[3 * i + 1] = palmPoint.z();
  h[3 * i + 2] = -palmPoint.y();
}

// q[f] = (mcp, pip, dip) for finger f (index..pinky)
Landmarks handFromJoints(const std::array<Eigen::Vector3d, 4> & q)
{
  Landmarks h{};
  set(h, 0, Eigen::Vector3d::Zero());
  for (int f = 0; f < 4; ++f) {
    const retarget::FingerModel & m = retarget::kFingers[f];
    Eigen::Vector3d p(kKnuckleX[f], 0.0, kKnuckleZ);
    set(h, retarget::mcpLandmark(f), p);
    double phi = 0.0;
    for (int k = 0; k < 3; ++k) {
      phi += q[f][k];
      p += Eigen::Vector3d(0.0, -m.len[k] * std::sin(phi), m.len[k] * std::cos(phi));
      set(h, retarget::mcpLandmark(f) + k + 1, p);
    }
  }
  // thumb: any distinct points will do
  set(h, 1, Eigen::Vector3d(0.035, 0.0, 0.02));
  set(h, 2, Eigen::Vector3d(0.055, 0.0, 0.045));
  set(h, 3, Eigen::Vector3d(0.07, 0.0, 0.065));
  set(h, 4, Eigen::Vector3d(0.08, 0.0, 0.085));
  return h;
}

Landmarks moved(const Landmarks & in, const Eigen::Matrix3d & R, const Eigen::Vector3d & t)
{
  Landmarks out{};
  for (int i = 0; i < 21; ++i) {
    const Eigen::Vector3d q = R * retarget::pointAt(in.data(), i) + t;
    out[3 * i] = q.x();
    out[3 * i + 1] = q.y();
    out[3 * i + 2] = q.z();
  }
  return out;
}

std::array<Eigen::Vector3d, 4> posture(double s)
{
  std::array<Eigen::Vector3d, 4> q;
  for (int f = 0; f < 4; ++f) {
    // a different phase per finger so the four fingers are never identical
    const double a = std::min(1.0, std::max(0.0, s + 0.12 * f - 0.18));
    q[f] = retarget::coupledJoints(Eigen::Vector2d(1.2 * a, 1.4 * a));
  }
  return q;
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

TEST(RoundTrip, FakeHandRecoversJointAnglesUnderRigidMotion) {
  const Eigen::Matrix3d Q =
    Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix();
  const Eigen::Vector3d t(0.1, -0.2, 0.3);

  std::array<Eigen::Vector3d, 4> warm;
  warm.fill(Eigen::Vector3d::Zero());

  for (int i = 0; i <= 100; ++i) {
    const auto qTrue = posture(i / 100.0);
    const Landmarks h = moved(handFromJoints(qTrue), Q, t);

    const retarget::PalmFrame frame = retarget::buildPalmFrame(h.data());
    ASSERT_TRUE(frame.valid);

    for (int f = 0; f < 4; ++f) {
      const double scale =
        retarget::totalLength(retarget::kFingers[f]) / retarget::humanFingerLength(h.data(), f);
      EXPECT_NEAR(scale, 1.0, 1e-12);

      const Eigen::Vector2d target = retarget::fingerTarget(frame, h.data(), f, scale);

      // Near the straight pose the fingertip barely depends on the joints (a 0.6 deg bend moves
      // it by about 7 micrometres), so only compare joint angles where the pose is well
      // conditioned. The fingertip itself must always match.
      const bool wellConditioned = qTrue[f][1] >= 0.1;
      const retarget::IkResult r = retarget::solveFingerIk(
        retarget::kFingers[f], target, warm[f], wellConditioned ? tight() : retarget::IkParams());
      ASSERT_TRUE(r.converged) << "step " << i << " finger " << f;
      const Eigen::Vector2d tipTrue = retarget::fingerTip(retarget::kFingers[f], qTrue[f]);
      EXPECT_LT((retarget::fingerTip(retarget::kFingers[f], r.q) - tipTrue).norm(), 1e-5);
      if (wellConditioned) {
        EXPECT_LT((r.q - qTrue[f]).norm(), 1e-5) << "step " << i << " finger " << f;
      }
      warm[f] = r.q;
    }
  }
}

// The same hand viewed from a different camera pose gives the same targets.
TEST(RoundTrip, TargetsAreIndependentOfCameraPose) {
  const auto qTrue = posture(0.6);
  const Landmarks h1 = handFromJoints(qTrue);
  const Landmarks h2 = moved(
    h1, Eigen::AngleAxisd(2.1, Eigen::Vector3d(-1, 0.5, 2).normalized()).toRotationMatrix(),
    Eigen::Vector3d(-0.4, 0.1, 0.9));

  const retarget::PalmFrame f1 = retarget::buildPalmFrame(h1.data());
  const retarget::PalmFrame f2 = retarget::buildPalmFrame(h2.data());
  ASSERT_TRUE(f1.valid);
  ASSERT_TRUE(f2.valid);
  for (int f = 0; f < 4; ++f) {
    const Eigen::Vector2d a = retarget::fingerTarget(f1, h1.data(), f, 1.0);
    const Eigen::Vector2d b = retarget::fingerTarget(f2, h2.data(), f, 1.0);
    EXPECT_LT((a - b).norm(), 1e-12) << "finger " << f;
    // and equal to what forward kinematics predicts
    EXPECT_LT((a - retarget::fingerTip(retarget::kFingers[f], qTrue[f])).norm(), 1e-12);
  }
}

// A human-sized hand (1.4x the robot) retargets onto the robot by scaling.
TEST(RoundTrip, ScaleMapsLargerHandOntoRobot) {
  const auto qTrue = posture(0.7);
  const Landmarks robotSized = handFromJoints(qTrue);
  Landmarks big{};
  for (int i = 0; i < 63; ++i) {
    big[i] = 1.4 * robotSized[i];     // uniform scale about the wrist (landmark 0 at the origin)
  }

  const retarget::PalmFrame frame = retarget::buildPalmFrame(big.data());
  ASSERT_TRUE(frame.valid);
  for (int f = 0; f < 4; ++f) {
    const double scale =
      retarget::totalLength(retarget::kFingers[f]) / retarget::humanFingerLength(big.data(), f);
    EXPECT_NEAR(scale, 1.0 / 1.4, 1e-12);
    const retarget::IkResult r = retarget::solveFingerIk(
      retarget::kFingers[f], retarget::fingerTarget(frame, big.data(), f, scale),
      Eigen::Vector3d::Zero(), tight());
    EXPECT_TRUE(r.converged);
    EXPECT_LT((r.q - qTrue[f]).norm(), 1e-5) << "finger " << f;
  }
}
