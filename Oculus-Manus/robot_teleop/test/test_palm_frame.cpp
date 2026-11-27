#include <gtest/gtest.h>

#include <array>

#include <Eigen/Dense>

#include "palm_frame.hpp"

namespace
{
using Landmarks = std::array<double, 63>;

void set(Landmarks & h, int i, double x, double y, double z)
{
  h[3 * i] = x;
  h[3 * i + 1] = y;
  h[3 * i + 2] = z;
}

// Synthetic hand (metres): wrist at the origin, knuckles in the z = 0 plane, and every other
// joint lifted to z = 0.01 so the palm-normal coordinate is not zero for all landmarks.
Landmarks makeHand()
{
  Landmarks h{};
  set(h, 0, 0.0, 0.0, 0.0);       // wrist
  set(h, 5, 0.03, 0.09, 0.0);     // index knuckle
  set(h, 9, 0.0, 0.095, 0.0);     // middle knuckle
  set(h, 13, -0.02, 0.09, 0.0);   // ring knuckle
  set(h, 17, -0.03, 0.08, 0.0);   // pinky knuckle

  const int knuckles[4] = {5, 9, 13, 17};
  for (int k : knuckles) {
    for (int j = 1; j <= 3; ++j) {
      set(h, k + j, h[3 * k], h[3 * k + 1] + 0.03 * j, 0.01);
    }
  }

  set(h, 1, 0.03, 0.02, 0.01);    // thumb
  set(h, 2, 0.05, 0.04, 0.01);
  set(h, 3, 0.06, 0.06, 0.01);
  set(h, 4, 0.07, 0.08, 0.01);
  return h;
}

// out_i = R * p_i + t for all 21 landmarks
Landmarks moved(const Landmarks & in, const Eigen::Matrix3d & R, const Eigen::Vector3d & t)
{
  Landmarks out{};
  for (int i = 0; i < 21; ++i) {
    const Eigen::Vector3d p(in[3 * i], in[3 * i + 1], in[3 * i + 2]);
    const Eigen::Vector3d q = R * p + t;
    out[3 * i] = q.x();
    out[3 * i + 1] = q.y();
    out[3 * i + 2] = q.z();
  }
  return out;
}

void expectRotation(const Eigen::Matrix3d & R)
{
  const Eigen::Matrix3d err = R.transpose() * R - Eigen::Matrix3d::Identity();
  EXPECT_LT(err.norm(), 1e-12);
  EXPECT_NEAR(R.determinant(), 1.0, 1e-12);
}

Eigen::Matrix3d tiltedRotation()
{
  return Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix();
}
}  // namespace

// Hand-computed: z = (0,1,0), x = (1,0,0), y = z x x = (0,0,-1)
TEST(PalmFrame, KnownPose) {
  const Landmarks h = makeHand();
  const retarget::PalmFrame f = retarget::buildPalmFrame(h.data());
  ASSERT_TRUE(f.valid);

  Eigen::Matrix3d expected;
  expected << 1, 0, 0,
    0, 0, 1,
    0, -1, 0;
  EXPECT_LT((f.R - expected).norm(), 1e-12);
  EXPECT_LT(f.origin.norm(), 1e-12);

  // palm coordinates of the knuckles, computed by hand
  EXPECT_LT((retarget::toPalm(f, retarget::pointAt(h.data(), 9)) -
    Eigen::Vector3d(0.0, 0.0, 0.095)).norm(), 1e-12);
  EXPECT_LT((retarget::toPalm(f, retarget::pointAt(h.data(), 5)) -
    Eigen::Vector3d(0.03, 0.0, 0.09)).norm(), 1e-12);
  EXPECT_LT((retarget::toPalm(f, retarget::pointAt(h.data(), 17)) -
    Eigen::Vector3d(-0.03, 0.0, 0.08)).norm(), 1e-12);
}

TEST(PalmFrame, IsOrthonormalRightHanded) {
  const Landmarks h = makeHand();
  const Landmarks h2 = moved(h, tiltedRotation(), Eigen::Vector3d(0.1, -0.2, 0.3));

  const retarget::PalmFrame f1 = retarget::buildPalmFrame(h.data());
  const retarget::PalmFrame f2 = retarget::buildPalmFrame(h2.data());
  ASSERT_TRUE(f1.valid);
  ASSERT_TRUE(f2.valid);
  expectRotation(f1.R);
  expectRotation(f2.R);
}

TEST(PalmFrame, RigidMotionInvariance) {
  const Landmarks h = makeHand();
  const Eigen::Matrix3d Q = tiltedRotation();
  const Eigen::Vector3d t(0.1, -0.2, 0.3);
  const Landmarks h2 = moved(h, Q, t);

  const retarget::PalmFrame f1 = retarget::buildPalmFrame(h.data());
  const retarget::PalmFrame f2 = retarget::buildPalmFrame(h2.data());
  ASSERT_TRUE(f1.valid);
  ASSERT_TRUE(f2.valid);

  EXPECT_LT((f2.R - Q * f1.R).norm(), 1e-12);                    // R' = Q R
  EXPECT_LT((f2.origin - (Q * f1.origin + t)).norm(), 1e-12);    // o' = Q o + t
  for (int i = 0; i < 21; ++i) {
    const Eigen::Vector3d a = retarget::toPalm(f1, retarget::pointAt(h.data(), i));
    const Eigen::Vector3d b = retarget::toPalm(f2, retarget::pointAt(h2.data(), i));
    EXPECT_LT((a - b).norm(), 1e-12) << "landmark " << i;
  }
}

TEST(PalmFrame, CurlInvariance) {
  const Landmarks h = makeHand();
  Landmarks c = h;
  const int moving[] = {1, 2, 3, 4, 6, 7, 8, 10, 11, 12, 13, 14, 15, 16, 18, 19, 20};
  for (int i : moving) {
    set(c, i, 0.01 * i, -0.02 * i, 0.03 + 0.001 * i);
  }

  const retarget::PalmFrame f1 = retarget::buildPalmFrame(h.data());
  const retarget::PalmFrame f2 = retarget::buildPalmFrame(c.data());
  ASSERT_TRUE(f1.valid);
  ASSERT_TRUE(f2.valid);
  EXPECT_EQ((f1.R - f2.R).norm(), 0.0);
  EXPECT_EQ((f1.origin - f2.origin).norm(), 0.0);
}

TEST(PalmFrame, DegenerateInputInvalid) {
  // (a) middle knuckle on the wrist: zRaw = 0
  Landmarks a = makeHand();
  set(a, 9, 0.0, 0.0, 0.0);
  EXPECT_FALSE(retarget::buildPalmFrame(a.data()).valid);

  // (b) 5 -> 17 parallel to 0 -> 9: xRaw = 0
  Landmarks b = makeHand();
  set(b, 5, 0.0, 0.09, 0.0);
  set(b, 17, 0.0, 0.08, 0.0);
  EXPECT_FALSE(retarget::buildPalmFrame(b.data()).valid);

  // (c) knuckles 5 and 17 coincide: across = 0
  Landmarks c = makeHand();
  set(c, 17, 0.03, 0.09, 0.0);
  EXPECT_FALSE(retarget::buildPalmFrame(c.data()).valid);

  // (d) small but legal: |xRaw| = 1e-3, far above the 1e-6 threshold
  Landmarks d = makeHand();
  set(d, 5, 0.0005, 0.09, 0.0);
  set(d, 17, -0.0005, 0.08, 0.0);
  const retarget::PalmFrame fd = retarget::buildPalmFrame(d.data());
  EXPECT_TRUE(fd.valid);
  expectRotation(fd.R);
}

// Mirror across the camera yz-plane: still a valid rotation, x and z palm coordinates match
// the original, y flips sign.
TEST(PalmFrame, MirroredHandBehaviour) {
  const Landmarks h = makeHand();
  const Eigen::Matrix3d M = Eigen::Vector3d(-1.0, 1.0, 1.0).asDiagonal();
  const Landmarks m = moved(h, M, Eigen::Vector3d::Zero());

  const retarget::PalmFrame f1 = retarget::buildPalmFrame(h.data());
  const retarget::PalmFrame f2 = retarget::buildPalmFrame(m.data());
  ASSERT_TRUE(f1.valid);
  ASSERT_TRUE(f2.valid);
  EXPECT_NEAR(f2.R.determinant(), 1.0, 1e-12);
  EXPECT_LT((f2.R.col(0) + f1.R.col(0)).norm(), 1e-12);   // x axis flips

  for (int i = 0; i < 21; ++i) {
    const Eigen::Vector3d a = retarget::toPalm(f1, retarget::pointAt(h.data(), i));
    const Eigen::Vector3d b = retarget::toPalm(f2, retarget::pointAt(m.data(), i));
    EXPECT_NEAR(b.x(), a.x(), 1e-12) << i;
    EXPECT_NEAR(b.y(), -a.y(), 1e-12) << i;
    EXPECT_NEAR(b.z(), a.z(), 1e-12) << i;
  }
}
