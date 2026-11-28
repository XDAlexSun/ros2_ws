#pragma once

// Bridge between the vision side and the IK: turn raw landmarks into a fingertip target.
//
// For finger f (0 = index .. 3 = pinky) the target is the fingertip relative to its own knuckle,
// expressed in the palm frame and scaled to robot size. Only the (y, z) components are kept:
// the robot fingers cannot spread sideways, so the x component is discarded on purpose.

#include <Eigen/Dense>

#include "palm_frame.hpp"

namespace retarget
{
// MediaPipe landmark of finger f's knuckle: 5, 9, 13, 17. Joints follow: +1, +2, tip +3.
constexpr int mcpLandmark(int finger)
{
  return 5 + 4 * finger;
}

// Sum of the three bone lengths of a finger, in the units of the landmarks (m).
inline double humanFingerLength(const double * landmarks, int finger)
{
  const int base = mcpLandmark(finger);
  double total = 0.0;
  for (int k = 0; k < 3; ++k) {
    total += (pointAt(landmarks, base + k + 1) - pointAt(landmarks, base + k)).norm();
  }
  return total;
}

// scale = robot finger length / human finger length (1.0 if the hand is already robot-sized).
inline Eigen::Vector2d fingerTarget(
  const PalmFrame & frame, const double * landmarks, int finger, double scale)
{
  const int base = mcpLandmark(finger);
  const Eigen::Vector3d knuckle = toPalm(frame, pointAt(landmarks, base));
  const Eigen::Vector3d tip = toPalm(frame, pointAt(landmarks, base + 3));
  const Eigen::Vector3d d = scale * (tip - knuckle);
  return Eigen::Vector2d(d.y(), d.z());
}
}  // namespace retarget
