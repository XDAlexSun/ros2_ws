#include <gtest/gtest.h>

#include <array>

#include <Eigen/Dense>

#include "palm_frame.hpp"

namespace
{
    using Landmarks = std::array<double, 63>;

    Landmarks makeHand()
    {
        Landmarks h{};
        // TODO: fill all 21 points (see the fixture below)
        return h;
    }

    Landmarks moved(const Landmarks &in, const Eigen::Matrix3d &R, const Eigen::Vector3d &t)
    {
        Landmarks out{};
        // TODO: out[3i..3i+2] = R * p_i + t
        (void)in; (void)R; (void)t;
        return out;
    }
}

TEST(PalmFrame, KnownPose) {}            // compare to an R you computed BY HAND
TEST(PalmFrame, IsOrthonormalRightHanded) {}   // R^T R = I, det = +1
TEST(PalmFrame, RigidMotionInvariance) {}      // palm coords identical after moving the hand
TEST(PalmFrame, CurlInvariance) {}             // moving non-palm landmarks leaves frame alone
TEST(PalmFrame, DegenerateInputInvalid) {}
TEST(PalmFrame, MirroredHandBehaviour) {}      // pin whatever you decided above