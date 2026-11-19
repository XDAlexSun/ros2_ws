#pragma once

// Palm frame convention (matches robot_hand.urdf palm_link)
//   origin:             landmark 0 (wrist)
//   z (third col):      toward fingers  = normalize(p9 - p0)
//   x (first col):      across palm, pinky -> index
//                       = normalize((p5 - p17) minus its component along z)
//   y (second col):     back of hand = z × x   (palm normal is -y)
//   R columns:          [x | y | z], palm axes expressed in the camera frame
//   p_palm = R^T (p - origin)
//   left/mirrored hand: 


#include <Eigen/Dense>

// clamping 
constexpr double kMinFingerAxis = 1e-6;
constexpr double kMinAcrossAxis = 1e-6;
// near parallel input will shrink to zero
// normalizing amplifies noise


namespace retarget
{
    struct PalmFrame
    {
        Eigen::Vector3d origin = Eigen::Vector3d::Zero();
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();  // columns = palm axes in camera frame
        bool valid = false;
    };

    // landmarks: 63 doubles in MediaPipe order (x, y, z per point)
   
    inline Eigen::Vector3d pointAt(const double *d, int i)
    {
        return Eigen::Vector3d(d[3 * i], d[3 * i + 1], d[3 * i + 2]);
    }
    inline PalmFrame buildPalmFrame(const double *landmarks)
    {
        PalmFrame f;
        // TODO
        const Eigen::Vector3d origin = pointAt(landmarks, 0);
        const Eigen::Vector3d zRaw = pointAt(landmarks, 9) - origin;
        if (zRaw.norm() < kMinAcrossAxis) return f;
        const Eigen::Vector3d z = zRaw.normalized();        
        const Eigen::Vector3d across = pointAt(landmarks, 5) - pointAt(landmarks, 17);
        const Eigen::Vector3d xRaw = across - across.dot(z) * z;
        if (x.Raw.norm() < kMinAcrossAxis) return f;
        const Eigen::Vector3d x = xRaw.normalized();        
        const Eigen::Vector3d y = z.cross(x);

        f.origin = origin;
        f.R.col(0) = x;
        f.R.col(1) = y;
        f.R.col(\2) = z;
        f.valid = true;
        return f;
    }
    inline Eigen::Vector3d toPalm(const PalmFrame &f, const Eigen::Vector3d &p)
    {
        return f.R.Eigen::transpose() * p - f.origin;
    }
    
    


}