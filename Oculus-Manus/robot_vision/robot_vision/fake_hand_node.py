#!/usr/bin/env python3
"""
Publishes a synthetic hand on /hand/world_landmarks so teleop + simulation can be tested
with NO camera. Fingers slowly open and close, each with a small phase offset.

The hand is generated from joint angles with the same forward kinematics as
robot_teleop/src/kinematics.hpp, so the retargeting chain can be checked end to end:
landmarks -> palm frame -> fingertip target -> IK -> joint angles must give the angles back.

Geometry (palm frame: x across the palm toward the index finger, y toward the back of the hand,
z toward the fingers). Every finger joint rotates about x; a positive angle curls the finger
toward -y (the palm side):
    knuckle = (x_f, 0, KNUCKLE_Z)
    each link k points along (0, -sin(phi_k), cos(phi_k)),  phi_k = q1 + ... + qk
The palm frame is then mapped into the camera frame as (x, y, z) -> (x, z, -y), the same
rotation palm_frame.hpp recovers, so the camera frame looks like the old fake hand (fingers
along +y, curling toward +z).
"""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

# Link lengths (m) per finger, in the order index, middle, ring, pinky, and the DIP/PIP coupling.
# These must match robot_teleop/src/kinematics.hpp (checked by scripts/check_urdf_constants.py).
FINGER_LEN = [(0.05, 0.045, 0.035), (0.055, 0.048, 0.036),
              (0.05, 0.045, 0.032), (0.045, 0.036, 0.028)]
DIP_COUPLING = 2.0 / 3.0

KNUCKLE_X = [0.03, 0.0, -0.02, -0.03]   # sideways knuckle position (m)
KNUCKLE_Z = 0.09                        # wrist -> knuckle distance along the fingers (m)
KNUCKLE_LANDMARK = [5, 9, 13, 17]       # MediaPipe index of each knuckle

Q1_MAX = 1.2   # knuckle angle at full curl (rad)
Q2_MAX = 1.4   # PIP angle at full curl (rad); DIP follows via DIP_COUPLING

# Thumb is not modelled yet: a fixed pose in the palm frame (x, y, z).
THUMB = [(0.035, 0.0, 0.02), (0.055, 0.0, 0.045), (0.07, 0.0, 0.065), (0.08, 0.0, 0.085)]


def palm_to_camera(x, y, z):
    """Map a palm-frame point into the camera frame."""
    return [x, z, -y]


def finger_points(finger, q1, q2):
    """Palm-frame positions of knuckle, PIP, DIP and fingertip for one finger."""
    lengths = FINGER_LEN[finger]
    angles = (q1, q2, DIP_COUPLING * q2)
    x, y, z = KNUCKLE_X[finger], 0.0, KNUCKLE_Z
    points = [(x, y, z)]
    phi = 0.0
    for length, angle in zip(lengths, angles):
        phi += angle
        y -= length * math.sin(phi)
        z += length * math.cos(phi)
        points.append((x, y, z))
    return points


def make_landmarks(curls):
    """curls: 4 values in [0, 1] (index..pinky). Returns 63 floats (21 landmarks x 3)."""
    pts = [[0.0, 0.0, 0.0] for _ in range(21)]
    for finger, curl in enumerate(curls):
        base = KNUCKLE_LANDMARK[finger]
        for k, p in enumerate(finger_points(finger, Q1_MAX * curl, Q2_MAX * curl)):
            pts[base + k] = palm_to_camera(*p)
    for k, p in enumerate(THUMB):
        pts[1 + k] = palm_to_camera(*p)
    return [c for p in pts for c in p]


class FakeHandNode(Node):
    def __init__(self):
        super().__init__('fake_hand_node')
        self.declare_parameter('period', 6.0)   # seconds per open-close cycle
        self.period = self.get_parameter('period').value
        self.pub = self.create_publisher(Float64MultiArray, '/hand/world_landmarks', 10)
        self.t0 = self.get_clock().now()
        self.timer = self.create_timer(1.0 / 30.0, self.tick)
        self.get_logger().info('Fake hand started (synthetic open/close sweep)')

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        curls = []
        for f in range(4):
            phase = 2.0 * math.pi * (t / self.period - 0.08 * f)
            curls.append(0.5 * (1.0 - math.cos(phase)))          # 0..1
        msg = Float64MultiArray()
        msg.data = make_landmarks(curls)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeHandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
