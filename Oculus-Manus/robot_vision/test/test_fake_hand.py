"""ROS-free checks of the synthetic hand geometry (bone lengths, planarity, curl direction)."""

import math

from robot_vision.fake_hand_node import (
    DIP_COUPLING, FINGER_LEN, KNUCKLE_LANDMARK, KNUCKLE_X, KNUCKLE_Z, make_landmarks)


def point(landmarks, i):
    return landmarks[3 * i:3 * i + 3]


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def test_landmark_count():
    assert len(make_landmarks([0.0, 0.0, 0.0, 0.0])) == 63


def test_bone_lengths_equal_robot_link_lengths():
    lm = make_landmarks([0.0, 0.3, 0.7, 1.0])
    for finger in range(4):
        base = KNUCKLE_LANDMARK[finger]
        for k in range(3):
            length = dist(point(lm, base + k), point(lm, base + k + 1))
            assert abs(length - FINGER_LEN[finger][k]) < 1e-12


def test_straight_finger_points_along_camera_y():
    lm = make_landmarks([0.0, 0.0, 0.0, 0.0])
    for finger in range(4):
        base = KNUCKLE_LANDMARK[finger]
        tip = point(lm, base + 3)
        assert abs(tip[0] - KNUCKLE_X[finger]) < 1e-12
        assert abs(tip[1] - (KNUCKLE_Z + sum(FINGER_LEN[finger]))) < 1e-12
        assert abs(tip[2]) < 1e-12


def test_curling_moves_tips_toward_positive_camera_z():
    # palm side is -y in the palm frame, which is +z in the camera frame
    lm = make_landmarks([1.0, 1.0, 1.0, 1.0])
    for finger in range(4):
        assert point(lm, KNUCKLE_LANDMARK[finger] + 3)[2] > 0.0


def test_fingers_stay_in_their_own_plane():
    lm = make_landmarks([0.2, 0.5, 0.8, 1.0])
    for finger in range(4):
        base = KNUCKLE_LANDMARK[finger]
        for k in range(4):
            assert abs(point(lm, base + k)[0] - KNUCKLE_X[finger]) < 1e-12


def test_dip_follows_pip():
    assert abs(DIP_COUPLING - 2.0 / 3.0) < 1e-12
