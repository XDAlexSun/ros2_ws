// solver for DLS and IK

// Palm frame convention
//   origin:           landmark 0 (wrist)
//   x/y/z = ?         toward fingers = ___, palm normal = ___, third = ___
//   defined by:       0->9 (toward fingers), 5->17 (across palm)
//   R columns:        palm axes expressed in the camera frame
//   left/mirrored hand: ___
