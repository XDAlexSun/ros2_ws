#!/usr/bin/env python3
"""Cross-check the hand-copied numbers against their sources.

    python3 check_urdf_constants.py robot_hand.urdf kinematics.hpp fake_hand_node.py

1. FingerModel constants in kinematics.hpp  vs  robot_hand.urdf (lengths and joint limits)
2. FINGER_LEN / DIP_COUPLING in fake_hand_node.py  vs  kinematics.hpp
Exit status 0 when everything matches, 1 otherwise.
"""

import re
import sys
import xml.etree.ElementTree as ET

FINGERS = ['index', 'middle', 'ring', 'pinky']
NUMBER = r'[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?'


def urdf_finger(root, finger):
    """(lengths, lower limits, upper limits) of one finger as the URDF defines them."""
    joints = {j.get('name'): j for j in root.findall('joint')}
    links = {k.get('name'): k for k in root.findall('link')}

    def origin_z(name):
        return float(joints[name].find('origin').get('xyz').split()[2])

    def limits(name):
        lim = joints[name].find('limit')
        return float(lim.get('lower')), float(lim.get('upper'))

    lengths = [origin_z(f'{finger}_pip'), origin_z(f'{finger}_dip')]
    cylinder = links[f'{finger}_distal'].find('visual/geometry/cylinder')
    lengths.append(float(cylinder.get('length')))
    names = [f'{finger}_mcp', f'{finger}_pip', f'{finger}_dip']
    return lengths, [limits(n)[0] for n in names], [limits(n)[1] for n in names]


def header_finger(text, finger):
    """(lengths, lower, upper) from `inline const FingerModel kName = {...};`."""
    name = 'k' + finger.capitalize()
    match = re.search(rf'FingerModel\s+{name}\s*=\s*([^;]*);', text)
    if not match:
        raise ValueError(f'{name} not found in header')
    nums = [float(x) for x in re.findall(NUMBER, match.group(1))]
    if len(nums) != 9:
        raise ValueError(f'{name}: expected 9 numbers, found {len(nums)}')
    return nums[0:3], nums[3:6], nums[6:9]


def header_coupling(text):
    match = re.search(r'kDipCoupling\s*=\s*([^;]*);', text)
    return eval_ratio(match.group(1))


def eval_ratio(expr):
    """Evaluate 'a' or 'a / b' without eval()."""
    parts = [float(p) for p in expr.split('/')]
    return parts[0] if len(parts) == 1 else parts[0] / parts[1]


def python_constants(text):
    match = re.search(r'FINGER_LEN\s*=\s*\[(.*?)\]', text, re.S)
    nums = [float(x) for x in re.findall(NUMBER, match.group(1))]
    lengths = [nums[3 * i:3 * i + 3] for i in range(4)]
    coupling = eval_ratio(re.search(r'DIP_COUPLING\s*=\s*([^\n#]*)', text).group(1))
    return lengths, coupling


def same(a, b, tol=1e-9):
    return len(a) == len(b) and all(abs(x - y) <= tol for x, y in zip(a, b))


def main():
    if len(sys.argv) != 4:
        print(__doc__)
        return 2
    urdf_path, header_path, python_path = sys.argv[1:4]
    root = ET.parse(urdf_path).getroot()
    header = open(header_path).read()
    python = open(python_path).read()

    ok = True
    for finger in FINGERS:
        u_len, u_lo, u_hi = urdf_finger(root, finger)
        h_len, h_lo, h_hi = header_finger(header, finger)
        rows = (('lengths', u_len, h_len), ('lower', u_lo, h_lo), ('upper', u_hi, h_hi))
        for label, a, b in rows:
            good = same(a, b)
            ok &= good
            print(f'{"OK      " if good else "MISMATCH"} {finger:6s} {label:7s} '
                  f'urdf={a} header={b}')

    py_len, py_coupling = python_constants(python)
    for i, finger in enumerate(FINGERS):
        good = same(py_len[i], header_finger(header, finger)[0])
        ok &= good
        print(f'{"OK      " if good else "MISMATCH"} {finger:6s} fake-hand lengths {py_len[i]}')
    good = abs(py_coupling - header_coupling(header)) < 1e-12
    ok &= good
    print(f'{"OK      " if good else "MISMATCH"} DIP coupling python={py_coupling} '
          f'header={header_coupling(header)}')

    print('ALL CONSTANTS MATCH' if ok else 'CONSTANTS DISAGREE')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
