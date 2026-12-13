#!/usr/bin/env python3
"""Measure how symmetric the two Panda fingers are while an object is held.

The fingers are two independent prismatic joints (gz-sim ignores URDF mimic joints), so
nothing keeps a friction-held object centred in the hand. Run next to a live stack for
DURATION seconds; samples with a total opening below 70 mm count as "holding".

    python3 scripts/probe_finger_symmetry.py 150
"""
import statistics
import sys
import time

import rclpy
from sensor_msgs.msg import JointState


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    node = rclpy.create_node('finger_symmetry_probe')
    diffs = []

    def on_joints(msg):
        d = dict(zip(msg.name, msg.position))
        if 'panda_finger_joint1' in d and 'panda_finger_joint2' in d:
            a, b = d['panda_finger_joint1'], d['panda_finger_joint2']
            if a + b < 0.07:
                diffs.append(abs(a - b))

    node.create_subscription(JointState, '/joint_states', on_joints, 10)
    t0 = time.time()
    while time.time() - t0 < duration:
        rclpy.spin_once(node, timeout_sec=0.1)
    if diffs:
        med = 1000 * statistics.median(diffs)
        print(f'holding samples {len(diffs)}: |f1-f2| median {med:.1f} mm, '
              f'max {1000 * max(diffs):.1f} mm, > 10 mm: {sum(x > 0.01 for x in diffs)}')
    else:
        print('no holding samples')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
