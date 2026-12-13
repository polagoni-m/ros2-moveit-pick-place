#!/usr/bin/env python3
"""Find out why a Cartesian place descent fails (used for results/diagnostics/).

Run next to a live stack (same ROS_DOMAIN_ID) while a scene is being sorted. It snapshots
the planning scene (robot state, attached and world objects) at about 10 Hz from move_group.
When task_node logs a failed Cartesian path ("cartesian path fraction ..."), it replays the
vertical descent from the last snapshot with /compute_cartesian_path. It then steps a
few millimetres below the last reachable pose (IK without collision checking) and asks
/check_state_validity which bodies are in contact.

    python3 scripts/diagnose_cartesian_failure.py [DESCENT_M]   # then start a run
DESCENT_M is the length of the vertical line that failed: 0.13 (place descent, default) or
0.10 (grasp approach).
"""
import collections
import sys
import threading
import time

from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningSceneComponents, PositionIKRequest
from moveit_msgs.srv import (GetCartesianPath, GetPlanningScene, GetPositionFK, GetPositionIK,
                             GetStateValidity)
from rcl_interfaces.msg import Log
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

C = PlanningSceneComponents
DESCENT = float(sys.argv[1]) if len(sys.argv) > 1 else 0.13


class Diag(Node):
    def __init__(self):
        super().__init__('pnp_diag')
        self.ps = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.fk = self.create_client(GetPositionFK, '/compute_fk')
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.valid = self.create_client(GetStateValidity, '/check_state_validity')
        self.snaps = collections.deque(maxlen=40)
        self.trigger = None
        self.create_subscription(Log, '/rosout', self.on_log, 50)

    def on_log(self, m):
        if 'cartesian path fraction' in m.msg and self.trigger is None:
            self.trigger = time.time()
            self.get_logger().info(f'TRIGGER: {m.msg}')

    def call(self, cli, req, timeout=5.0):
        cli.wait_for_service(timeout_sec=10.0)
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.005)
        return fut.result()

    def snap_loop(self):
        req = GetPlanningScene.Request()
        req.components.components = (C.ROBOT_STATE | C.ROBOT_STATE_ATTACHED_OBJECTS
                                     | C.WORLD_OBJECT_NAMES | C.WORLD_OBJECT_GEOMETRY)
        while rclpy.ok() and self.trigger is None:
            r = self.call(self.ps, req, 2.0)
            if r is not None:
                self.snaps.append((time.time(), r.scene))
            time.sleep(0.08)

    def analyse(self):
        cands = [(t, s) for t, s in self.snaps
                 if t < self.trigger
                 and (s.robot_state.attached_collision_objects or DESCENT < 0.13)]
        t, scene = cands[-1]
        print(f'snapshot {self.trigger - t:.2f} s before trigger')
        rs = scene.robot_state
        rs.is_diff = False
        joints = zip(rs.joint_state.name, rs.joint_state.position)
        print('joints', [(n, round(p, 4)) for n, p in joints])
        for a in rs.attached_collision_objects:
            print('attached', a.object.id, a.link_name, a.object.primitives[0].dimensions,
                  a.object.pose.position)
        for o in scene.world.collision_objects:
            print('world', o.id, [round(v, 3) for v in (o.pose.position.x, o.pose.position.y,
                                                        o.pose.position.z)])
        fq = GetPositionFK.Request()
        fq.header.frame_id = 'world'
        fq.fk_link_names = ['panda_tcp']
        fq.robot_state = rs
        tcp = self.call(self.fk, fq).pose_stamped[0].pose
        print('tcp', tcp.position)
        tgt = Pose()
        tgt.orientation = tcp.orientation
        tgt.position.x, tgt.position.y = tcp.position.x, tcp.position.y
        tgt.position.z = tcp.position.z - DESCENT
        cq = GetCartesianPath.Request()
        cq.header.frame_id = 'world'
        cq.start_state = rs
        cq.group_name = 'panda_arm'
        cq.link_name = 'panda_tcp'
        cq.waypoints = [tgt]
        cq.max_step = 0.005
        cq.avoid_collisions = True
        cr = self.call(self.cart, cq, 10.0)
        print('replayed fraction', cr.fraction, 'error', cr.error_code.val)
        # walk down from the last reachable state and ask for contacts
        last = cr.solution.joint_trajectory.points[-1].positions
        names = cr.solution.joint_trajectory.joint_names
        seed = rs
        js = dict(zip(rs.joint_state.name, rs.joint_state.position))
        js.update(dict(zip(names, last)))
        seed.joint_state.name = list(js)
        seed.joint_state.position = [js[n] for n in js]
        fq.robot_state = seed
        z_last = self.call(self.fk, fq).pose_stamped[0].pose.position.z
        print(f'last reachable tcp z {z_last:.4f} (target {tgt.position.z:.4f})')
        for dz in (0.003, 0.006, 0.01):
            iq = GetPositionIK.Request()
            iq.ik_request = PositionIKRequest()
            iq.ik_request.group_name = 'panda_arm'
            iq.ik_request.robot_state = seed
            iq.ik_request.avoid_collisions = False
            iq.ik_request.ik_link_name = 'panda_tcp'
            iq.ik_request.pose_stamped.header.frame_id = 'world'
            p = Pose()
            p.orientation = tgt.orientation
            p.position.x, p.position.y, p.position.z = tgt.position.x, tgt.position.y, z_last - dz
            iq.ik_request.pose_stamped.pose = p
            ir = self.call(self.ik, iq)
            if ir.error_code.val != 1:
                print(f'dz {dz}: IK failed {ir.error_code.val}')
                continue
            vq = GetStateValidity.Request()
            vq.robot_state = ir.solution
            vq.robot_state.attached_collision_objects = rs.attached_collision_objects
            vq.group_name = 'panda_arm'
            vr = self.call(self.valid, vq)
            contacts = [(c.contact_body_1, c.contact_body_2, round(c.depth, 4))
                        for c in vr.contacts]
            print(f'dz {dz}: valid={vr.valid}', contacts[:6])


def main():
    rclpy.init()
    n = Diag()
    ex = MultiThreadedExecutor(4)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    n.snap_loop()
    if n.trigger is None:
        sys.exit(1)
    n.analyse()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
