"""Simulation-only grasp stabilisation helper.

Service /pnp/sim/attach (pnp_interfaces/srv/SimAttach)
  attach=true : find the object that is physically between the fingers (ground-truth
                pose within ``max_xy`` of the TCP given in the request, in x-y, and within
                ``max_dz`` vertically)
                and ask Gazebo's DetachableJoint system to weld it to the hand;
  attach=false: release whatever is attached.

The task node only calls this after the fingers have closed and the measured opening
matches the expected object width, so the joint replaces friction during transport but
never "teleports" an object into the hand. It is the only place outside the evaluator and
the oracle baseline that reads simulator ground truth, and it is disclosed in the README.
"""
import math
import threading
import time

from pnp_eval.scene import load_cell
from pnp_interfaces.srv import SimAttach
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty
from tf2_msgs.msg import TFMessage


class SimAttachNode(Node):

    def __init__(self):
        super().__init__('sim_attach')
        self.declare_parameter('objects_file', '')
        self.declare_parameter('max_xy', 0.025)
        self.declare_parameter('max_dz', 0.05)
        cell = load_cell(self.get_parameter('objects_file').value)
        self.models = sorted(cell['objects'])
        self.attach_pub = {m: self.create_publisher(Empty, f'/pnp/sim/attach/{m}', 1)
                           for m in self.models}
        self.detach_pub = {m: self.create_publisher(Empty, f'/pnp/sim/detach/{m}', 1)
                           for m in self.models}
        self._lock = threading.Lock()
        self._gt = {}
        self.attached = None
        group = ReentrantCallbackGroup()
        self.create_subscription(TFMessage, '/pnp/gt_poses', self._on_gt, 50,
                                 callback_group=group)
        self.create_service(SimAttach, '/pnp/sim/attach', self._on_request,
                            callback_group=group)
        self.get_logger().info(f'sim_attach ready for {self.models}')

    def _on_gt(self, msg):
        with self._lock:
            for t in msg.transforms:
                self._gt[t.child_frame_id] = t.transform.translation

    def detach_all(self):
        for m in self.models:
            self.detach_pub[m].publish(Empty())
        self.attached = None

    def _on_request(self, req, res):
        if not req.attach:
            res.model = self.attached or ''
            self.detach_all()
            time.sleep(0.1)
            res.success, res.message = True, 'released'
            return res
        tcp = req.tcp
        with self._lock:
            gt = dict(self._gt)
        best, best_d = None, float('inf')
        for name, p in gt.items():
            if name not in self.attach_pub:
                continue
            dxy = math.hypot(p.x - tcp.x, p.y - tcp.y)
            if dxy < best_d and abs(p.z - tcp.z) < self.get_parameter('max_dz').value:
                best, best_d = name, dxy
        if best is None or best_d > self.get_parameter('max_xy').value:
            res.success = False
            res.message = f'no object between the fingers (nearest {best_d:.3f} m)'
            return res
        self.attach_pub[best].publish(Empty())
        self.attached = best
        time.sleep(0.1)
        res.success, res.model = True, best
        res.message = f'attached at {best_d * 1000:.1f} mm from the TCP axis'
        return res


def main():
    rclpy.init()
    node = SimAttachNode()
    # make sure nothing starts welded to the hand
    threading.Timer(3.0, node.detach_all).start()
    # The service never waits on another callback, so one executor thread is enough.
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # After SIGINT the context is shut down underneath the executor (RCLError
        # "context is not valid"); that is a normal exit, anything else is not.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
