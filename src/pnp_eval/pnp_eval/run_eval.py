"""Evaluation driver: randomised scenes -> /pnp/run_task -> ground-truth outcome check.

For every seed:
  1. release anything attached, teleport the objects to a random collision-free layout
     (``scene.sample_scene``) and let them settle;
  2. call /pnp/run_task (perception or oracle detections) and wait for it to finish;
  3. read the simulator's final object poses and classify each object
     (correct_bin / wrong_bin / table / dropped);
  4. append one JSON line with the attempts, the detection errors measured against the
     ground truth at detection time, and the per-object outcome.

Usage (with the stack from pnp_eval/launch/eval_stack.launch.py running):
  ros2 run pnp_eval run_eval --mode perception --seeds 0:50 --out results/raw/perception.jsonl
"""
import argparse
import json
import math
import os
import threading
import time

from pnp_eval import scene as sc
from pnp_interfaces.msg import DetectedObjectArray
from pnp_interfaces.srv import DetectObjects, RunTask, SimAttach
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from tf2_msgs.msg import TFMessage


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def det_to_dict(d):
    return {'id': d.id, 'color': d.color, 'shape': d.shape,
            'x': d.pose.position.x, 'y': d.pose.position.y, 'z': d.pose.position.z,
            'yaw': yaw_of(d.pose.orientation),
            'size': [d.dimensions.x, d.dimensions.y, d.dimensions.z],
            'num_points': d.num_points}


class Evaluator(Node):

    def __init__(self, cell):
        super().__init__('pnp_evaluator')
        self.cell = cell
        self.group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self.gt = {}
        self.detection_log = []
        self.create_subscription(TFMessage, '/pnp/gt_poses', self._on_gt, 50,
                                 callback_group=self.group)
        self.create_subscription(DetectedObjectArray, '/pnp/detections', self._on_det, 10,
                                 callback_group=self.group)
        self.set_pose = self.create_client(SetEntityPose, '/world/pnp/set_pose',
                                           callback_group=self.group)
        self.run_task = self.create_client(RunTask, '/pnp/run_task', callback_group=self.group)
        self.attach = self.create_client(SimAttach, '/pnp/sim/attach', callback_group=self.group)
        self.detect_client = self.create_client(DetectObjects, '/pnp/detect_objects',
                                                callback_group=self.group)

    def _on_gt(self, msg):
        with self._lock:
            for t in msg.transforms:
                tr, q = t.transform.translation, t.transform.rotation
                self.gt[t.child_frame_id] = (tr.x, tr.y, tr.z, yaw_of(q))

    def _on_det(self, msg):
        with self._lock:
            gt = dict(self.gt)
        visible = {n: p for n, p in gt.items() if n in self.cell['objects']
                   and 0.28 <= p[0] <= 0.75 and -0.30 <= p[1] <= 0.30 and p[2] < 0.15}
        dets = [det_to_dict(d) for d in msg.objects]
        matches, missed, spurious = sc.match_detections(dets, visible, self.cell)
        self.detection_log.append({'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                                   'detections': dets, 'matches': matches,
                                   'missed': missed, 'spurious': spurious})

    def snapshot(self):
        with self._lock:
            return dict(self.gt)

    def call(self, client, req, timeout):
        if not client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError(f'service {client.srv_name} unavailable')
        fut = client.call_async(req)
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                return None
            time.sleep(0.05)
        return fut.result()

    def setup_scene(self, seed):
        self.call(self.attach, SimAttach.Request(attach=False), 10.0)
        layout = sc.sample_scene(seed, self.cell)
        for name, (x, y, z, yaw) in layout.items():
            req = SetEntityPose.Request()
            req.entity.name = name
            req.entity.type = Entity.MODEL
            req.pose.position.x, req.pose.position.y = x, y
            req.pose.position.z = z + 0.002
            req.pose.orientation.z = math.sin(yaw / 2.0)
            req.pose.orientation.w = math.cos(yaw / 2.0)
            res = self.call(self.set_pose, req, 10.0)
            if res is None or not res.success:
                raise RuntimeError(f'set_pose failed for {name}')
        time.sleep(2.0)   # settle (sim runs at ~real time)
        return layout


def run(args):
    rclpy.init()
    cell = sc.load_cell(args.objects)
    node = Evaluator(cell)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    lo, hi = (int(v) for v in args.seeds.split(':'))
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    done = set()
    if os.path.exists(args.out):
        with open(args.out) as f:
            done = {json.loads(line)['seed'] for line in f if line.strip()}
    for seed in range(lo, hi):
        if seed in done:
            continue
        wall0 = time.monotonic()
        try:
            layout = node.setup_scene(seed)
        except RuntimeError as e:
            # Nothing ran yet, so nothing is recorded; the seed is redone after the restart.
            print(f'[{args.mode}] seed {seed}: stack fault before the scene ({e}); stopping '
                  'so the stack can be restarted', flush=True)
            break
        initial = node.snapshot()
        node.detection_log = []
        res = node.call(node.run_task, RunTask.Request(
            use_ground_truth=args.mode == 'oracle', max_picks=args.max_picks), args.timeout)
        time.sleep(1.5)
        final = node.snapshot()
        on_table = [k for k in cell['objects']
                    if k in final and sc.classify_final(k, final[k], cell) == 'table']
        # Health check after every scene: the detection service must still answer and, in
        # perception mode, still get camera frames (a dead or hung detector or a stalled
        # camera fails it). The oracle probe asks for ground truth, as the oracle task does.
        detections = list(node.detection_log)   # before the probe adds its own result
        try:
            probe = node.call(node.detect_client, DetectObjects.Request(
                use_ground_truth=args.mode == 'oracle'), 10.0)
        except RuntimeError:
            probe = None
        fault = None
        if res is None:
            fault = 'run_task timed out'
        elif probe is None:
            fault = 'detection service dead or not answering after the run'
        elif not probe.success:
            fault = f'detection failing after the run ({probe.message})'
        elif any(sc.classify_final(k, final[k], cell) == 'held'
                 for k in cell['objects'] if k in final):
            fault = 'an object is still welded to the hand after the run (detach lost)'
        elif not res.attempts and on_table:
            fault = 'task made no attempt with objects on the table (stack wedged)'
        record = {
            'seed': seed, 'mode': args.mode, 'layout': layout,
            'initial': {k: v for k, v in initial.items() if k in cell['objects']},
            'final': {k: v for k, v in final.items() if k in cell['objects']},
            'outcome': {k: sc.classify_final(k, v, cell)
                        for k, v in final.items() if k in cell['objects']},
            'task_timeout': res is None,
            'task_message': '' if res is None else res.message,
            'total_time_s': None if res is None else res.total_time_s,
            'wall_time_s': time.monotonic() - wall0,
            'attempts': [] if res is None else [{
                'target_id': a.target_id, 'color': a.target_color, 'bin': a.bin,
                'success': a.success, 'failure_stage': a.failure_stage,
                'planning_time_s': a.planning_time_s, 'planning_attempts': a.planning_attempts,
                'perception_time_s': a.perception_time_s, 'cycle_time_s': a.cycle_time_s,
                'cycle_wall_time_s': a.cycle_wall_time_s,
                'grasp_candidates': a.grasp_candidates, 'feasible_grasps': a.feasible_grasps,
                'grasps_tried': a.grasps_tried,
                'expected_grasp_width_m': a.expected_grasp_width_m,
                'measured_grasp_width_m': a.measured_grasp_width_m,
                'escapes': a.escapes,
                'target': det_to_dict(a.target)} for a in res.attempts],
            'detections': detections,
            # Infrastructure faults are recorded, never dropped: the scene counts like any
            # other (its unsorted objects get the cause 'stack fault') and the stack is
            # restarted before the next seed.
            'stack_fault': fault is not None,
            'fault_reason': fault or '',
        }
        with open(args.out, 'a') as f:
            f.write(json.dumps(record) + '\n')
        placed = sum(v == 'correct_bin' for v in record['outcome'].values())
        n_obj, n_att = len(record['outcome']), len(record['attempts'])
        print(f'[{args.mode}] seed {seed}: {placed}/{n_obj} in correct bin, {n_att} attempts, '
              f"{record['wall_time_s']:.0f}s wall", flush=True)
        if fault:
            print(f'[{args.mode}] seed {seed}: stack fault ({fault}); stopping so the stack '
                  'can be restarted', flush=True)
            break
    ex.shutdown()
    rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['perception', 'oracle'], default='perception')
    ap.add_argument('--seeds', default='0:50', help='half-open range lo:hi')
    ap.add_argument('--out', required=True)
    ap.add_argument('--objects', default=None, help='objects.yaml (default: pnp_description)')
    ap.add_argument('--max-picks', type=int, default=0)
    ap.add_argument('--timeout', type=float, default=900.0, help='wall seconds per scene')
    args = ap.parse_args()
    if args.objects is None:
        from ament_index_python.packages import get_package_share_directory
        args.objects = os.path.join(get_package_share_directory('pnp_description'),
                                    'config', 'objects.yaml')
    run(args)


if __name__ == '__main__':
    main()
