"""Record the README demo GIF from Gazebo's oblique demo camera.

Needs the stack running with the demo camera bridged:
  ros2 launch pnp_task pick_place.launch.py demo_camera:=true
  ros2 run pnp_eval record_demo --seed 3 --out results/demo.gif

Sets up the seeded scene, records /demo_camera while one /pnp/run_task call sorts it,
and writes a sped-up GIF (frames are rendered by Gazebo's ogre2 camera sensor, CPU
rendering, so this is a true sensor view of the simulation, not a re-render from logs).
"""
import argparse
import os
import threading
import time

import numpy as np
from PIL import Image as PILImage, ImageDraw, ImageFont
from pnp_eval import scene as sc
from pnp_eval.run_eval import Evaluator
from pnp_interfaces.srv import RunTask
import rclpy
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import Image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=3)
    ap.add_argument('--out', required=True)
    ap.add_argument('--mode', choices=['perception', 'oracle'], default='perception')
    ap.add_argument('--speedup', type=float, default=4.0)
    ap.add_argument('--width', type=int, default=400)
    ap.add_argument('--objects', default=None)
    args = ap.parse_args()
    if args.objects is None:
        from ament_index_python.packages import get_package_share_directory
        args.objects = os.path.join(get_package_share_directory('pnp_description'),
                                    'config', 'objects.yaml')

    rclpy.init()
    cell = sc.load_cell(args.objects)
    node = Evaluator(cell)
    frames, recording = [], threading.Event()

    def progress():
        # Ground truth from Gazebo (the evaluator's PosePublisher subscription), not the task.
        gt = node.snapshot()
        done = sum(sc.classify_final(k, gt[k], cell) == 'correct_bin'
                   for k in cell['objects'] if k in gt)
        return f'in correct bin (Gazebo ground truth): {done}/{len(cell["objects"])}'

    def on_image(msg):
        if not recording.is_set():
            return
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        frames.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                       arr.reshape(msg.height, msg.width, 3).copy(), progress()))

    node.create_subscription(Image, '/demo_camera', on_image, 5, callback_group=node.group)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    node.setup_scene(args.seed)
    recording.set()
    t0 = time.monotonic()
    res = node.call(node.run_task, RunTask.Request(use_ground_truth=args.mode == 'oracle'), 900.0)
    time.sleep(1.0)
    recording.clear()
    ex.shutdown()
    result = 'no result' if res is None else f'{len(res.attempts)} attempts'
    print(f'recorded {len(frames)} frames in {time.monotonic() - t0:.0f} s wall; {result}')
    if not frames:
        raise SystemExit('no frames received on /demo_camera (launch with demo_camera:=true)')

    sim0 = frames[0][0]
    period = (frames[-1][0] - sim0) / max(1, len(frames) - 1)
    imgs = []
    font = ImageFont.load_default(size=12)
    for stamp, arr, text in frames:
        im = PILImage.fromarray(arr)
        h = int(im.height * args.width / im.width)
        im = im.resize((args.width, h), PILImage.LANCZOS)
        d = ImageDraw.Draw(im)
        d.rectangle([0, 0, args.width, 16], fill=(0, 0, 0))
        d.text((4, 1), f'Gazebo sim t = {stamp - sim0:5.1f} s ({args.speedup:.0f}x) | '
               f'seed {args.seed} | {args.mode}', fill=(255, 255, 255), font=font)
        d.rectangle([0, h - 16, args.width, h], fill=(0, 0, 0))
        d.text((4, h - 15), text, fill=(255, 255, 255), font=font)
        imgs.append(im.convert('P', palette=PILImage.ADAPTIVE, colors=128))
    duration_ms = int(1000 * period / args.speedup)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    imgs[0].save(args.out, save_all=True, append_images=imgs[1:], duration=max(20, duration_ms),
                 loop=0, optimize=True)
    print(f'wrote {args.out}: {len(imgs)} frames, {os.path.getsize(args.out) / 1e6:.1f} MB')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
