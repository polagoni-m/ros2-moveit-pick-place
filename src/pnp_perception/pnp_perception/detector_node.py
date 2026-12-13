"""ROS 2 node: RGB-D object detection service.

Service  /pnp/detect_objects (pnp_interfaces/srv/DetectObjects)
  use_ground_truth = false -> run the perception pipeline on the first aligned colour +
                              depth pair whose stamp is newer than the request;
  use_ground_truth = true  -> oracle baseline: report the simulator's object poses with
                              the catalogue sizes (objects outside the work-area ROI, i.e.
                              already in a bin, are left out just like in perception).
Publishes
  /pnp/detections            (DetectedObjectArray) every result, for logging/evaluation
  /pnp/perception/debug      (sensor_msgs/Image) colour image with the detections drawn
  TF  world -> obj/<id>      one frame per detected object

Threading model (kept deliberately simple; see results/diagnostics/run2_process_faults.txt):
  * the node runs on a single-threaded executor;
  * camera frames are fetched on a private helper node with its own executor, which only the
    service callback spins: the camera subscriptions are created, spun and destroyed by that
    one thread, so no other executor thread can be waiting on them when they are destroyed;
  * the camera mount is static, so only /tf_static is subscribed (no Python processing of
    the high-rate /tf stream).
"""
import math
import time

import cv2
from geometry_msgs.msg import TransformStamped
import message_filters
import numpy as np
from pnp_interfaces.msg import DetectedObject, DetectedObjectArray
from pnp_interfaces.srv import DetectObjects
from pnp_perception import segmentation as seg
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage
import tf2_ros
import yaml


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def image_to_numpy(msg: Image) -> np.ndarray:
    if msg.encoding in ('rgb8', 'bgr8'):
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        arr = arr[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return arr if msg.encoding == 'rgb8' else arr[..., ::-1]
    if msg.encoding == '32FC1':
        arr = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)
        return arr[:, :msg.width]
    if msg.encoding == '16UC1':
        arr = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)
        return arr[:, :msg.width].astype(np.float32) / 1000.0
    raise ValueError(f'unsupported encoding {msg.encoding}')


class DetectorNode(Node):

    def __init__(self):
        super().__init__('object_detector')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('objects_file', '')
        self.declare_parameter('request_timeout_s', 6.0)
        self.declare_parameter('roi_x', [0.28, 0.75])
        self.declare_parameter('roi_y', [-0.30, 0.30])
        self.declare_parameter('min_pixels', 120)
        self.world = self.get_parameter('world_frame').value
        self.params = seg.SegmentationParams(
            roi_x=tuple(self.get_parameter('roi_x').value),
            roi_y=tuple(self.get_parameter('roi_y').value),
            min_pixels=int(self.get_parameter('min_pixels').value))
        self.catalogue = {}
        path = self.get_parameter('objects_file').value
        if path:
            with open(path) as f:
                self.catalogue = yaml.safe_load(f)['objects']

        self.tf_buffer = tf2_ros.Buffer()
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, '/tf_static', self._on_tf_static, static_qos)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self._frame = None            # (rgb_msg, depth_msg, info_msg)
        self._gt = {}                 # model name -> TransformStamped
        self.create_subscription(TFMessage, '/pnp/gt_poses', self._on_gt, 50)
        # The camera topics are only subscribed while a request is waiting for a frame:
        # deserialising 2 MB of images at the camera rate costs a full CPU core in rclpy,
        # and the lazy bridge only renders/forwards while someone is subscribed.
        self.cam_node = rclpy.create_node('object_detector_camera')
        self.cam_exec = SingleThreadedExecutor()
        self.cam_exec.add_node(self.cam_node)

        self.pub = self.create_publisher(DetectedObjectArray, '/pnp/detections', 10)
        self.debug_pub = self.create_publisher(Image, '/pnp/perception/debug', 1)
        self.create_service(DetectObjects, '/pnp/detect_objects', self._on_request)
        self.get_logger().info('object detector ready')

    # ------------------------------------------------------------------ callbacks
    def _on_frame(self, rgb, depth, info):
        self._frame = (rgb, depth, info)

    def _on_gt(self, msg: TFMessage):
        for t in msg.transforms:
            self._gt[t.child_frame_id] = t

    def _on_tf_static(self, msg: TFMessage):
        for t in msg.transforms:
            self.tf_buffer.set_transform_static(t, 'tf_static')

    def _on_request(self, req, res):
        t0 = time.monotonic()
        if req.use_ground_truth:
            res.detections = self._oracle()
        else:
            frame = self._wait_for_fresh_frame()
            if frame is None:
                res.success = False
                res.message = 'no RGB-D frame received after the request'
                return res
            try:
                res.detections = self._perceive(*frame)
            except Exception as exc:   # noqa: BLE001  (report, never crash the service)
                res.success = False
                res.message = f'perception failed: {exc}'
                return res
        res.success = True
        res.message = f'{len(res.detections.objects)} objects in {time.monotonic() - t0:.3f}s'
        self.pub.publish(res.detections)
        self._broadcast(res.detections)
        return res

    # ------------------------------------------------------------------ helpers
    def _wait_for_fresh_frame(self):
        request_stamp = self.get_clock().now()
        self._frame = None
        subs = [message_filters.Subscriber(self.cam_node, Image, '/camera/image'),
                message_filters.Subscriber(self.cam_node, Image, '/camera/depth_image'),
                message_filters.Subscriber(self.cam_node, CameraInfo, '/camera/camera_info')]
        sync = message_filters.ApproximateTimeSynchronizer(subs, 5, 0.02)
        sync.registerCallback(self._on_frame)
        deadline = time.monotonic() + self.get_parameter('request_timeout_s').value
        frame, first_stamp = None, None
        try:
            while time.monotonic() < deadline:
                # Only this thread spins the camera node (see the module docstring).
                self.cam_exec.spin_once(timeout_sec=0.05)
                f = self._frame
                if f is not None and Time.from_msg(f[0].header.stamp) > request_stamp:
                    # The first frame after the (lazy) camera bridge connects can be
                    # incomplete, so use the second fresh frame.
                    if first_stamp is None:
                        first_stamp = Time.from_msg(f[0].header.stamp)
                    elif Time.from_msg(f[0].header.stamp) > first_stamp:
                        frame = f
                        break
        finally:
            for s in subs:
                self.cam_node.destroy_subscription(s.sub)
        return frame

    def _perceive(self, rgb_msg, depth_msg, info_msg) -> DetectedObjectArray:
        rgb = image_to_numpy(rgb_msg)
        depth = image_to_numpy(depth_msg)
        K = np.array(info_msg.k, dtype=np.float64).reshape(3, 3)
        tf = self.tf_buffer.lookup_transform(self.world, depth_msg.header.frame_id,
                                             Time(), timeout=rclpy.duration.Duration(seconds=1.0))
        T = np.eye(4)
        T[:3, :3] = quat_to_matrix(tf.transform.rotation)
        tr = tf.transform.translation
        T[:3, 3] = (tr.x, tr.y, tr.z)
        estimates, _, _ = seg.detect_objects(rgb, depth, K, T, self.params)

        out = DetectedObjectArray()
        out.header.stamp = depth_msg.header.stamp
        out.header.frame_id = self.world
        for e in estimates:
            d = DetectedObject()
            d.id, d.color, d.shape = e.id, e.color, e.shape
            d.pose.position.x, d.pose.position.y, d.pose.position.z = map(float, e.position)
            d.pose.orientation.z = math.sin(e.yaw / 2.0)
            d.pose.orientation.w = math.cos(e.yaw / 2.0)
            d.dimensions.x, d.dimensions.y, d.dimensions.z = map(float, e.size)
            d.num_points = e.num_points
            d.confidence = e.confidence
            out.objects.append(d)
        if self.debug_pub.get_subscription_count() > 0:
            self._publish_debug(rgb_msg, rgb, estimates, K, T)
        return out

    def _oracle(self) -> DetectedObjectArray:
        out = DetectedObjectArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.world
        gt = dict(self._gt)
        counts = {}
        for name in sorted(gt):
            if name not in self.catalogue:
                continue
            t = gt[name].transform
            x, y = t.translation.x, t.translation.y
            p = self.params
            if not (p.roi_x[0] <= x <= p.roi_x[1] and p.roi_y[0] <= y <= p.roi_y[1]):
                continue
            spec = self.catalogue[name]
            d = DetectedObject()
            k = counts.get(spec['color'], 0)
            counts[spec['color']] = k + 1
            d.id = f"{spec['color']}_{k}"
            d.color, d.shape = spec['color'], spec['shape']
            d.pose.position.x, d.pose.position.y, d.pose.position.z = x, y, t.translation.z
            yaw = 0.0 if spec['shape'] == 'cylinder' else yaw_from_quat(t.rotation)
            d.pose.orientation.z = math.sin(yaw / 2.0)
            d.pose.orientation.w = math.cos(yaw / 2.0)
            d.dimensions.x, d.dimensions.y, d.dimensions.z = map(float, spec['size'])
            d.confidence = 1.0
            out.objects.append(d)
        return out

    def _broadcast(self, dets: DetectedObjectArray):
        tfs = []
        for d in dets.objects:
            t = TransformStamped()
            t.header = dets.header
            t.child_frame_id = f'obj/{d.id}'
            t.transform.translation.x = d.pose.position.x
            t.transform.translation.y = d.pose.position.y
            t.transform.translation.z = d.pose.position.z
            t.transform.rotation = d.pose.orientation
            tfs.append(t)
        if tfs:
            self.tf_broadcaster.sendTransform(tfs)

    def _publish_debug(self, rgb_msg, rgb, estimates, K, T):
        img = np.ascontiguousarray(rgb.copy())
        T_cam_world = np.linalg.inv(T)
        for e in estimates:
            c = T_cam_world[:3, :3] @ e.position + T_cam_world[:3, 3]
            u = int(K[0, 0] * c[0] / c[2] + K[0, 2])
            v = int(K[1, 1] * c[1] / c[2] + K[1, 2])
            tip = e.position + 0.05 * np.array([math.cos(e.yaw), math.sin(e.yaw), 0.0])
            ct = T_cam_world[:3, :3] @ tip + T_cam_world[:3, 3]
            ut = int(K[0, 0] * ct[0] / ct[2] + K[0, 2])
            vt = int(K[1, 1] * ct[1] / ct[2] + K[1, 2])
            cv2.circle(img, (u, v), 4, (255, 255, 0), -1)
            cv2.line(img, (u, v), (ut, vt), (255, 255, 0), 2)
            cv2.putText(img, f'{e.id} {e.shape}', (u + 6, v - 6), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, (255, 255, 255), 1)
        msg = Image()
        msg.header = rgb_msg.header
        msg.height, msg.width = img.shape[:2]
        msg.encoding, msg.step = 'rgb8', img.shape[1] * 3
        msg.data = img.tobytes()
        self.debug_pub.publish(msg)


def main():
    rclpy.init()
    node = DetectorNode()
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
        node.cam_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
