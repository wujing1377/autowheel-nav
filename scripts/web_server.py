#!/usr/bin/env python3
import argparse
from collections import deque
import http.server
import json
import math
import time
from pathlib import Path
import struct
import threading
import zlib
from urllib.parse import urlsplit

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import SetParameters
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


class MapCache:
    def __init__(self, simulation=False, self_filtered=False):
        self.simulation = simulation
        self.node = rclpy.create_node('web_map_cache', parameter_overrides=[
            Parameter('use_sim_time', value=simulation)])
        self.lock = threading.Lock()
        self.message = None
        self.revision = 0
        self.costmaps = {}
        self.pending_costmaps = {}
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_group = MutuallyExclusiveCallbackGroup()
        self.stream_group = MutuallyExclusiveCallbackGroup()
        self.vis_group = MutuallyExclusiveCallbackGroup()
        self.subscription = self.node.create_subscription(
            OccupancyGrid, '/map', self.update, qos, callback_group=self.map_group)
        self.tf = Buffer(node=self.node)
        self.tf_listener = TransformListener(self.tf, self.node)
        self.pose_pub = self.node.create_publisher(PoseStamped, '/web/vehicle_pose', 10)
        self.cloud_pub = self.node.create_publisher(String, '/web/cloud', 10)
        self.cloud3d_pub = self.node.create_publisher(String, '/web/cloud3d', 10)
        self.aligned_pub = self.node.create_publisher(String, '/web/aligned_cloud', 10)
        self.ndt_map_pub = self.node.create_publisher(String, '/web/ndt_map', qos)
        self.node.create_subscription(
            PointCloud2, '/ndt_map', self.on_ndt_map, qos, callback_group=self.map_group)
        suffix = '/self_filtered' if self_filtered else ''
        cloud3d_topic = '/lidar_16/filtered_points' if self_filtered else '/lidar_16/points'
        self.node.create_subscription(PointCloud2, cloud3d_topic,
                                      lambda msg: self.on_cloud(msg, 'cloud3d'), qos_profile_sensor_data,
                                      callback_group=self.stream_group)
        self.node.create_subscription(PointCloud2, '/lidar_16/obstacle_points',
                                      lambda msg: self.on_cloud(msg, 'obstacle3d'), qos_profile_sensor_data,
                                      callback_group=self.stream_group)
        self.node.create_subscription(PointCloud2, '/lidar_16/ground_points',
                                      lambda msg: self.on_cloud(msg, 'ground3d'), qos_profile_sensor_data,
                                      callback_group=self.stream_group)
        for side in ('left', 'right'):
            self.node.create_subscription(LaserScan, '/scan_' + side + suffix,
                                          lambda msg, side=side: self.on_scan(msg, side), qos_profile_sensor_data,
                                          callback_group=self.stream_group)
        self.node.create_subscription(LaserScan, '/scan_nav',
                                      lambda msg: self.on_scan(msg, 'nav'), qos_profile_sensor_data,
                                      callback_group=self.stream_group)
        cost_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        for kind in ('local', 'global'):
            self.node.create_subscription(OccupancyGrid, f'/{kind}_costmap/costmap',
                                          lambda msg, kind=kind: self.update_costmap(kind, msg), cost_qos,
                                          callback_group=self.stream_group)
        self.node.create_subscription(PointCloud2, '/ndt/points_aligned', self.on_aligned, qos_profile_sensor_data,
                                      callback_group=self.stream_group)
        self.streams = {}
        self.last_pose_stamp = None
        self.node.create_timer(0.1, self.update_visualization, callback_group=self.vis_group)

    @staticmethod
    def xy(points):
        return np.round(points[:, :2].astype(float), 3).flatten().tolist()

    @staticmethod
    def xyz(points, max_points=750):
        if not len(points):
            return []
        step = max(1, (len(points) + max_points - 1) // max_points)
        return np.round(points[::step, :3].astype(float), 2).flatten().tolist()

    @staticmethod
    def points(msg):
        points = read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        points = points[np.isfinite(points).all(axis=1)]
        return points[::max(1, (len(points) + 1499) // 1500)]

    def enqueue(self, key, header, points, range_mask=None):
        with self.lock:
            self.streams.setdefault(key, deque(maxlen=1)).append((header, points, range_mask))

    def on_cloud(self, msg, key):
        if key == 'ground3d':
            if self.cloud3d_pub.get_subscription_count() == 0:
                return
        elif self.cloud_pub.get_subscription_count() == 0 and self.cloud3d_pub.get_subscription_count() == 0:
            return
        self.enqueue(key, msg.header, msg)

    def on_scan(self, msg, side):
        if self.cloud_pub.get_subscription_count() == 0:
            return
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        ranges, angles = ranges[valid], angles[valid]
        points = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles), np.zeros(len(ranges))))
        self.enqueue('scan_' + side, msg.header, points, (ranges >= 0.15) & (ranges <= 6.0))

    def transform(self, points, header, frame):
        if header.frame_id == frame:
            return points
        tr = self.tf.lookup_transform(frame, header.frame_id, Time.from_msg(header.stamp)).transform
        q, t = tr.rotation, tr.translation
        axis = np.array([q.x, q.y, q.z])
        cross = 2 * np.cross(axis, points)
        return points + q.w * cross + np.cross(axis, cross) + [t.x, t.y, t.z]

    def publish_stream(self, key, header, points, layer_mask):
        if isinstance(points, PointCloud2):
            points = self.points(points)
            if not len(points):
                return True
        try:
            relative = self.transform(points, header, 'base_link')
        except TransformException:
            return False
        if key == 'ground3d':
            if self.cloud3d_pub.get_subscription_count() > 0:
                dists = np.hypot(relative[:, 0], relative[:, 1])
                near = relative[(dists >= 0.4) & (dists <= 16.0)]
                self.cloud3d_pub.publish(String(data=json.dumps(
                    {'gnd': self.xyz(near, 550)}, separators=(',', ':'))))
            return True
        if key == 'obstacle3d':
            if self.cloud3d_pub.get_subscription_count() > 0:
                dists = np.hypot(relative[:, 0], relative[:, 1])
                near = relative[(dists >= 0.35) & (dists <= 16.0)]
                self.cloud3d_pub.publish(String(data=json.dumps(
                    {'obs': self.xyz(near, 750)}, separators=(',', ':'))))
            if self.cloud_pub.get_subscription_count() == 0:
                return True
        try:
            in_map = self.transform(points, header, 'map')
        except TransformException:
            in_map = None
        if key == 'cloud3d':
            if self.cloud_pub.get_subscription_count() == 0:
                return True
            packet = {'preview': self.xy(relative)}
            if in_map is not None:
                packet['map'] = self.xy(in_map)
        elif key.startswith('scan_'):
            packet = {'source': key, 'base': self.xy(relative)}
            if in_map is not None:
                packet.update(scan2d=self.xy(in_map), obstacle2d=self.xy(in_map[layer_mask]))
        else:
            if in_map is None:
                return False
            try:
                sensor = self.tf.lookup_transform(header.frame_id, 'lidar_16_link', Time.from_msg(header.stamp)).transform.translation
                distances = np.linalg.norm(points - [sensor.x, sensor.y, sensor.z], axis=1)
            except TransformException:
                return False
            mask = (distances >= 0.3) & (distances <= 10.0)
            packet = {'obstacle3d': self.xy(in_map[mask])}
        self.cloud_pub.publish(String(data=json.dumps(packet, separators=(',', ':'))))
        return True

    def update_costmap(self, kind, msg):
        with self.lock:
            self.pending_costmaps.setdefault(kind, deque(maxlen=4)).append((msg, time.monotonic()))

    def project_costmap(self, msg):
        info = map_info(msg)
        if msg.header.frame_id != 'map':
            try:
                tr = self.tf.lookup_transform('map', msg.header.frame_id, Time.from_msg(msg.header.stamp)).transform
            except TransformException:
                return
            q, t = tr.rotation, tr.translation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            position = info['origin']['position']
            orientation = info['origin']['orientation']
            original = math.atan2(2 * (orientation['w'] * orientation['z'] + orientation['x'] * orientation['y']),
                                  1 - 2 * (orientation['y']**2 + orientation['z']**2))
            c, s = math.cos(yaw), math.sin(yaw)
            x, y = position['x'], position['y']
            position.update(x=t.x + c*x - s*y, y=t.y + s*x + c*y)
            orientation.update(x=0.0, y=0.0, z=math.sin((yaw + original)/2), w=math.cos((yaw + original)/2))
        return info

    def update_costmap_frames(self):
        with self.lock:
            pending = {kind: list(frames) for kind, frames in self.pending_costmaps.items()}
        for kind, frames in pending.items():
            for msg, received in reversed(frames):
                if time.monotonic() - received >= 3.0:
                    break
                info = self.project_costmap(msg)
                if info is None:
                    continue
                with self.lock:
                    queue = self.pending_costmaps.get(kind)
                    if queue is None:
                        break
                    self.costmaps[kind] = (msg, info, received)
                    while queue and queue[0][1] <= received:
                        queue.popleft()
                break

    def costmap_frame(self, kind):
        with self.lock:
            frame = self.costmaps.get(kind)
            return frame[:2] if frame and time.monotonic() - frame[2] < 3.0 else None

    def on_aligned(self, msg):
        if self.aligned_pub.get_subscription_count() > 0 and msg.header.frame_id == 'map':
            self.aligned_pub.publish(String(data=json.dumps(self.xy(self.points(msg)), separators=(',', ':'))))

    def on_ndt_map(self, msg):
        pts = read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = pts[np.isfinite(pts).all(axis=1)]
        step = max(1, (len(pts) + 2499) // 2500)
        self.ndt_map_pub.publish(String(data=json.dumps({'points': self.xy(pts[::step])}, separators=(',', ':'))))

    def update_visualization(self):
        self.update_costmap_frames()
        try:
            pose_tf = self.tf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            pose_tf = None
        if pose_tf is not None and self.simulation:
            now = self.node.get_clock().now()
            age = (now - Time.from_msg(pose_tf.header.stamp)).nanoseconds * 1e-9
            if now.nanoseconds == 0 or not -0.10 <= age <= 0.8:
                pose_tf = None
        if pose_tf is not None and pose_tf.header.stamp != self.last_pose_stamp:
            pose = PoseStamped(header=pose_tf.header)
            translation = pose_tf.transform.translation
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = translation.x, translation.y, translation.z
            pose.pose.orientation = pose_tf.transform.rotation
            self.pose_pub.publish(pose)
            self.last_pose_stamp = pose.header.stamp
        with self.lock:
            streams = {key: list(values) for key, values in self.streams.items()}
        for key, pending in streams.items():
            for header, points, mask in reversed(pending):
                if self.publish_stream(key, header, points, mask):
                    with self.lock:
                        current = self.streams.get(key)
                        if current:
                            while current and Time.from_msg(current[0][0].stamp) <= Time.from_msg(header.stamp):
                                current.popleft()
                    break

    def update(self, msg):
        with self.lock:
            if self.message is None:
                self.node.get_logger().info('map cached')
            self.message = msg
            self.revision += 1

    def frame(self):
        with self.lock:
            return self.message, self.revision

    def snapshot(self):
        with self.lock:
            return self.message

    def clear(self):
        with self.lock:
            self.message = None
            self.streams.clear()
            self.costmaps.clear()
            self.pending_costmaps.clear()
            self.revision += 1
        self.tf.clear()
        self.last_pose_stamp = None
        self.ndt_map_pub.publish(String(data='{"points":[]}'))


def png_chunk(kind, data):
    return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data))


def map_info(msg):
    return {
        'resolution': msg.info.resolution,
        'width': msg.info.width,
        'height': msg.info.height,
        'origin': {
            'position': {
                'x': msg.info.origin.position.x,
                'y': msg.info.origin.position.y,
                'z': msg.info.origin.position.z,
            },
            'orientation': {
                'x': msg.info.origin.orientation.x,
                'y': msg.info.origin.orientation.y,
                'z': msg.info.origin.orientation.z,
                'w': msg.info.origin.orientation.w,
            },
        },
    }


def map_png(msg, costmap=False):
    width = msg.info.width
    height = msg.info.height
    grid = np.asarray(msg.data, dtype=np.int8).reshape((height, width))[::-1]
    if costmap:
        rgba = np.zeros((height, width, 4), dtype=np.uint8)
        cost = grid.astype(np.int16)
        inf_mask = (cost > 0) & (cost < 99)
        if np.any(inf_mask):
            t = cost[inf_mask].astype(np.float32) / 98.0
            rgba[inf_mask, 0] = (245.0 + 4.0 * t).astype(np.uint8)
            rgba[inf_mask, 1] = (180.0 - 95.0 * t).astype(np.uint8)
            rgba[inf_mask, 2] = (24.0 + 18.0 * t).astype(np.uint8)
            rgba[inf_mask, 3] = (26.0 + 144.0 * (t ** 0.85)).astype(np.uint8)
        ins_mask = cost == 99
        if np.any(ins_mask):
            rgba[ins_mask] = (239, 68, 68, 190)
        lethal_mask = cost >= 100
        if np.any(lethal_mask):
            rgba[lethal_mask] = (244, 63, 94, 225)
        raw = rgba.reshape((height, width * 4))
        buf = np.empty((height, width * 4 + 1), dtype=np.uint8)
        buf[:, 0] = 0
        buf[:, 1:] = raw
        ihdr = struct.pack('>IIBBBBB', width, height, 8, 6, 0, 0, 0)
    else:
        buf = np.empty((height, width + 1), dtype=np.uint8)
        buf[:, 0] = 0
        soft_shade = np.clip(38 + (grid.astype(np.int16) * 7) // 10, 42, 86)
        buf[:, 1:] = np.where(
            grid < 0, 13,
            np.where(grid == 0, 34, np.where(grid >= 100, 148, soft_shade))
        ).astype(np.uint8)
        ihdr = struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + png_chunk(b'IHDR', ihdr) +
            png_chunk(b'IDAT', zlib.compress(buf.tobytes(), 1)) + png_chunk(b'IEND', b''))


class DashboardHandler(http.server.SimpleHTTPRequestHandler):
    map_cache = None
    workflow = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(Path(__file__).resolve().parents[1] / 'web'), **kwargs)

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        super().end_headers()

    def send_bytes(self, content_type, body, status=200):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_json(self, payload, status=200):
        self.send_bytes('application/json', json.dumps(payload, ensure_ascii=False).encode(), status)

    def do_POST(self):
        if self.path != '/workflow/action' or self.workflow is None:
            self.send_json({'error': 'workflow is not enabled'}, 404)
            return
        origin = self.headers.get('Origin')
        if origin and urlsplit(origin).netloc != self.headers.get('Host'):
            self.send_json({'error': 'cross-origin workflow requests are forbidden'}, 403)
            return
        if not origin and self.client_address[0] not in ('127.0.0.1', '::1'):
            self.send_json({'error': 'remote workflow requests require same-origin browser access'}, 403)
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 4096 or self.headers.get_content_type() != 'application/json':
                raise ValueError('workflow requires a JSON body of at most 4096 bytes')
            payload = json.loads(self.rfile.read(length))
            self.send_json(self.workflow.submit(payload), 202)
        except (ValueError, TypeError) as error:
            self.send_json({'error': str(error)}, 400)
        except RuntimeError as error:
            self.send_json({'error': str(error)}, 409)

    def do_GET(self):
        url = urlsplit(self.path)
        path = url.path
        if self.workflow and path in ('/', '/setup.html', '/index.html', '/imu-calibration.html', '/navigation.html'):
            target = self.workflow.session_page()
            if path == '/':
                self.path = target
            elif path != target:
                self.send_response(302)
                self.send_header('Location', target + ('?' + url.query if url.query else ''))
                self.end_headers()
                return
        if path == '/workflow/hardware':
            if self.workflow and self.workflow.hardware:
                self.send_json(self.workflow.hardware_inventory())
            else:
                self.send_json({'error': '硬件选项不可用'}, 404)
            return
        if path == '/workflow/status':
            self.send_json(self.workflow.snapshot() if self.workflow else {'enabled': False})
            return
        if path == '/health':
            self.send_json({'status': 'ok'})
            return
        if path == '/assets/wheelchair.glb':
            glb = Path(__file__).resolve().parents[1] / 'src/autowheel_description/models/wheelchair/wheelchair.glb'
            if not glb.is_file():
                self.send_response(404)
                self.end_headers()
                return
            self.send_bytes('model/gltf-binary', glb.read_bytes())
            return
        if path == '/map_info.json':
            msg = self.map_cache.snapshot()
            if msg is None:
                self.send_response(204)
                self.end_headers()
                return
            info = map_info(msg)
            self.send_bytes('application/json', json.dumps(info).encode())
            return
        if path in ('/map_layer/local.png', '/map_layer/global.png'):
            frame = self.map_cache.costmap_frame(path.split('/')[-1].split('.')[0])
            if not frame:
                self.send_response(204)
                self.end_headers()
                return
            msg, info = frame
            body = map_png(msg, costmap=True)
            self.send_response(200)
            self.send_header('Content-Type', 'image/png')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('X-Map-Info', json.dumps(info, separators=(',', ':')))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == '/map_frame.png':
            msg, revision = self.map_cache.frame()
            tag = f'"{revision}"'
            if msg is None or self.headers.get('If-None-Match') == tag:
                self.send_response(204)
                self.end_headers()
                return
            image = map_png(msg)
            self.send_response(200)
            self.send_header('Content-Type', 'image/png')
            self.send_header('Content-Length', str(len(image)))
            self.send_header('ETag', tag)
            self.send_header('X-Map-Info', json.dumps(map_info(msg), separators=(',', ':')))
            self.end_headers()
            self.wfile.write(image)
            return
        if path == '/map_image.png':
            msg = self.map_cache.snapshot()
            if msg is None:
                self.send_response(204)
                self.end_headers()
                return
            self.send_bytes('image/png', map_png(msg))
            return
        super().do_GET()


class KinematicSimWorkflow:
    """Lightweight workflow status/action shim for Autoware-style kinematic simulation."""

    hardware = False

    def __init__(self, map_cache, bridge_port=9091, map_label='kinematic_sim', web_port=8080):
        self.node = map_cache.node
        self.web_port = int(web_port)
        self.bridge_port = int(bridge_port)
        self.map_label = map_label or 'kinematic_sim'
        self.lock = threading.Lock()
        self.pose = None
        self.pose_ts = 0.0
        self.vx = 0.0
        self.wz = 0.0
        self.z = 0.0
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.navigation_ready = False
        self.nav_speed_mps = 0.50
        self.controller_params = self.node.create_client(
            SetParameters, '/controller_server/set_parameters',
            callback_group=map_cache.vis_group)
        ready_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(
            Odometry, '/ekf/odom', self._on_odom, 10, callback_group=map_cache.stream_group)
        self.node.create_subscription(
            Bool, '/autowheel/navigation_ready', self._on_ready, ready_qos,
            callback_group=map_cache.map_group)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        sinp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
        pitch = math.asin(sinp)
        roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        with self.lock:
            self.pose = [p.x, p.y, yaw]
            self.z = p.z
            self.roll_deg = math.degrees(roll)
            self.pitch_deg = math.degrees(pitch)
            self.vx = msg.twist.twist.linear.x
            self.wz = msg.twist.twist.angular.z
            self.pose_ts = time.monotonic()

    def _on_ready(self, msg):
        with self.lock:
            self.navigation_ready = bool(msg.data)

    def session_page(self):
        return '/navigation.html'

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            age_ms = round(max(0.0, (now - self.pose_ts) * 1000.0), 1) if self.pose is not None else None
            fresh = self.pose is not None and (now - self.pose_ts) < 2.0
            pose = list(self.pose) if self.pose else None
            ready = self.navigation_ready
            speed = self.nav_speed_mps
            z, roll_deg, pitch_deg, vx, wz = self.z, self.roll_deg, self.pitch_deg, self.vx, self.wz
        sensor_links = {
            'c16': fresh,
            'n10': fresh,
            'n10_right': fresh,
            'imu': fresh,
            'gnss': False,
        }
        return {
            'enabled': True,
            'hardware': False,
            'kinematic_sim': True,
            'module': 'navigation',
            'status': 'running',
            'busy': False,
            'error': '',
            'session': self.map_label,
            'session_open': True,
            'action': '',
            'saved': False,
            'saved_map': self.map_label,
            'artifact': self.map_label,
            'rosbridge_port': self.bridge_port,
            'ndt_health': 'healthy',
            'keyframes': None,
            'navigation_ready': ready,
            'sensors_fresh': fresh,
            'pose': pose,
            'fused_pose': pose,
            'pose_fresh': fresh,
            'active_sensors': ['c16', 'n10', 'n10_right', 'imu'],
            'environment': {
                'kind': 'simulation',
                'status': 'running',
                'id': 'kinematic_sim',
                'scenarios': [],
                'links': {'simulation': [self.web_port, self.bridge_port]},
                'gui_open': False,
                'base_connected': True,
                'base_state': 'DRIVE',
                'joy_state': 'released',
                'sensors_fresh': fresh,
                'ready': True,
                'sensor_links': sensor_links,
                'imu_calibration_ready': False,
            },
            'settings': {
                'nav_speed_mps': speed,
                'stop_front_m': 1.06,
                'inflation_radius': 0.85,
            },
            'telemetry': {
                'ndt': {
                    'health': 'healthy',
                    'map_state': 'ready',
                    'execution_ms': 4.0,
                    'latency_ms': 6.0,
                    'pose_age_ms': age_ms,
                    'scan_hz': 10.0,
                    'iterations': 1,
                    'converged': True,
                    'rejects': 0,
                    'history': [],
                },
                'ekf': {'ndt_accepted': 1, 'ndt_rejected': 0},
                'sensors': {
                    'c16': {'online': fresh, 'hz': 10.0 if fresh else None, 'age_s': 0.0 if fresh else None},
                    'n10': {'online': fresh, 'hz': 10.0 if fresh else None, 'age_s': 0.0 if fresh else None},
                    'n10_right': {'online': fresh, 'hz': 10.0 if fresh else None, 'age_s': 0.0 if fresh else None},
                    'imu': {'online': fresh, 'hz': 50.0 if fresh else None, 'age_s': 0.0 if fresh else None},
                    'gnss': {'online': False, 'hz': None, 'age_s': None},
                },
                'base': {
                    'connected': True,
                    'state': 'DRIVE',
                    'stop_latched': False,
                    'trim': {},
                },
                'z_m': round(z, 3),
                'roll_deg': round(roll_deg, 2),
                'pitch_deg': round(pitch_deg, 2),
                'vx_mps': round(vx, 3),
                'wz_radps': round(wz, 3),
            },
        }

    def submit(self, payload):
        action = payload.get('action')
        if action == 'set_navigation_speed':
            val = max(0.10, min(1.20, float(payload.get('nav_speed_mps', 0.50))))
            with self.lock:
                self.nav_speed_mps = val
            if self.controller_params.service_is_ready():
                req = SetParameters.Request(parameters=[
                    Parameter('FollowPath.vx_max', value=val).to_parameter_msg()
                ])
                self.controller_params.call_async(req)
            return {'accepted': True, 'nav_speed_mps': val}
        return {'accepted': True, 'action': action}

    def close(self):
        pass


def main():
    parser = argparse.ArgumentParser(description='Serve the nav car LAN dashboard')
    parser.add_argument('--bind', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--workflow', action='store_true')
    parser.add_argument('--hardware', action='store_true')
    parser.add_argument('--kinematic-sim', action='store_true')
    parser.add_argument('--bridge-port', type=int, default=9091)
    parser.add_argument('--map-label', default='kinematic_sim')
    for name in ('simulation-port', 'simulation-bridge', 'hardware-port', 'hardware-bridge'):
        parser.add_argument('--' + name, type=int)
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    cache = MapCache(simulation=args.workflow and not args.hardware, self_filtered=args.workflow)
    DashboardHandler.map_cache = cache
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(cache.node)
    def spin_ros():
        try:
            executor.spin()
        except rclpy.executors.ExternalShutdownException:
            pass

    server = http.server.ThreadingHTTPServer((args.bind, args.port), DashboardHandler)
    ros_thread = threading.Thread(target=spin_ros, daemon=True)
    ros_thread.start()
    if args.workflow:
        from workflow import Workflow
        links = {'simulation': [args.simulation_port, args.simulation_bridge],
                 'hardware': [args.hardware_port, args.hardware_bridge]}
        DashboardHandler.workflow = Workflow(cache, hardware=args.hardware, links=links)
    elif args.kinematic_sim:
        DashboardHandler.workflow = KinematicSimWorkflow(
            cache, bridge_port=args.bridge_port, map_label=args.map_label, web_port=args.port)
    import signal
    shutting_down = False
    def stop_server(signum, frame):
        nonlocal shutting_down
        if shutting_down:
            return
        shutting_down = True
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, stop_server)
    signal.signal(signal.SIGTERM, stop_server)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, stop_server)
    print(f'Nav Car dashboard: http://{args.bind}:{args.port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        shutting_down = True
        for sig_name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
            sig = getattr(signal, sig_name, None)
            if sig is not None:
                signal.signal(sig, signal.SIG_IGN)
        server.server_close()
        try:
            if DashboardHandler.workflow:
                DashboardHandler.workflow.close()
        finally:
            rclpy.try_shutdown()
            ros_thread.join(timeout=2)
            cache.node.destroy_node()


if __name__ == '__main__':
    main()
