#!/usr/bin/env python3
"""Full end-to-end simulation E2E suite mirroring real wheelchair workflow.

Covers:
  Stage 0: Deployment-aware launcher in simulation mode + all 5 sensors/base telemetry
  Stage 1: Drive calibration (hand-push local map -> lock -> virtual gamepad A-mode -> apply)
  Stage 2: Autonomous "navigate while mapping" loop around the campus central flowerbed
  Stage 3: Saved-map handoff navigation across the flowerbed obstacle with MPPI + live safety tuning
"""

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rcl_interfaces.srv import GetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

sys.path.insert(0, str(Path(__file__).resolve().parent))
from autowheel_control.drive_feedforward import DriveFeedforward
from autowheel_control.xbox_gamepad import apply_deadzone, shape_curve
from simulation_reference import SimulationReference


def http_json(base_url, path, payload=None, timeout=10.0):
    data = json.dumps(payload).encode('utf-8') if payload is not None else None
    headers = {'Content-Type': 'application/json'} if data is not None else {}
    req = urllib.request.Request(base_url + path, data=data, headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as err:
        return err.code, json.loads(err.read().decode('utf-8'))
    except (urllib.error.URLError, ConnectionError, TimeoutError, OSError) as err:
        return 0, {'error': str(err)}


def http_code(base_url, path):
    class NoRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, req, fp, code, msg, headers, newurl):
            return None
    opener = urllib.request.build_opener(NoRedirect)
    try:
        with opener.open(base_url + path, timeout=5.0) as resp:
            return resp.status
    except urllib.error.HTTPError as err:
        return err.code
    except (urllib.error.URLError, ConnectionError, TimeoutError, OSError):
        return 0


def yaw_quat(yaw):
    return {'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2.0), 'w': math.cos(yaw / 2.0)}


def check_reverse_steering_alignment():
    """Verify normal-mode (B) reverse steering matches A-mode wheel asymmetry."""
    # Back-left on stick: forward < 0, yaw > 0
    fwd = apply_deadzone(0.8, 0.12) * -1.0  # -0.77 -> back
    yaw = apply_deadzone(-0.6, 0.12) * -1.0  # +0.54 -> left
    assert fwd < 0.0 and yaw > 0.0
    yaw_aligned = -yaw if fwd < 0.0 else yaw
    ang = shape_curve(yaw_aligned, 0.5)
    assert ang < 0.0, f'Expected CW (<0) angular target on back-left stick, got {ang}'


def main():
    parser = argparse.ArgumentParser(description='Full wheelchair simulation workflow E2E')
    parser.add_argument('--port', type=int, default=None)
    parser.add_argument('--bridge-port', type=int, default=None)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--skip-calibration', action='store_true')
    parser.add_argument('--gui', action='store_true', help='Open Gazebo 3D GUI window during E2E')
    parser.add_argument('--watch', action='store_true', help='Interactive watch mode: port 8080/9090 + Gazebo GUI + stage pauses + keep-alive')
    parser.add_argument('--keep-alive', action='store_true', help='Keep Web UI and Gazebo open after E2E passes until Ctrl+C')
    parser.add_argument('--start-delay', type=float, default=None, help='Seconds to wait after environment startup before Stage 1')
    parser.add_argument('--step-delay', type=float, default=None, help='Seconds to pause between major stages')
    args = parser.parse_args()

    if args.watch:
        args.gui = True
        args.keep_alive = True
        if args.port is None:
            args.port = 8080
        if args.bridge_port is None:
            args.bridge_port = 9090
        if args.start_delay is None:
            args.start_delay = 6.0
        if args.step_delay is None:
            args.step_delay = 2.5
    else:
        if args.port is None:
            args.port = 18080
        if args.bridge_port is None:
            args.bridge_port = 19090
        if args.start_delay is None:
            args.start_delay = 0.0
        if args.step_delay is None:
            args.step_delay = 0.0

    root = Path(__file__).resolve().parents[1]
    if not os.environ.get('ROS_DOMAIN_ID'):
        os.environ['ROS_DOMAIN_ID'] = '67'
    if not os.environ.get('GZ_PARTITION'):
        os.environ['GZ_PARTITION'] = 'autowheel-workflow-e2e'
    os.environ.setdefault('GZ_IP', '127.0.0.1')
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
    os.environ.pop('FASTDDS_BUILTIN_TRANSPORTS', None)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['CYCLONEDDS_URI'] = f"file://{root / 'src/autowheel_bringup/config/cyclonedds_local.xml'}"

    check_reverse_steering_alignment()
    factory = DriveFeedforward(str(root / 'calibration/drive.json'))
    assert abs(factory.duty(1.0) - 0.5) < 0.02, f'Expected duty(1.0 m/s) ~ 0.5, got {factory.duty(1.0)}'

    out_dir = (args.output or root / 'log/workflow_e2e' / ('full-e2e-' + datetime.now().strftime('%Y%m%d-%H%M%S'))).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    base_url = f'http://127.0.0.1:{args.port}'

    dash_log = (out_dir / 'dashboard.log').open('w', encoding='utf-8')
    dash_env = os.environ.copy()
    dash_env['PYTHONUNBUFFERED'] = '1'
    dash = subprocess.Popen(
        ['bash', str(root / 'scripts/run_workflow_dashboard.sh'), '--sim', str(args.port), str(args.bridge_port)],
        cwd=root, env=dash_env, stdout=dash_log, stderr=subprocess.STDOUT, start_new_session=True,
    )

    rclpy.init()
    node = rclpy.create_node('full_workflow_e2e', parameter_overrides=[Parameter('use_sim_time', value=True)])
    exec_ = SingleThreadedExecutor()
    exec_.add_node(node)

    joy_conn_pub = node.create_publisher(Bool, '/joy/connected', 10)
    joy_cmd_pub = node.create_publisher(Twist, '/joy/cmd_vel', 10)
    joy_cal_pub = node.create_publisher(String, '/joy/calibration_state', 10)
    joy_raw_pub = node.create_publisher(Twist, '/joy/raw_wheels', 10)
    joy_rel_pub = node.create_publisher(Empty, '/joy/release', 10)
    goal_pub = node.create_publisher(PoseStamped, '/web/goal_pose', 10)

    state = {'nav_status': '', 'map_cells': 0, 'map_msg': None, 'plans': [], 'collision_stops': 0, 'truth_rows': []}
    truth_ref = None

    def on_nav_status(msg):
        state['nav_status'] = msg.data

    def on_map(msg):
        state['map_msg'] = msg
        state['map_cells'] = sum(1 for v in msg.data if v >= 0)

    def map_cell_free(mx, my):
        grid = state.get('map_msg')
        if grid is None or grid.info.resolution <= 0:
            return False
        info = grid.info
        q = info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = mx - info.origin.position.x, my - info.origin.position.y
        c, s = math.cos(yaw), math.sin(yaw)
        col = math.floor((c * dx + s * dy) / info.resolution)
        row = math.floor((-s * dx + c * dy) / info.resolution)
        return 0 <= col < info.width and 0 <= row < info.height and grid.data[row * info.width + col] == 0

    def on_plan(msg):
        if msg.poses:
            state['plans'].append([(p.pose.position.x, p.pose.position.y) for p in msg.poses])

    map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/web/navigation_status', on_nav_status, 10)
    node.create_subscription(OccupancyGrid, '/map', on_map, map_qos)
    node.create_subscription(NavPath, '/plan', on_plan, 10)

    ctrl_get = node.create_client(GetParameters, '/controller_server/get_parameters')
    local_get = node.create_client(GetParameters, '/local_costmap/local_costmap/get_parameters')
    global_get = node.create_client(GetParameters, '/global_costmap/global_costmap/get_parameters')
    cm_get = node.create_client(GetParameters, '/collision_monitor/get_parameters')

    report = {'passed': False, 'stages': {}, 'output': str(out_dir)}

    def spin_step(dur=0.05):
        end = time.monotonic() + dur
        while time.monotonic() < end:
            exec_.spin_once(timeout_sec=0.01)
            if truth_ref is not None:
                row = truth_ref.latest()
                if row and (not state['truth_rows'] or row[0] > state['truth_rows'][-1][0]):
                    state['truth_rows'].append(row)

    def wait_until(pred, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if dash.poll() is not None:
                raise RuntimeError(f'dashboard exited prematurely while waiting for {label}')
            spin_step(0.1)
            val = pred()
            if val:
                return val
        msg = label() if callable(label) else label
        raise RuntimeError(f'Timeout ({timeout}s) waiting for: {msg}')

    def get_status():
        code, body = http_json(base_url, '/workflow/status')
        if code != 200:
            raise RuntimeError(f'/workflow/status returned HTTP {code}')
        return body

    def act(action, **kwargs):
        code, body = http_json(base_url, '/workflow/action', {'action': action, **kwargs})
        if code not in (200, 202):
            raise RuntimeError(f'action {action} failed ({code}): {body}')
        st = wait_until(lambda: (lambda s: None if s.get('busy') else s)(get_status()), 120.0, f'action {action} finish')
        if st.get('error'):
            raise RuntimeError(f'action {action} error: {st["error"]}')
        return st

    def publish_goal(mx, my, myaw=0.0):
        state['nav_status'] = ''
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x = float(mx)
        msg.pose.position.y = float(my)
        q = yaw_quat(myaw)
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = (
            q['x'], q['y'], q['z'], q['w']
        )
        goal_pub.publish(msg)

    def drive_goal(mx, my, myaw=0.0, timeout=75.0, wait_free=False):
        if wait_free:
            wait_until(lambda: map_cell_free(mx, my), 25.0, f'map cell ({mx}, {my}) free')
        state['nav_status'] = ''
        publish_goal(mx, my, myaw)
        # Wait briefly for Nav2 to leave idle or transition to arriving
        deadline = time.monotonic() + timeout
        saw_active = False
        while time.monotonic() < deadline:
            spin_step(0.2)
            st = get_status()
            ns = state['nav_status']
            if ns and ns not in ('待命', ''):
                saw_active = True
            pose = st.get('pose')
            if pose and math.hypot(pose[0] - mx, pose[1] - my) < 0.40 and ns == '已到达目标':
                return st, ns
            if saw_active and ns == '已到达目标':
                return st, ns
            if saw_active and ('失败' in ns or '取消' in ns):
                raise RuntimeError(f'Navigation goal ({mx}, {my}) failed: {ns}')
        raise RuntimeError(f'Navigation goal ({mx}, {my}) timed out; last status={state["nav_status"]!r}, pose={get_status().get("pose")}')

    def query_param(client, name):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'param service unavailable for {name}')
        fut = client.call_async(GetParameters.Request(names=[name]))
        wait_until(lambda: fut.done(), 6.0, f'get param {name}')
        v = fut.result().values[0]
        if v.type == 2:
            return v.integer_value
        if v.type == 3:
            return v.double_value
        if v.type == 4:
            return v.string_value
        return None

    try:
        # ---- Stage 0: Launcher & Simulation Environment ----
        wait_until(lambda: http_code(base_url, '/workflow/status') == 200, 30.0, 'dashboard HTTP ready')
        for route in ('/setup.html', '/telemetry.js', '/setup.js', '/navigation.js', '/drive-calibration.js', '/workbench.css'):
            assert http_code(base_url, route) == 200, f'{route} did not return 200'
        assert http_code(base_url, '/navigation.html') == 302, 'idle /navigation.html should redirect to /setup.html'

        st0 = get_status()
        assert st0['environment']['kind'] == 'simulation', f'expected simulation workbench, got {st0["environment"]["kind"]}'
        if args.gui or args.watch:
            print(f'[E2E] 浏览器观摩地址: {base_url}/setup.html （请保持网页打开，将自动随 Stage 1 -> Stage 2 -> Stage 3 切换）', flush=True)
        st0 = act('start_environment', scenario='campus', gui=bool(args.gui))
        assert st0['environment']['status'] == 'running' and st0['environment']['ready'], st0['environment']
        truth_ref = SimulationReference()
        wait_until(lambda: all(get_status()['telemetry']['sensors'].get(k, {}).get('online') for k in ('c16', 'imu', 'n10', 'n10_right', 'gnss')),
                   25.0, lambda: f"all 5 simulated sensors online (got {get_status()['telemetry']['sensors']})")
        st0 = get_status()
        assert st0['telemetry']['base']['connected'] is True
        assert st0['telemetry']['base']['trim']['queried'] is True
        assert st0['environment']['joy_state'] == 'released'
        report['stages']['stage0_env'] = {'passed': True, 'sensors': st0['telemetry']['sensors']}
        print('[E2E] Stage 0 passed: simulation workbench + 5 sensors + aligned motor ready', flush=True)
        if args.start_delay > 0.0:
            print(f'[E2E] 等待 {args.start_delay:.1f}s 以便浏览器与 Gazebo GUI 就绪…', flush=True)
            spin_step(args.start_delay)

        # ---- Stage 1: Real-Flow Drive Calibration ----
        cal_path = 'calibration/drive.json'
        if not args.skip_calibration:
            st1 = act('start_drive_calibration')
            assert st1['module'] == 'drive_calibration' and st1['session_open']
            wait_until(lambda: get_status()['ndt_health'] == 'healthy', 30.0, 'calibration NDT healthy')
            # Drive forward via virtual gamepad (B-mode) to build local keyframes (>= 3 at 0.60m spacing)
            def pub_joy_vel(vx, wz=0.0):
                joy_conn_pub.publish(Bool(data=True))
                joy_cal_pub.publish(String(data=json.dumps({
                    'connected': True, 'mode': 'velocity', 'armed': False,
                    'gear_index': 1, 'gear_duty': 0.4, 'gears': [0.2, 0.4, 0.6, 0.8, 1.0],
                    'target_left': 0.0, 'target_right': 0.0, 'cmd_left': 0.0, 'cmd_right': 0.0,
                    'ramped_settled': False, 'braking': False, 'wait_neutral': False,
                })))
                tw = Twist()
                tw.linear.x = float(vx)
                tw.angular.z = float(wz)
                joy_cmd_pub.publish(tw)

            t_seed = time.monotonic()
            while time.monotonic() - t_seed < 14.0:
                pub_joy_vel(0.55)
                spin_step(0.1)
                if (get_status().get('keyframes') or 0) >= 3:
                    break
            pub_joy_vel(0.0)
            joy_rel_pub.publish(Empty())
            spin_step(0.5)
            wait_until(lambda: (get_status().get('keyframes') or 0) >= 3, 10.0, 'calibration keyframes >= 3')

            st1 = act('drive_lock_map')
            assert st1['drive_calibration']['map_locked'] is True

            # Exercise virtual gamepad A-mode segment recording (forward, reverse, spin_ccw, spin_cw)
            def pub_joy_raw(left, right, settled=True):
                joy_conn_pub.publish(Bool(data=True))
                joy_cal_pub.publish(String(data=json.dumps({
                    'connected': True, 'mode': 'calibration_raw', 'armed': True,
                    'gear_index': 1, 'gear_duty': 0.4, 'gears': [0.2, 0.4, 0.6, 0.8, 1.0],
                    'target_left': left, 'target_right': right,
                    'cmd_left': left, 'cmd_right': right,
                    'ramped_settled': settled, 'braking': False, 'wait_neutral': False,
                })))
                rw = Twist()
                rw.linear.x = float(left)
                rw.linear.y = float(right)
                joy_raw_pub.publish(rw)

            for left, right, secs in ((0.4, 0.4, 3.0), (-0.4, -0.4, 3.0), (-0.1, 0.1, 3.0), (0.1, -0.1, 3.0)):
                t0 = time.monotonic()
                while time.monotonic() - t0 < secs:
                    pub_joy_raw(left, right, True)
                    spin_step(0.05)
                t0 = time.monotonic()
                while time.monotonic() - t0 < 1.4:
                    pub_joy_raw(0.0, 0.0, False)
                    spin_step(0.05)

            joy_cal_pub.publish(String(data=json.dumps({
                'connected': True, 'mode': 'velocity', 'armed': False,
                'gear_index': 1, 'gear_duty': 0.4, 'gears': [0.2, 0.4, 0.6, 0.8, 1.0],
                'target_left': 0.0, 'target_right': 0.0, 'cmd_left': 0.0, 'cmd_right': 0.0,
                'ramped_settled': False, 'braking': False, 'wait_neutral': False,
            })))
            joy_rel_pub.publish(Empty())
            spin_step(0.3)

            st1 = wait_until(lambda: (lambda s: s if s['drive_calibration'].get('straight_ready') else None)(get_status()),
                             15.0, 'calibration straight_ready')
            assert len(st1['drive_calibration']['segments']) >= 2
            st1 = act('drive_apply')
            assert st1['drive_calibration']['applied'] is True
            assert (root / 'calibration/active_sim_drive.json').is_file()
            cal_path = st1['session'] + '/drive.json'
            # Return near spawn origin before ending Stage 1 so campus map frame aligns cleanly
            t_ret = time.monotonic()
            while time.monotonic() - t_ret < 18.0:
                pose = get_status().get('pose')
                if not pose:
                    pub_joy_vel(-0.55)
                    spin_step(0.1)
                    continue
                rx, ry, ryaw = pose
                dist = math.hypot(rx, ry)
                if dist < 0.35 and abs(math.atan2(math.sin(ryaw), math.cos(ryaw))) < 0.20:
                    break
                if dist >= 0.35:
                    target_heading = math.atan2(-ry, -rx)
                    err = math.atan2(math.sin(target_heading - ryaw), math.cos(target_heading - ryaw))
                    if abs(err) > 2.2:
                        # Target is behind the wheelchair: reverse smoothly toward origin.
                        rev_err = math.atan2(math.sin(target_heading + math.pi - ryaw), math.cos(target_heading + math.pi - ryaw))
                        pub_joy_vel(-min(0.55, 0.30 + 0.35 * dist), max(-0.6, min(0.6, 1.2 * rev_err)))
                    else:
                        pub_joy_vel(min(0.55, 0.30 + 0.35 * dist) if abs(err) < 0.8 else 0.0, max(-0.7, min(0.7, 1.4 * err)))
                else:
                    yaw_err = math.atan2(math.sin(-ryaw), math.cos(-ryaw))
                    pub_joy_vel(0.0, max(-0.6, min(0.6, 1.4 * yaw_err)))
                spin_step(0.1)
            pub_joy_vel(0.0)
            joy_rel_pub.publish(Empty())
            spin_step(0.4)
            act('stop')
            report['stages']['stage1_calibration'] = {'passed': True, 'segments': len(st1['drive_calibration']['segments'])}
            print(f'[E2E] Stage 1 passed: manual calibration recorded {len(st1["drive_calibration"]["segments"])} segments', flush=True)
            if args.step_delay > 0.0:
                spin_step(args.step_delay)

        # ---- Stage 2: Autonomous Navigate-While-Mapping around Central Flowerbed ----
        st2 = act('start_mapping', artifact=cal_path,
                  sensors={'n10': True, 'gnss': True},
                  settings={'nav_speed_mps': 0.65, 'stop_front_m': 1.06, 'inflation_radius': 0.85, 'min_obstacle_height': 0.08})
        wait_until(lambda: get_status().get('navigation_ready'), 60.0, 'mapping Nav2 ready')
        assert http_code(base_url, '/navigation.html') == 200
        assert query_param(ctrl_get, 'FollowPath.plugin') == 'nav2_rotation_shim_controller::RotationShimController'
        assert query_param(ctrl_get, 'FollowPath.primary_controller') == 'nav2_mppi_controller::MPPIController'

        # Fountain basin in campus.sdf is at world (24, 20), r=2.70m -> map (0.0, 17.0)
        mapping_loop = [
            (0.0, 5.5, 1.57),
            (0.0, 11.5, 1.57),
            (-2.5, 13.5, 2.20),
            (-4.0, 17.0, 1.57),
            (-3.5, 21.5, 0.78),
            (0.0, 23.0, 0.0),
            (3.5, 21.5, -0.78),
            (4.0, 17.0, -1.57),
            (2.5, 13.5, -2.50),
            (0.0, 11.5, 3.14),
        ]
        for gx, gy, gyaw in mapping_loop:
            drive_goal(gx, gy, gyaw, timeout=85.0, wait_free=True)
        spin_step(1.0)
        st2 = act('save_map', name='campus-flowerbed-e2e')
        assert st2['saved'] is True and st2['keyframes'] >= 8
        assert state['map_cells'] > 500, f'too few mapped cells: {state["map_cells"]}'
        min_clear_map = min(
            math.hypot(r[1] - 24.0, r[2] - 20.0) - 2.70 - 0.30
            for r in state['truth_rows']
        ) if state['truth_rows'] else 99.0
        assert min_clear_map > 0.05, f'Wheelchair hit flowerbed during mapping! clearance={min_clear_map:.3f}m'
        report['stages']['stage2_mapping'] = {
            'passed': True, 'keyframes': st2['keyframes'],
            'map_cells': state['map_cells'], 'min_flowerbed_clearance_m': round(min_clear_map, 3),
        }
        print(f'[E2E] Stage 2 passed: mapped flowerbed loop ({st2["keyframes"]} KF, clearance {min_clear_map:.2f}m)', flush=True)
        if args.step_delay > 0.0:
            spin_step(args.step_delay)

        # ---- Stage 3: Handoff Navigation + MPPI Detour + Dynamic Safety Tuning ----
        state['plans'].clear()
        st3 = act('handoff_navigation', settings={
            'nav_speed_mps': 0.65, 'stop_front_m': 1.06, 'inflation_radius': 0.85, 'min_obstacle_height': 0.08
        })
        wait_until(lambda: get_status().get('navigation_ready') and get_status().get('ndt_health') == 'healthy',
                   100.0, 'navigation handoff ready & NDT healthy')

        # Cross-flowerbed goal: straight line from (0, 11.5) to (0, 23.0) passes directly through fountain (0, 17)!
        drive_goal(0.0, 23.0, 1.57, timeout=90.0)
        detour_xs = [abs(x) for path in state['plans'] for x, y in path if 14.5 <= y <= 19.5]
        assert detour_xs and max(detour_xs) > 2.5, f'Expected MPPI/Smac detour around fountain, got max|x|={max(detour_xs, default=0)}'

        # Live tuning of all 4 safety parameters
        st3 = act('set_navigation_speed', settings={
            'nav_speed_mps': 0.80, 'stop_front_m': 1.15, 'inflation_radius': 0.65, 'min_obstacle_height': 0.10
        })
        assert abs(query_param(ctrl_get, 'FollowPath.vx_max') - 0.80) < 1e-3
        assert abs(query_param(local_get, 'inflation_layer.inflation_radius') - 0.65) < 1e-3
        assert abs(query_param(global_get, 'inflation_layer.inflation_radius') - 0.65) < 1e-3
        assert abs(query_param(local_get, 'voxel_layer.lidar_3d.min_obstacle_height') - 0.10) < 1e-3
        assert '1.15' in query_param(cm_get, 'PolygonStop.points')

        # Return navigation at updated speed & inflation
        drive_goal(0.0, 11.5, -1.57, timeout=90.0)
        report['stages']['stage3_navigation'] = {
            'passed': True,
            'max_detour_x_m': round(max(detour_xs), 3),
            'tuned_settings': st3['settings'],
        }
        report['passed'] = True
        print('[E2E] Stage 3 passed: MPPI flowerbed obstacle avoidance + live safety param tuning', flush=True)
        if args.keep_alive:
            print(f'[E2E] 观摩保持模式已开启：请在 {base_url}/navigation.html 与 Gazebo 中继续查看或手工点选目标，按 Ctrl+C 退出…', flush=True)
            try:
                while dash.poll() is None:
                    spin_step(0.5)
            except KeyboardInterrupt:
                print('\n[E2E] 收到退出信号，正在清理仿真与工作台…', flush=True)
        else:
            act('stop')
            act('stop_environment')
    finally:
        (out_dir / 'report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
        try:
            http_json(base_url, '/workflow/action', {'action': 'stop_environment'}, timeout=5.0)
        except Exception:
            pass
        if dash.poll() is None:
            try:
                os.kill(dash.pid, signal.SIGTERM)
                dash.wait(timeout=60)
            except Exception:
                try:
                    os.killpg(os.getpgid(dash.pid), signal.SIGKILL)
                except Exception:
                    pass
                dash.wait(timeout=5)
        dash_log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()

    if not report['passed']:
        sys.exit(1)
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
