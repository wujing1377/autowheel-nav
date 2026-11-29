"""Closed-loop IMU stiction breakaway compensator with full base_link<-imu_link extrinsics."""

from collections import deque
import math
from pathlib import Path

import yaml


GRAVITY = 9.80665


def _rpy_to_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _quat_to_matrix(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-9:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def _mat_mul_vec(M, v):
    return (
        M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
        M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
        M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
    )


def _mat_transpose(M):
    return (
        (M[0][0], M[1][0], M[2][0]),
        (M[0][1], M[1][1], M[2][1]),
        (M[0][2], M[1][2], M[2][2]),
    )


def _mat_mul(A, B):
    Bt = _mat_transpose(B)
    return tuple(
        tuple(A[i][0] * Bt[j][0] + A[i][1] * Bt[j][1] + A[i][2] * Bt[j][2] for j in range(3))
        for i in range(3)
    )


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def load_imu_extrinsics(yaml_path=None):
    """Load imu_link xyz & rpy relative to base_link from real_sensors.yaml."""
    default_xyz = (-0.16, 0.16, 1.23)
    default_rpy = (0.0, 0.0, 0.0)
    candidates = []
    if yaml_path:
        candidates.append(Path(yaml_path))
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory('nav_car_bringup')) / 'config' / 'real_sensors.yaml')
    except Exception:
        pass
    candidates.append(Path(__file__).resolve().parents[3] / 'nav_car_bringup' / 'config' / 'real_sensors.yaml')
    for path in candidates:
        if path.is_file():
            try:
                cfg = yaml.safe_load(path.read_text()) or {}
                imu = (cfg.get('extrinsics') or {}).get('imu_link') or {}
                xyz = tuple(float(v) for v in imu.get('xyz', default_xyz)[:3])
                rpy = tuple(float(v) for v in imu.get('rpy', default_rpy)[:3])
                if len(xyz) == 3 and len(rpy) == 3:
                    return xyz, rpy
            except Exception:
                pass
    return default_xyz, default_rpy


class StictionBreakawayCompensator:
    """Gentle closed-loop duty boost when autonomous commands stall on static friction.

    Accounts for full IMU extrinsics (rotation R and lever arm r in base_link):
      a_base = R * a_imu - alpha_base x r - omega_base x (omega_base x r) - g_base
    Uses gyro omega_z for spin breakaway and lever-arm-compensated short-window
    velocity integral dv_x (plus optional /ekf/odom) for linear breakaway.
    """

    def __init__(
        self,
        imu_xyz=(-0.16, 0.16, 1.23),
        imu_rpy=(0.0, 0.0, 0.0),
        enabled=True,
        stall_delay_s=0.15,
        ramp_rate_per_s=0.10,
        max_boost_duty=0.06,
        max_total_duty=0.18,
        decay_time_s=0.18,
        max_hold_at_cap_s=0.80,
        cooldown_s=1.50,
    ):
        self.enabled = bool(enabled)
        self.r_imu = tuple(float(v) for v in imu_xyz[:3])
        self.R_base_imu = _rpy_to_matrix(*[float(v) for v in imu_rpy[:3]])
        self.R_imu_base = _mat_transpose(self.R_base_imu)

        self.stall_delay_s = float(stall_delay_s)
        self.ramp_rate_per_s = float(ramp_rate_per_s)
        self.max_boost_duty = float(max_boost_duty)
        self.max_total_duty = float(max_total_duty)
        self.decay_time_s = float(decay_time_s)
        self.max_hold_at_cap_s = float(max_hold_at_cap_s)
        self.cooldown_s = float(cooldown_s)

        # Filtered IMU state in base_link
        self.imu_ts = -math.inf
        self.w_filt = (0.0, 0.0, 0.0)
        self.imu_window = deque()  # (t, ax_imu_lin_no_alpha, w_base_xyz)
        self.ax_baseline = 0.0

        # Optional /ekf/odom confirmation
        self.odom_ts = -math.inf
        self.odom_vx = 0.0
        self.odom_wz = 0.0

        # State machine: IDLE, STARTING, BOOSTING, MOVING, COOLDOWN
        self.state = 'IDLE'
        self.state_since = 0.0
        self.last_tick = None
        self.boost = 0.0
        self.at_cap_since = None
        self.active_mode = None  # 'spin' or 'linear'
        self.active_sign = 0.0
        self.gave_up_count = 0

    def reset(self):
        self.state = 'IDLE'
        self.boost = 0.0
        self.at_cap_since = None
        self.active_mode = None
        self.active_sign = 0.0

    def update_imu(self, now, q_xyzw, gyro_xyz, accel_xyz):
        if not all(math.isfinite(v) for v in (*q_xyzw, *gyro_xyz, *accel_xyz)):
            return
        w_raw = _mat_mul_vec(self.R_base_imu, gyro_xyz)
        a_imu_b = _mat_mul_vec(self.R_base_imu, accel_xyz)

        dt = now - self.imu_ts if math.isfinite(self.imu_ts) else 0.0
        if 1e-4 < dt < 0.25:
            aw = dt / (0.04 + dt)
            self.w_filt = tuple(self.w_filt[i] + aw * (w_raw[i] - self.w_filt[i]) for i in range(3))
        else:
            self.w_filt = w_raw
        self.imu_ts = now

        # Centripetal lever-arm term + gravity removal in base_link.
        # Tangential lever-arm term (alpha x r) is cancelled EXACTLY in _window_dv_x
        # via the phase-lag-free integral identity: integral(alpha x r dt) = (w(t1) - w(t0)) x r!
        centripetal = _cross(w_raw, _cross(w_raw, self.r_imu))
        R_world_imu = _quat_to_matrix(*q_xyzw)
        R_world_base = _mat_mul(R_world_imu, self.R_imu_base)
        g_base = _mat_mul_vec(_mat_transpose(R_world_base), (0.0, 0.0, GRAVITY))
        ax_lin = a_imu_b[0] - centripetal[0] - g_base[0]

        self.imu_window.append((now, ax_lin, w_raw))
        cutoff = now - 0.30
        while self.imu_window and self.imu_window[0][0] < cutoff:
            self.imu_window.popleft()

    def update_odom(self, now, vx, wz):
        if math.isfinite(vx) and math.isfinite(wz):
            self.odom_ts = now
            self.odom_vx = float(vx)
            self.odom_wz = float(wz)

    def _window_dv_x(self, now, span_s=0.20):
        pts = [p for p in self.imu_window if p[0] >= now - span_s]
        if len(pts) < 2:
            return 0.0
        dv_imu = 0.0
        for (t0, a0, _), (t1, a1, _) in zip(pts, pts[1:]):
            dt = t1 - t0
            if 0.0 < dt < 0.15:
                dv_imu += 0.5 * ((a0 - self.ax_baseline) + (a1 - self.ax_baseline)) * dt
        w0 = pts[0][2]
        w1 = pts[-1][2]
        dw = (w1[0] - w0[0], w1[1] - w0[1], w1[2] - w0[2])
        tangential_dv = _cross(dw, self.r_imu)
        return dv_imu - tangential_dv[0]

    def _quiet_baseline(self, now):
        pts = [p[1] for p in self.imu_window if p[0] >= now - 0.25]
        return (sum(pts) / len(pts)) if pts else 0.0

    def apply(self, now, v_cmd, w_cmd, left_duty, right_duty):
        """Return compensated (left_duty, right_duty) for autonomous /cmd_vel."""
        dt = (now - self.last_tick) if self.last_tick is not None else 0.02
        dt = max(0.0, min(dt, 0.10))
        self.last_tick = now

        if not self.enabled or (now - self.imu_ts) > 0.30:
            self.reset()
            return left_duty, right_duty

        spin_intent = abs(v_cmd) < 0.06 and abs(w_cmd) >= 0.10
        linear_intent = abs(v_cmd) >= 0.05
        if not spin_intent and not linear_intent:
            self.reset()
            return left_duty, right_duty
        if left_duty == 0.0 and right_duty == 0.0:
            self.reset()
            return left_duty, right_duty

        mode = 'spin' if spin_intent else 'linear'
        sign = math.copysign(1.0, w_cmd) if spin_intent else math.copysign(1.0, v_cmd)

        # If direction or motion type flipped, restart breakaway tracking cleanly
        if self.active_mode is not None and (mode != self.active_mode or sign != self.active_sign):
            self.state = 'IDLE'
            self.boost = 0.0
            self.at_cap_since = None

        self.active_mode = mode
        self.active_sign = sign

        odom_fresh = (now - self.odom_ts) <= 0.30
        if mode == 'spin':
            wz = self.w_filt[2]
            is_moving = (wz * sign >= 0.08) or (odom_fresh and self.odom_wz * sign >= 0.08)
            is_stalled = (wz * sign < 0.04) and (not odom_fresh or self.odom_wz * sign < 0.04)
        else:
            dv_x = self._window_dv_x(now, 0.20)
            is_moving = (dv_x * sign >= 0.05) or (odom_fresh and self.odom_vx * sign >= 0.05)
            is_stalled = (dv_x * sign < 0.025) and (not odom_fresh or self.odom_vx * sign < 0.03)

        if self.state == 'COOLDOWN':
            self.boost = 0.0
            if is_moving:
                self.state = 'MOVING'
                self.state_since = now
            elif (now - self.state_since) >= self.cooldown_s:
                self.state = 'IDLE'
            return left_duty, right_duty

        if self.state == 'IDLE':
            if is_moving:
                self.state = 'MOVING'
                self.state_since = now
            else:
                self.ax_baseline = self._quiet_baseline(now)
                self.state = 'STARTING'
                self.state_since = now
            self.boost = 0.0
            return left_duty, right_duty

        if self.state == 'STARTING':
            if is_moving:
                self.state = 'MOVING'
                self.state_since = now
                self.boost = 0.0
            elif is_stalled and (now - self.state_since) >= self.stall_delay_s:
                self.state = 'BOOSTING'
                self.state_since = now
                self.at_cap_since = None
            return left_duty, right_duty

        if self.state == 'MOVING':
            # Fast smooth decay back to 0 once breakaway succeeded
            if self.boost > 0.0 and self.decay_time_s > 0.0:
                self.boost = max(0.0, self.boost - (self.max_boost_duty / self.decay_time_s) * dt)
            else:
                self.boost = 0.0
            # Re-enter starting only if odom confirms vehicle actually stalled again
            if mode == 'spin' and is_stalled:
                self.state = 'STARTING'
                self.state_since = now
            elif mode == 'linear' and odom_fresh and abs(self.odom_vx) < 0.025:
                self.ax_baseline = self._quiet_baseline(now)
                self.state = 'STARTING'
                self.state_since = now
        elif self.state == 'BOOSTING':
            if is_moving:
                self.state = 'MOVING'
                self.state_since = now
                self.at_cap_since = None
            else:
                self.boost = min(self.max_boost_duty, self.boost + self.ramp_rate_per_s * dt)
                if self.boost >= self.max_boost_duty - 1e-6:
                    if self.at_cap_since is None:
                        self.at_cap_since = now
                    elif (now - self.at_cap_since) >= self.max_hold_at_cap_s:
                        # Hard obstruction guard: stop pushing and cool down
                        self.boost = 0.0
                        self.at_cap_since = None
                        self.state = 'COOLDOWN'
                        self.state_since = now
                        self.gave_up_count += 1
                        return left_duty, right_duty

        if self.boost <= 0.0:
            return left_duty, right_duty

        def _cap_add(base, delta):
            out = base + delta
            if abs(base) < self.max_total_duty:
                out = max(-self.max_total_duty, min(self.max_total_duty, out))
            return out

        if mode == 'spin':
            return _cap_add(left_duty, -sign * self.boost), _cap_add(right_duty, sign * self.boost)
        return _cap_add(left_duty, sign * self.boost), _cap_add(right_duty, sign * self.boost)
