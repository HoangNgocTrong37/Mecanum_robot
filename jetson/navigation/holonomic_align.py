"""Omnidirectional (holonomic) terminal pose alignment for a 4-wheel mecanum base.

Eliminates the non-holonomic RPP spin/drift/replan loop near waypoints by
commanding body-frame (vx, vy, wz) simultaneously once inside the capture radius.
"""
import math


CAPTURE_RADIUS_M = 0.22
ESCAPE_RADIUS_M = 0.50
XY_TOLERANCE_M = 0.055
YAW_TOLERANCE_RAD = 0.12        # ~6.9 deg
RELAXED_XY_TOLERANCE_M = 0.09
RELAXED_YAW_TOLERANCE_RAD = 0.22  # ~12.6 deg
RELAX_AFTER_S = 8.0
MAX_ALIGN_DURATION_S = 14.0
SETTLE_TICKS = 3

K_XY = 0.90
K_YAW = 0.95
MIN_LINEAR_SPEED = 0.11
MAX_LINEAR_SPEED = 0.16
MIN_LATERAL_BOOST = 0.13
MIN_ANGULAR_SPEED = 0.30
MAX_ANGULAR_SPEED = 0.50


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def body_position_error(pose, target):
    """Return (ex, ey, dist, yaw_err) in robot body frame (x forward, y left)."""
    x, y, yaw = pose
    gx, gy, gyaw = target
    dx = gx - x
    dy = gy - y
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    ex = cos_y * dx + sin_y * dy
    ey = -sin_y * dx + cos_y * dy
    return ex, ey, math.hypot(dx, dy), wrap_angle(gyaw - yaw)


class HolonomicAligner:
    """Simultaneous (vx, vy, wz) proportional controller with deadband & settle count."""

    def __init__(self, target, start_time=0.0):
        self.target = (float(target[0]), float(target[1]), float(target[2]))
        self.start_time = float(start_time)
        self.settled_ticks = 0

    def step(self, pose, now):
        """Compute next (status, (vx, vy, wz), metrics).

        status in {'aligning', 'succeeded', 'escaped', 'timeout'}.
        """
        ex, ey, dist, yaw_err = body_position_error(pose, self.target)
        elapsed = max(0.0, float(now) - self.start_time)
        metrics = {'dist_m': dist, 'yaw_err_rad': yaw_err, 'ex_m': ex, 'ey_m': ey, 'elapsed_s': elapsed}

        if dist > ESCAPE_RADIUS_M:
            self.settled_ticks = 0
            return 'escaped', (0.0, 0.0, 0.0), metrics

        xy_tol = RELAXED_XY_TOLERANCE_M if elapsed >= RELAX_AFTER_S else XY_TOLERANCE_M
        yaw_tol = RELAXED_YAW_TOLERANCE_RAD if elapsed >= RELAX_AFTER_S else YAW_TOLERANCE_RAD

        pos_ok = dist <= xy_tol
        yaw_ok = abs(yaw_err) <= yaw_tol

        if pos_ok and yaw_ok:
            self.settled_ticks += 1
            if self.settled_ticks >= SETTLE_TICKS:
                return 'succeeded', (0.0, 0.0, 0.0), metrics
            return 'aligning', (0.0, 0.0, 0.0), metrics

        self.settled_ticks = 0
        if elapsed >= MAX_ALIGN_DURATION_S:
            return 'timeout', (0.0, 0.0, 0.0), metrics

        vx = 0.0
        vy = 0.0
        if not pos_ok and dist > 1e-6:
            ux = ex / dist
            uy = ey / dist
            min_speed = MIN_LATERAL_BOOST if abs(uy) > abs(ux) else MIN_LINEAR_SPEED
            speed = min(MAX_LINEAR_SPEED, max(min_speed, K_XY * dist))
            vx = speed * ux
            vy = speed * uy

        wz = 0.0
        if not yaw_ok:
            w_mag = min(MAX_ANGULAR_SPEED, max(MIN_ANGULAR_SPEED, K_YAW * abs(yaw_err)))
            wz = math.copysign(w_mag, yaw_err)

        return 'aligning', (vx, vy, wz), metrics
