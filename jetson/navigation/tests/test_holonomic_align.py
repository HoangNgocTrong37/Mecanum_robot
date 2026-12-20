"""Unit tests for holonomic mecanum terminal pose alignment."""
import math
import unittest

from holonomic_align import (
    HolonomicAligner,
    MAX_ALIGN_DURATION_S,
    MAX_ANGULAR_SPEED,
    MAX_LINEAR_SPEED,
    RELAX_AFTER_S,
    body_position_error,
)


class HolonomicAlignTests(unittest.TestCase):
    def test_body_error_transforms_correctly_at_90_deg(self):
        # Robot at (0, 0) facing +Y (90 deg); target at (-0.10, +0.20)
        # In body frame: forward (+Y world) = +0.20, left (-X world) = +0.10
        ex, ey, dist, yaw_err = body_position_error((0.0, 0.0, math.pi / 2), (-0.10, 0.20, math.pi))
        self.assertAlmostEqual(ex, 0.20, places=6)
        self.assertAlmostEqual(ey, 0.10, places=6)
        self.assertAlmostEqual(dist, math.hypot(0.10, 0.20), places=6)
        self.assertAlmostEqual(yaw_err, math.pi / 2, places=6)

    def test_simultaneous_strafe_and_rotate_eliminates_spin_drift_loop(self):
        # Simulate a mecanum robot that drifts laterally whenever it spins in place.
        target = (1.50, 1.20, math.radians(170.0))
        x, y, yaw = 1.40, 1.05, math.radians(20.0)  # 18 cm away, 150 deg yaw error
        aligner = HolonomicAligner(target, start_time=0.0)
        dt = 0.05
        t = 0.0
        status = 'aligning'
        saw_simultaneous = False
        for _ in range(160):
            t += dt
            status, (vx, vy, wz), metrics = aligner.step((x, y, yaw), t)
            self.assertLessEqual(math.hypot(vx, vy), MAX_LINEAR_SPEED + 1e-6)
            self.assertLessEqual(abs(wz), MAX_ANGULAR_SPEED + 1e-6)
            if abs(vy) > 0.01 and abs(wz) > 0.1:
                saw_simultaneous = True
            if status == 'succeeded':
                break
            # Kinematics with realistic spin-induced lateral drift (0.04 m/rad)
            c, s = math.cos(yaw), math.sin(yaw)
            drift_y = 0.04 * wz
            x += (c * vx - s * (vy + drift_y)) * dt
            y += (s * vx + c * (vy + drift_y)) * dt
            yaw = math.atan2(math.sin(yaw + wz * dt), math.cos(yaw + wz * dt))
        self.assertEqual(status, 'succeeded')
        self.assertTrue(saw_simultaneous)
        self.assertLess(t, 7.0)
        self.assertLessEqual(metrics['dist_m'], 0.055)
        self.assertLessEqual(abs(metrics['yaw_err_rad']), 0.12)

    def test_pure_lateral_correction_uses_vy_without_rotating(self):
        target = (0.0, 0.12, 0.0)
        aligner = HolonomicAligner(target, start_time=0.0)
        status, (vx, vy, wz), _ = aligner.step((0.0, 0.0, 0.0), 0.1)
        self.assertEqual(status, 'aligning')
        self.assertAlmostEqual(vx, 0.0, places=5)
        self.assertGreater(vy, 0.10)
        self.assertEqual(wz, 0.0)

    def test_backward_correction_uses_negative_vx(self):
        target = (-0.12, 0.0, 0.0)
        aligner = HolonomicAligner(target, start_time=0.0)
        status, (vx, vy, wz), _ = aligner.step((0.0, 0.0, 0.0), 0.1)
        self.assertEqual(status, 'aligning')
        self.assertLess(vx, -0.09)
        self.assertAlmostEqual(vy, 0.0, places=5)
        self.assertEqual(wz, 0.0)

    def test_requires_three_settled_ticks(self):
        target = (0.0, 0.0, 0.0)
        aligner = HolonomicAligner(target, start_time=0.0)
        s1, cmd1, _ = aligner.step((0.02, -0.02, 0.05), 0.1)
        s2, cmd2, _ = aligner.step((0.02, -0.02, 0.05), 0.15)
        s3, cmd3, _ = aligner.step((0.02, -0.02, 0.05), 0.2)
        self.assertEqual((s1, s2, s3), ('aligning', 'aligning', 'succeeded'))
        self.assertEqual(cmd1, (0.0, 0.0, 0.0))
        self.assertEqual(cmd3, (0.0, 0.0, 0.0))

    def test_relaxed_tolerance_after_timeout_threshold_prevents_endless_hunting(self):
        target = (0.0, 0.0, 0.0)
        aligner = HolonomicAligner(target, start_time=0.0)
        # 7.5 cm & 10 deg: outside tight tol, inside relaxed tol after RELAX_AFTER_S
        s_early, _, _ = aligner.step((0.075, 0.0, math.radians(10.0)), 1.0)
        self.assertEqual(s_early, 'aligning')
        for dt in (0.0, 0.05, 0.10):
            s_late, cmd_late, _ = aligner.step((0.075, 0.0, math.radians(10.0)), RELAX_AFTER_S + dt)
        self.assertEqual(s_late, 'succeeded')
        self.assertEqual(cmd_late, (0.0, 0.0, 0.0))

    def test_timeout_and_escape_return_zero_velocity(self):
        target = (0.0, 0.0, 0.0)
        aligner = HolonomicAligner(target, start_time=0.0)
        s_esc, cmd_esc, _ = aligner.step((0.60, 0.0, 0.0), 0.5)
        self.assertEqual(s_esc, 'escaped')
        self.assertEqual(cmd_esc, (0.0, 0.0, 0.0))
        s_to, cmd_to, _ = aligner.step((0.20, 0.0, 1.0), MAX_ALIGN_DURATION_S + 0.1)
        self.assertEqual(s_to, 'timeout')
        self.assertEqual(cmd_to, (0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
