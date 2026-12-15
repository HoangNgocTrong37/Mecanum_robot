#!/usr/bin/env python3
"""Unified Nav2 TN1-TN5 experiment runner inside lidar-ros.

Route O -> A -> B -> G (farthest safe corners in M01 map, ~5.73 m total):
  O = (0.00,  0.00, 0 deg)
  A = (1.15, -0.50)
  B = (1.60,  1.85)  [mandatory waypoint]
  G = (-0.45, 1.45, 180 deg)

Env var NAV2_CASE:
  CHECK
  TN1_A1..A5 | TN1_B1..B5
  TN2_A1..A5 | TN2_B1..B5
  TN3_A1..A3 | TN3_B1..B3
  TN4_SCAN_LOSS
  TN5_TF_LOSS
"""
import csv
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty
import tf2_ros

EXP_ROOT = Path("/results/nav2_exp_20261215")
REF_PATH_FILE = EXP_ROOT / "ref_path_OABG.json"

WP_O = (0.00, 0.00, 0.0)
WP_A = (1.15, -0.50, math.radians(78.0))
WP_B = (1.60, 1.85, math.radians(170.0))
WP_G = (-0.45, 1.45, math.pi)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_stamped(node, x, y, yaw):
    ps = PoseStamped()
    ps.header.frame_id = "map"
    ps.header.stamp = node.get_clock().now().to_msg()
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.orientation.z = math.sin(yaw / 2.0)
    ps.pose.orientation.w = math.cos(yaw / 2.0)
    return ps


def point_to_polyline_dist(x, y, poly):
    best = math.inf
    for (x1, y1), (x2, y2) in zip(poly, poly[1:]):
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        if l2 < 1e-12:
            d = math.hypot(x - x1, y - y1)
        else:
            t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / l2))
            d = math.hypot(x - (x1 + t * dx), y - (y1 + t * dy))
        if d < best:
            best = d
    return best


class ExpRunner(Node):
    def __init__(self):
        super().__init__("nav2_exp_runner")
        self.arm_pub = self.create_publisher(Bool, "/exp/arm", 5)
        self.scan_gate_pub = self.create_publisher(Bool, "/exp/scan_gate", 5)
        self.cmd_pub = self.create_publisher(Twist, "/nav2_follow_cmd", 5)
        self.plan_vis_pub = self.create_publisher(NavPath, "/plan", 5)
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 5)

        self.create_subscription(String, "/exp/bridge_state", self._on_bridge, 20)
        self.create_subscription(Odometry, "/odom_lidar", self._on_odom, 20)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, 20)
        self.create_subscription(NavPath, "/plan", self._on_plan, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nomotion_cli = self.create_client(Empty, "/request_nomotion_update")

        self.plan_cli = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.follow_cli = ActionClient(self, FollowPath, "/follow_path")
        self.nav_cli = ActionClient(self, NavigateToPose, "/navigate_to_pose")

        self.last_bridge = None
        self.last_odom = None
        self.last_amcl = None
        self.plan_events = []
        self.recording = False
        self.t0 = 0.0
        self.bridge_rows = []
        self.pose_rows = []

    def _on_bridge(self, msg):
        d = json.loads(msg.data)
        self.last_bridge = d
        if self.recording:
            self.bridge_rows.append(d)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        tw = msg.twist.twist
        self.last_odom = (time.monotonic(), p.x, p.y, yaw, tw.linear.x, tw.linear.y, tw.angular.z)

    def _on_amcl(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.last_amcl = (time.monotonic(), p.x, p.y, yaw)

    def _on_plan(self, msg):
        if self.recording and msg.poses:
            pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            plen = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
            self.plan_events.append({
                "t_rel": time.monotonic() - self.t0,
                "n_poses": len(pts),
                "length_m": plen,
                "start": list(pts[0]),
                "end": list(pts[-1]),
            })

    def get_map_pose(self):
        try:
            tr = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time(), timeout=Duration(seconds=0.02))
            p, q = tr.transform.translation, tr.transform.rotation
            return (p.x, p.y, yaw_from_quat(q))
        except Exception:
            return None

    def pump(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.recording:
                mp = self.get_map_pose()
                od = self.last_odom
                if mp is not None or od is not None:
                    now = time.monotonic()
                    self.pose_rows.append((
                        now, now - self.t0,
                        mp[0] if mp else None, mp[1] if mp else None, mp[2] if mp else None,
                        od[1] if od else None, od[2] if od else None, od[3] if od else None,
                        od[4] if od else None, od[5] if od else None, od[6] if od else None,
                    ))

    def set_arm(self, val: bool):
        self.arm_pub.publish(Bool(data=val))
        self.pump(0.15)

    def set_scan_gate(self, val: bool):
        self.scan_gate_pub.publish(Bool(data=val))
        rclpy.spin_once(self, timeout_sec=0.01)

    def reinit_O(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = 0.04
        msg.pose.covariance[7] = 0.04
        msg.pose.covariance[35] = 0.03
        self.init_pose_pub.publish(msg)
        self.pump(0.3)
        if self.nomotion_cli.wait_for_service(timeout_sec=1.0):
            for _ in range(5):
                self.nomotion_cli.call_async(Empty.Request())
                self.pump(0.2)

    def compute_segment(self, start_xy, goal_xy):
        if not self.plan_cli.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("/compute_path_to_pose unavailable")
        g = ComputePathToPose.Goal()
        g.use_start = True
        g.start = pose_stamped(self, start_xy[0], start_xy[1], start_xy[2])
        g.goal = pose_stamped(self, goal_xy[0], goal_xy[1], goal_xy[2])
        g.planner_id = "GridBased"
        fut = self.plan_cli.send_goal_async(g)
        while not fut.done():
            self.pump(0.05)
        gh = fut.result()
        if not gh.accepted:
            return None
        rfut = gh.get_result_async()
        while not rfut.done():
            self.pump(0.05)
        res = rfut.result().result
        return res.path.poses if res and res.path.poses else None

    def build_ref_path_msg(self, poses_xy):
        p = NavPath()
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in poses_xy:
            p.poses.append(pose_stamped(self, x, y, yaw))
        return p

    def compute_full_ref_path(self):
        s1 = self.compute_segment(WP_O, WP_A)
        s2 = self.compute_segment(WP_A, WP_B)
        s3 = self.compute_segment(WP_B, WP_G)
        if not (s1 and s2 and s3):
            raise RuntimeError(f"Failed planning O->A->B->G (s1={bool(s1)}, s2={bool(s2)}, s3={bool(s3)})")
        combined = list(s1) + list(s2[1:]) + list(s3[1:])
        pts = [(ps.pose.position.x, ps.pose.position.y, yaw_from_quat(ps.pose.orientation)) for ps in combined]
        # Compute headings along tangent except final goal yaw
        out = []
        for i, (x, y, _) in enumerate(pts):
            if i + 1 < len(pts):
                yaw = math.atan2(pts[i + 1][1] - y, pts[i + 1][0] - x)
            else:
                yaw = WP_G[2]
            out.append([x, y, yaw])
        return out


def main():
    case_name = os.environ.get("NAV2_CASE", "CHECK").strip()
    rclpy.init()
    node = ExpRunner()

    try:
        # Wait for bridge & TF
        t_w = time.monotonic()
        while time.monotonic() - t_w < 6.0:
            node.pump(0.1)
            if node.last_bridge is not None and node.get_map_pose() is not None:
                break
        if node.last_bridge is None:
            raise RuntimeError("No /exp/bridge_state")
        mp = node.get_map_pose()
        if mp is None:
            raise RuntimeError("No TF map->base_link")

        if case_name == "CHECK":
            pts = node.compute_full_ref_path()
            REF_PATH_FILE.write_text(json.dumps(pts))
            plen = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
            node.plan_vis_pub.publish(node.build_ref_path_msg(pts))
            node.pump(0.3)
            print("NAV2_CHECK", json.dumps({
                "pose_map": [round(mp[0], 3), round(mp[1], 3), round(math.degrees(mp[2]), 1)],
                "bridge": node.last_bridge,
                "ref_path_points": len(pts),
                "ref_path_len_m": round(plen, 3),
            }), flush=True)
            return

        # Re-init AMCL at O before TN1/TN2/TN3 trials if near O (or if NAV2_REINIT_O=1)
        if os.environ.get("NAV2_REINIT_O", "0") == "1":
            node.reinit_O()

        utc_tag = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
        out_dir = EXP_ROOT / "trials" / f"{case_name}_{utc_tag}"
        out_dir.mkdir(parents=True, exist_ok=False)

        bag_log = (out_dir / "bag_record.log").open("w")
        bag = subprocess.Popen(
            ["ros2", "bag", "record", "--storage", "sqlite3", "-o", str(out_dir / "bag"),
             "/scan", "/odom_lidar", "/amcl_pose", "/tf", "/tf_static", "/plan",
             "/nav2_follow_cmd", "/exp/bridge_state", "/mecanum/sensors", "/mecanum/status"],
            stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        node.pump(1.0)

        node.t0 = time.monotonic()
        node.bridge_rows.clear()
        node.pose_rows.clear()
        node.plan_events.clear()
        node.recording = True

        result = {"case": case_name, "dir": out_dir.name}
        try:
            if case_name == "TN4_SCAN_LOSS":
                # Drive slowly forward 1.5s, cut /scan, wait 3.0s, restore /scan, wait 2.5s
                node.set_scan_gate(True)
                node.set_arm(True)
                t_start = time.monotonic()
                print("TN4: driving slowly forward (0.12 m/s) for 1.5s...", flush=True)
                tw = Twist(); tw.linear.x = 0.12
                while time.monotonic() - t_start < 1.5:
                    node.cmd_pub.publish(tw)
                    node.pump(0.05)
                t_cut = time.monotonic() - node.t0
                pose_at_cut = node.get_map_pose()
                odom_at_cut = node.last_odom
                print(f"TN4: cutting /scan at t={t_cut:.3f}s (TF stays live on /scan_raw)...", flush=True)
                node.set_scan_gate(False)
                # Keep sending 0.12 m/s command to prove safety bridge cuts output to 0!
                t_cut_end = time.monotonic() + 3.0
                while time.monotonic() < t_cut_end:
                    node.cmd_pub.publish(tw)
                    node.pump(0.05)
                t_restore = time.monotonic() - node.t0
                print(f"TN4: restoring /scan at t={t_restore:.3f}s (confirming latch holds 0)...", flush=True)
                node.set_scan_gate(True)
                t_rest_end = time.monotonic() + 2.5
                while time.monotonic() < t_rest_end:
                    node.cmd_pub.publish(tw)
                    node.pump(0.05)
                node.cmd_pub.publish(Twist())
                node.set_arm(False)
                result.update({"t_cut_s": t_cut, "t_restore_s": t_restore,
                               "pose_at_cut": pose_at_cut, "odom_at_cut": odom_at_cut, "status": "ok"})

            elif case_name == "TN5_TF_LOSS":
                # Drive slowly forward 1.5s, SIGSTOP amcl (breaks map->odom TF while /scan continues!), wait 3.0s, SIGCONT amcl, wait 2.5s, test re-arm
                node.set_scan_gate(True)
                node.set_arm(True)
                t_start = time.monotonic()
                print("TN5: driving slowly forward (0.12 m/s) for 1.5s...", flush=True)
                tw = Twist(); tw.linear.x = 0.12
                while time.monotonic() - t_start < 1.5:
                    node.cmd_pub.publish(tw)
                    node.pump(0.05)
                t_cut = time.monotonic() - node.t0
                odom_at_cut = node.last_odom
                print(f"TN5: pausing AMCL (TF map->odom loss) at t={t_cut:.3f}s while /scan stays live...", flush=True)
                subprocess.run(["pkill", "-STOP", "-x", "amcl"], check=False)
                t_cut_end = time.monotonic() + 3.0
                while time.monotonic() < t_cut_end:
                    node.cmd_pub.publish(tw)
                    node.pump(0.05)
                t_restore = time.monotonic() - node.t0
                print(f"TN5: resuming AMCL (TF restored) at t={t_restore:.3f}s (confirming latch holds 0)...", flush=True)
                subprocess.run(["pkill", "-CONT", "-x", "amcl"], check=False)
                t_rest_end = time.monotonic() + 2.5
                while time.monotonic() < t_rest_end:
                    node.cmd_pub.publish(tw)
                    node.pump(0.05)
                # Test explicit re-arm condition after TF recovery
                node.cmd_pub.publish(Twist())
                latched_after_restore = node.last_bridge.get("latched") if node.last_bridge else None
                node.set_arm(False)
                node.pump(0.2)
                node.set_arm(True)
                node.pump(0.2)
                rearmed_ok = bool(node.last_bridge and node.last_bridge.get("armed") and node.last_bridge.get("latched") is None)
                node.set_arm(False)
                result.update({"t_cut_s": t_cut, "t_restore_s": t_restore, "odom_at_cut": odom_at_cut,
                               "latched_after_restore": latched_after_restore, "rearm_ok_after_tf": rearmed_ok, "status": "ok"})

            else:
                # TN1 / TN2 / TN3: Mode A (fixed FollowPath) vs Mode B (NavigateToPose replanning)
                is_mode_a = "_A" in case_name
                is_tn3 = case_name.startswith("TN3_")
                is_tn2 = case_name.startswith("TN2_")

                if not REF_PATH_FILE.exists():
                    pts = node.compute_full_ref_path()
                    REF_PATH_FILE.write_text(json.dumps(pts))
                ref_pts = json.loads(REF_PATH_FILE.read_text())
                ref_xy = [(p[0], p[1]) for p in ref_pts]
                node.plan_vis_pub.publish(node.build_ref_path_msg(ref_pts))

                node.set_scan_gate(True)
                node.set_arm(True)
                t_run_start = time.monotonic()
                outcome = "unknown"
                passed_B = False
                reached_G = False
                t_stop_detected = None
                false_stops = 0

                if is_mode_a:
                    # Method A: Fixed FollowPath without replanning
                    if not node.follow_cli.wait_for_server(timeout_sec=5.0):
                        raise RuntimeError("/follow_path unavailable")
                    goal = FollowPath.Goal()
                    goal.path = node.build_ref_path_msg(ref_pts)
                    goal.controller_id = "FollowPath"
                    goal.goal_checker_id = "goal_checker"
                    fut = node.follow_cli.send_goal_async(goal)
                    while not fut.done():
                        node.pump(0.05)
                    gh = fut.result()
                    if not gh.accepted:
                        outcome = "rejected"
                    else:
                        rfut = gh.get_result_async()
                        stalled_since = None
                        last_pos = node.get_map_pose()
                        last_move_t = time.monotonic()
                        while not rfut.done():
                            node.pump(0.05)
                            mp = node.get_map_pose()
                            if mp:
                                if math.hypot(mp[0] - WP_B[0], mp[1] - WP_B[1]) < 0.30:
                                    passed_B = True
                                if last_pos and (
                                    math.hypot(mp[0] - last_pos[0], mp[1] - last_pos[1]) > 0.03
                                    or abs(wrap(mp[2] - last_pos[2])) > 0.10
                                ):
                                    last_pos = mp
                                    last_move_t = time.monotonic()
                            br = node.last_bridge or {}
                            if br.get("block") or (br.get("cmd_out") == [0.0, 0.0, 0.0] and (time.monotonic() - t_run_start) > 2.0):
                                if stalled_since is None:
                                    stalled_since = time.monotonic()
                            else:
                                stalled_since = None
                            if (time.monotonic() - last_move_t) > 8.0 or (time.monotonic() - t_run_start) > 110.0:
                                t_stop_detected = time.monotonic() - node.t0
                                gh.cancel_goal_async()
                                outcome = "stopped_blocked"
                                break
                        if outcome == "unknown":
                            st = rfut.result().status
                            if st == GoalStatus.STATUS_SUCCEEDED:
                                outcome = "succeeded"
                                reached_G = True
                            else:
                                outcome = f"stopped_status_{st}"
                                t_stop_detected = time.monotonic() - node.t0
                else:
                    # Method B: Dynamic Nav2 replanning (NavigateToPose) through A -> B (mandatory) -> G
                    if not node.nav_cli.wait_for_server(timeout_sec=5.0):
                        raise RuntimeError("/navigate_to_pose unavailable")
                    legs = [("A", WP_A, 0.32), ("B", WP_B, 0.34), ("G", WP_G, 0.0)]
                    for leg_name, wp, switch_r in legs:
                        print(f"MODE_B leg -> {leg_name} ({wp[0]:.2f}, {wp[1]:.2f})", flush=True)
                        g = NavigateToPose.Goal()
                        g.pose = pose_stamped(node, wp[0], wp[1], wp[2])
                        fut = node.nav_cli.send_goal_async(g)
                        while not fut.done():
                            node.pump(0.05)
                        gh = fut.result()
                        if not gh.accepted:
                            outcome = f"rejected_{leg_name}"
                            break
                        rfut = gh.get_result_async()
                        leg_t0 = time.monotonic()
                        leg_done = False
                        while not rfut.done():
                            node.pump(0.05)
                            mp = node.get_map_pose()
                            if mp:
                                d_wp = math.hypot(mp[0] - wp[0], mp[1] - wp[1])
                                if math.hypot(mp[0] - WP_B[0], mp[1] - WP_B[1]) < 0.35:
                                    passed_B = True
                                if switch_r > 0 and d_wp <= switch_r:
                                    gh.cancel_goal_async()
                                    node.pump(0.2)
                                    leg_done = True
                                    break
                            if time.monotonic() - leg_t0 > 45.0:
                                gh.cancel_goal_async()
                                outcome = f"timeout_{leg_name}"
                                t_stop_detected = time.monotonic() - node.t0
                                break
                        if not leg_done:
                            if outcome != "unknown":
                                break
                            st = rfut.result().status
                            if st == GoalStatus.STATUS_SUCCEEDED:
                                if leg_name == "B":
                                    passed_B = True
                                if leg_name == "G":
                                    reached_G = True
                                    outcome = "succeeded"
                            else:
                                outcome = f"aborted_{leg_name}_st{st}"
                                t_stop_detected = time.monotonic() - node.t0
                                break

                elapsed_s = time.monotonic() - t_run_start
                # Hold stop for 5.0 s in TN3 (or 1.5 s otherwise) to confirm zero coast / no restart
                hold_s = 5.0 if is_tn3 else 1.5
                node.cmd_pub.publish(Twist())
                node.pump(hold_s)
                node.set_arm(False)

                # Compute metrics
                map_pts = [(r[2], r[3], r[4]) for r in node.pose_rows if r[2] is not None]
                ep_errs = [point_to_polyline_dist(p[0], p[1], ref_xy) * 100.0 for p in map_pts]
                e_rms = math.sqrt(sum(e * e for e in ep_errs) / len(ep_errs)) if ep_errs else None
                e_max = max(ep_errs) if ep_errs else None
                end_p = map_pts[-1] if map_pts else None
                goal_pos_err = math.hypot(end_p[0] - WP_G[0], end_p[1] - WP_G[1]) * 100.0 if end_p else None
                goal_yaw_err = math.degrees(wrap(end_p[2] - WP_G[2])) if end_p else None
                min_clear_cm = min((b["min_any_cm"] for b in node.bridge_rows if b.get("min_any_cm") is not None), default=None)

                result.update({
                    "mode": "A" if is_mode_a else "B",
                    "outcome": outcome,
                    "reached_G": reached_G,
                    "passed_B": passed_B,
                    "elapsed_s": round(elapsed_s, 3),
                    "e_perp_rms_cm": round(e_rms, 2) if e_rms is not None else None,
                    "e_perp_max_cm": round(e_max, 2) if e_max is not None else None,
                    "goal_pos_err_cm": round(goal_pos_err, 2) if goal_pos_err is not None else None,
                    "goal_yaw_err_deg": round(goal_yaw_err, 2) if goal_yaw_err is not None else None,
                    "min_clearance_cm": min_clear_cm,
                    "t_stop_detected_s": t_stop_detected,
                    "plan_events_count": len(node.plan_events),
                    "plan_events": node.plan_events[:30],
                    "status": "ok",
                })
        except Exception as exc:
            result["status"] = "error"
            result["error"] = str(exc)
            node.set_arm(False)
            raise
        finally:
            node.set_scan_gate(True)
            node.cmd_pub.publish(Twist())
            node.set_arm(False)
            node.recording = False
            try:
                os.killpg(os.getpgid(bag.pid), signal.SIGINT)
                bag.wait(timeout=8)
            except Exception:
                bag.kill()
            bag_log.close()

            with (out_dir / "poses.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["mono", "elapsed_s", "map_x", "map_y", "map_yaw", "odom_x", "odom_y", "odom_yaw", "vx", "vy", "wz"])
                w.writerows(node.pose_rows)
            with (out_dir / "bridge_state.csv").open("w", newline="") as f:
                if node.bridge_rows:
                    w = csv.DictWriter(f, fieldnames=list(node.bridge_rows[0].keys()))
                    w.writeheader()
                    w.writerows(node.bridge_rows)
            (out_dir / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
            print("EXP_RESULT", json.dumps({k: v for k, v in result.items() if k != "plan_events"}), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
