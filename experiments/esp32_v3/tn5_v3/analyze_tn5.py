#!/usr/bin/env python3
"""Analyze TN5 (6 spin-360° trials + 3 square-0.70m trials) and generate Figures 4.7 & 4.8."""
import csv
import json
import math
import statistics
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
import numpy as np

ROOT = Path("/home/tronghoang/Downloads/TN5_V3")


def comma_fmt(val, _pos=None):
    return f"{val:g}".replace(".", ",")


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def local_pose(pose, origin):
    dx_w = pose[0] - origin[0]
    dy_w = pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (c * dx_w + s * dy_w, -s * dx_w + c * dy_w, wrap_angle(pose[2] - origin[2]))


def mean_pose(poses):
    x = statistics.mean(p[0] for p in poses)
    y = statistics.mean(p[1] for p in poses)
    yaw = math.atan2(sum(math.sin(p[2]) for p in poses), sum(math.cos(p[2]) for p in poses))
    return (x, y, yaw)


def load_ok_dir(prefix):
    for d in sorted(p for p in ROOT.glob(f"{prefix}_*") if p.is_dir()):
        s = json.loads((d / "summary.json").read_text())
        if s.get("status") == "ok":
            return d, s
    raise RuntimeError(f"No ok directory for {prefix}")


def analyze_spin(prefix):
    d, summ = load_ok_dir(prefix)
    # Gyro integral & time series from /mecanum/sensors (S,ms,flags,wz_mradps,...)
    s_pts = []
    with (d / "sensors.csv").open() as f:
        for r in csv.DictReader(f):
            p = r["line"].split(",")
            if p[0] == "S" and len(p) == 12:
                s_pts.append({
                    "el": float(r["elapsed_s"]), "phase": r["phase"],
                    "ms": int(p[1]) * 0.001, "wz": int(p[3]) * 0.001,
                    "bus_mV": int(p[5]), "cur_mA": int(p[6]),
                })
    spin_s = [r for r in s_pts if r["phase"] in ("spin", "after")]
    gyro_rad = 0.0
    for a, b in zip(spin_s, spin_s[1:]):
        dt = b["ms"] - a["ms"]
        if 0 < dt < 0.5:
            gyro_rad += 0.5 * (a["wz"] + b["wz"]) * dt
    gyro_deg = math.degrees(gyro_rad)

    only_spin_s = [r for r in s_pts if r["phase"] == "spin"]
    t_spin0 = only_spin_s[0]["el"] if only_spin_s else 2.0
    steady_s = [r for r in only_spin_s if (r["el"] - t_spin0) >= 1.0]
    target_wz = 0.50 if "_L" in prefix else -0.50
    mae_wz = statistics.mean(abs(r["wz"] - target_wz) for r in steady_s) if steady_s else 0.0

    # RF2O odometry
    with (d / "odom.csv").open() as f:
        od = [{k: (float(v) if k != "phase" else v) for k, v in r.items()} for r in csv.DictReader(f)]
    pre = [(r["x"], r["y"], r["yaw"]) for r in od if r["phase"] == "before"][-8:]
    post = [(r["x"], r["y"], r["yaw"]) for r in od if r["phase"] == "after"][-8:]
    origin = mean_pose(pre)
    end_p = mean_pose(post)
    end_loc = local_pose(end_p, origin)

    traj = [local_pose((r["x"], r["y"], r["yaw"]), origin) for r in od if r["phase"] in ("spin", "after")]
    yaws = [p[2] for p in traj]
    rf2o_rad = sum(wrap_angle(b - a) for a, b in zip(yaws, yaws[1:]))
    rf2o_deg = math.degrees(rf2o_rad)

    final_shift_cm = math.hypot(end_loc[0], end_loc[1]) * 100.0
    max_shift_cm = max(math.hypot(p[0], p[1]) * 100.0 for p in traj)

    rec = {
        "case": prefix,
        "dir_label": "Trái (+0,50)" if "_L" in prefix else "Phải (-0,50)",
        "dir_name": d.name,
        "gyro_deg": gyro_deg,
        "abs_gyro_deg": abs(gyro_deg),
        "gyro_err_deg": abs(gyro_deg) - 360.0,
        "rf2o_deg": rf2o_deg,
        "abs_rf2o_deg": abs(rf2o_deg),
        "rf2o_err_deg": abs(rf2o_deg) - 360.0,
        "center_final_cm": final_shift_cm,
        "center_max_cm": max_shift_cm,
        "steady_wz_mae": mae_wz,
    }
    return rec, traj, s_pts, t_spin0


def analyze_square(prefix):
    d, summ = load_ok_dir(prefix)
    origin = tuple(summ["origin"])
    side_m = summ["side_m"]
    with (d / "odom.csv").open() as f:
        od = [{k: (float(v) if k != "phase" else v) for k, v in r.items()} for r in csv.DictReader(f)]
    traj = [local_pose((r["x"], r["y"], r["yaw"]), origin) for r in od]

    # Vertices: v0 = (0,0,0), v1..v4 from summary
    verts = [(0.0, 0.0, 0.0)] + [(v["x_m"], v["y_m"], v["yaw_deg"]) for v in summ["vertices"]]
    nom_dirs = [0.0, 90.0, 180.0, -90.0]  # forward, left, reverse, right
    edges = []
    for idx in range(1, 5):
        p0, p1 = verts[idx - 1], verts[idx]
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        length = math.hypot(dx, dy)
        ang = math.degrees(math.atan2(dy, dx))
        ang_err = math.degrees(wrap_angle(math.radians(ang - nom_dirs[idx - 1])))
        edges.append({
            "index": idx,
            "length_m": length,
            "pct": length / side_m * 100.0,
            "dir_err_deg": ang_err,
            "abs_dir_err_deg": abs(ang_err),
            "end_x": p1[0],
            "end_y": p1[1],
            "end_yaw_deg": p1[2],
        })

    final_v = summ["vertices"][-1]
    closure_cm = math.hypot(final_v["x_m"], final_v["y_m"]) * 100.0
    rec = {
        "case": prefix,
        "dir_name": d.name,
        "side_m": side_m,
        "closure_cm": closure_cm,
        "final_yaw_deg": final_v["yaw_deg"],
        "abs_final_yaw_deg": abs(final_v["yaw_deg"]),
        "edges": edges,
    }
    return rec, traj, verts


def main():
    spin_recs, spin_data = [], []
    for p in ["SPIN_L1", "SPIN_L2", "SPIN_L3", "SPIN_R1", "SPIN_R2", "SPIN_R3"]:
        rec, traj, s_pts, t0 = analyze_spin(p)
        spin_recs.append(rec)
        spin_data.append((rec, traj, s_pts, t0))

    sq_recs, sq_data = [], []
    for p in ["SQ1", "SQ2", "SQ3"]:
        rec, traj, verts = analyze_square(p)
        sq_recs.append(rec)
        sq_data.append((rec, traj, verts))

    # Spin aggregate stats
    spin_summary = {
        "n": len(spin_recs),
        "gyro_deg_mean": statistics.mean(r["abs_gyro_deg"] for r in spin_recs),
        "gyro_deg_sd": statistics.stdev(r["abs_gyro_deg"] for r in spin_recs),
        "gyro_err_mean": statistics.mean(r["gyro_err_deg"] for r in spin_recs),
        "gyro_abs_err_mean": statistics.mean(abs(r["gyro_err_deg"]) for r in spin_recs),
        "rf2o_deg_mean": statistics.mean(r["abs_rf2o_deg"] for r in spin_recs),
        "rf2o_deg_sd": statistics.stdev(r["abs_rf2o_deg"] for r in spin_recs),
        "rf2o_err_mean": statistics.mean(r["rf2o_err_deg"] for r in spin_recs),
        "center_final_cm_mean": statistics.mean(r["center_final_cm"] for r in spin_recs),
        "center_final_cm_sd": statistics.stdev(r["center_final_cm"] for r in spin_recs),
        "center_max_cm_mean": statistics.mean(r["center_max_cm"] for r in spin_recs),
        "steady_wz_mae_mean": statistics.mean(r["steady_wz_mae"] for r in spin_recs),
    }

    # Square aggregate stats per edge
    edge_summary = []
    edge_names = ["Tiến", "Dịch trái", "Lùi", "Dịch phải"]
    for i in range(4):
        lens = [r["edges"][i]["length_m"] for r in sq_recs]
        pcts = [r["edges"][i]["pct"] for r in sq_recs]
        aerrs = [r["edges"][i]["abs_dir_err_deg"] for r in sq_recs]
        edge_summary.append({
            "index": i + 1,
            "cmd": edge_names[i],
            "length_m_mean": statistics.mean(lens),
            "length_m_sd": statistics.stdev(lens),
            "pct_mean": statistics.mean(pcts),
            "abs_dir_err_deg_mean": statistics.mean(aerrs),
            "abs_dir_err_deg_sd": statistics.stdev(aerrs),
        })

    sq_summary = {
        "n": len(sq_recs),
        "side_m": 0.70,
        "edges": edge_summary,
        "closure_cm_mean": statistics.mean(r["closure_cm"] for r in sq_recs),
        "closure_cm_sd": statistics.stdev(r["closure_cm"] for r in sq_recs),
        "abs_final_yaw_deg_mean": statistics.mean(r["abs_final_yaw_deg"] for r in sq_recs),
        "abs_final_yaw_deg_sd": statistics.stdev(r["abs_final_yaw_deg"] for r in sq_recs),
    }

    # Write CSVs & JSON
    with (ROOT / "per_trial_spin.csv").open("w", newline="") as f:
        fields = ["case", "dir_label", "dir_name", "gyro_deg", "abs_gyro_deg", "gyro_err_deg",
                  "rf2o_deg", "abs_rf2o_deg", "rf2o_err_deg", "center_final_cm", "center_max_cm", "steady_wz_mae"]
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader(); w.writerows(spin_recs)

    with (ROOT / "per_trial_square.csv").open("w", newline="") as f:
        fields = ["case", "dir_name", "e1_m", "e2_m", "e3_m", "e4_m",
                  "e1_err_deg", "e2_err_deg", "e3_err_deg", "e4_err_deg", "closure_cm", "final_yaw_deg"]
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in sq_recs:
            w.writerow({
                "case": r["case"], "dir_name": r["dir_name"],
                "e1_m": r["edges"][0]["length_m"], "e2_m": r["edges"][1]["length_m"],
                "e3_m": r["edges"][2]["length_m"], "e4_m": r["edges"][3]["length_m"],
                "e1_err_deg": r["edges"][0]["abs_dir_err_deg"], "e2_err_deg": r["edges"][1]["abs_dir_err_deg"],
                "e3_err_deg": r["edges"][2]["abs_dir_err_deg"], "e4_err_deg": r["edges"][3]["abs_dir_err_deg"],
                "closure_cm": r["closure_cm"], "final_yaw_deg": r["final_yaw_deg"],
            })

    (ROOT / "summary_tn5.json").write_text(json.dumps({
        "spin_summary": spin_summary,
        "spin_trials": spin_recs,
        "square_summary": sq_summary,
        "square_trials": sq_recs,
    }, indent=2, ensure_ascii=False) + "\n")

    # ---- Figure 4.7: Square 0.70 m trajectories (3 runs) ----
    fig, ax = plt.subplots(figsize=(6.4, 5.8), layout="constrained")
    nom_x = [0.0, 0.70, 0.70, 0.0, 0.0]
    nom_y = [0.0, 0.0, 0.70, 0.70, 0.0]
    ax.plot(nom_x, nom_y, color="0.25", linestyle="--", linewidth=1.6, label="Quỹ đạo danh định (0,70 × 0,70 m)")
    sq_colors = ["#1f77b4", "#2ca02c", "#d95f02"]
    for (rec, traj, verts), col in zip(sq_data, sq_colors):
        xs = [p[0] for p in traj]
        ys = [p[1] for p in traj]
        ax.plot(xs, ys, color=col, linewidth=1.9, alpha=0.9,
                label=f"{rec['case']} (khép kín {rec['closure_cm']:.2f} cm)".replace(".", ","))
        ax.scatter([verts[-1][0]], [verts[-1][1]], color=col, s=36, zorder=5)
    ax.scatter([0.0], [0.0], color="black", marker="x", s=65, linewidths=2, zorder=6, label="Điểm xuất phát (0; 0)")
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-0.16, 0.86)
    ax.set_ylim(-0.12, 0.86)
    ax.set_title("TN5 — Quỹ đạo bài hình vuông cạnh 0,70 m theo RF2O (3 lượt)")
    ax.set_xlabel("Tọa độ dọc X (m)")
    ax.set_ylabel("Tọa độ ngang Y (m)")
    ax.grid(alpha=0.22)
    ax.legend(frameon=True, facecolor="white", framealpha=0.92, edgecolor="0.85", fontsize=8.5, loc="center")
    ax.xaxis.set_major_formatter(FuncFormatter(comma_fmt))
    ax.yaxis.set_major_formatter(FuncFormatter(comma_fmt))
    fig.savefig(ROOT / "figure_4_7_square.png", dpi=220, bbox_inches="tight")
    fig.savefig(ROOT / "figure_4_7_square.pdf", bbox_inches="tight")
    plt.close(fig)

    # ---- Figure 4.8: Spin 360° — (a) Center trajectories, (b) Gyro wz tracking ----
    fig2, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.4, 4.6), layout="constrained")
    for rec, traj, s_pts, t0 in spin_data:
        is_left = "_L" in rec["case"]
        col = "#1f77b4" if is_left else "#d95f02"
        xs = [p[0] * 100.0 for p in traj]
        ys = [p[1] * 100.0 for p in traj]
        lbl = "Quay trái (+0,50 rad/s, L1–L3)" if rec["case"] == "SPIN_L1" else (
              "Quay phải (−0,50 rad/s, R1–R3)" if rec["case"] == "SPIN_R1" else None)
        ax1.plot(xs, ys, color=col, alpha=0.82, linewidth=1.6, label=lbl)
        ax1.scatter([xs[-1]], [ys[-1]], color=col, s=26, zorder=5)

        ts = [r["el"] - t0 for r in s_pts if -0.5 <= (r["el"] - t0) <= 14.5]
        ws = [r["wz"] for r in s_pts if -0.5 <= (r["el"] - t0) <= 14.5]
        ax2.plot(ts, ws, color=col, alpha=0.65, linewidth=1.2, label=lbl)

    ax1.scatter([0.0], [0.0], color="black", marker="x", s=60, linewidths=2, zorder=6, label="Tâm xuất phát (0; 0)")
    ax1.set_aspect("equal", adjustable="box")
    ax1.set_title("a) Quỹ đạo tâm xe theo RF2O (6 lượt quay 360°)")
    ax1.set_xlabel("Dịch chuyển dọc Δx (cm)")
    ax1.set_ylabel("Dịch chuyển ngang Δy (cm)")
    ax1.grid(alpha=0.22)
    ax1.legend(frameon=True, facecolor="white", framealpha=0.9, edgecolor="0.85", fontsize=8.2)
    ax1.xaxis.set_major_formatter(FuncFormatter(comma_fmt))
    ax1.yaxis.set_major_formatter(FuncFormatter(comma_fmt))

    ax2.axhline(0.50, color="#1f77b4", linestyle="--", linewidth=1.2, alpha=0.8, label="Đặt ±0,50 rad/s")
    ax2.axhline(-0.50, color="#d95f02", linestyle="--", linewidth=1.2, alpha=0.8)
    ax2.axvline(0.0, color="0.4", linestyle=":", linewidth=1.0)
    ax2.axvline(12.57, color="0.4", linestyle=":", linewidth=1.0)
    ax2.set_title("b) Vận tốc góc Ωz (MPU6050) với vòng kín PI")
    ax2.set_xlabel("Thời gian từ lúc phát lệnh (s)")
    ax2.set_ylabel("Vận tốc góc Ωz (rad/s)")
    ax2.set_xlim(-0.5, 14.2)
    ax2.set_ylim(-0.85, 0.85)
    ax2.grid(alpha=0.22)
    ax2.legend(frameon=True, facecolor="white", framealpha=0.9, edgecolor="0.85", fontsize=8.2, loc="center right")
    ax2.xaxis.set_major_formatter(FuncFormatter(comma_fmt))
    ax2.yaxis.set_major_formatter(FuncFormatter(comma_fmt))

    fig2.savefig(ROOT / "figure_4_8_spin.png", dpi=220, bbox_inches="tight")
    fig2.savefig(ROOT / "figure_4_8_spin.pdf", bbox_inches="tight")
    plt.close(fig2)

    print("=== SPIN SUMMARY ===")
    print(json.dumps(spin_summary, indent=2))
    print("=== SQUARE SUMMARY ===")
    print(json.dumps(sq_summary, indent=2))


if __name__ == "__main__":
    main()
