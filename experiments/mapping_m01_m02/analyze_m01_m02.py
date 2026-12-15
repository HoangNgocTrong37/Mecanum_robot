#!/usr/bin/env python3
"""Analyze M01 (closed-loop SLAM + RF2O) and M02 (AMCL OmniMotionModel) experiments."""
import csv
import json
import math
import statistics
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
from matplotlib.ticker import FuncFormatter
import numpy as np
from PIL import Image
import yaml

ROOT = Path("/home/tronghoang/Downloads/M01_M02")
M01 = ROOT / "M01_mapping"
M02 = ROOT / "M02_amcl"


def comma_fmt(val, _pos=None):
    return f"{val:g}".replace(".", ",")


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def mean_pose(ps):
    return (
        statistics.mean(p[0] for p in ps),
        statistics.mean(p[1] for p in ps),
        math.atan2(sum(math.sin(p[2]) for p in ps), sum(math.cos(p[2]) for p in ps)),
    )


def load_map(yaml_path: Path):
    meta = yaml.safe_load(yaml_path.read_text())
    img = np.array(Image.open(yaml_path.parent / meta["image"]))
    # PGM row 0 is top (+y max), row H-1 is bottom (y = origin_y)
    h, w = img.shape
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    extent = [ox, ox + w * res, oy, oy + h * res]
    return img, meta, extent


def measure_wall_pairs(img, meta):
    """Extract 3 main wall-to-wall span measurements directly from occupied cells (val < 50) in map.pgm."""
    h, w = img.shape
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    occ = img < 50  # occupied wall pixels
    # Convert pixel (row, col) to world (x, y): x = ox + (col+0.5)*res, y = oy + (h-1-row+0.5)*res
    xs = ox + (np.arange(w) + 0.5) * res
    ys = oy + (h - 1 - np.arange(h) + 0.5) * res

    def wall_span_x(y_min, y_max):
        ymask = (ys >= y_min) & (ys <= y_max)
        col_hits = occ[ymask, :].sum(axis=0)
        # Find strong left wall peak (x < 0) and right wall peak (x > 0)
        left_idx = np.where((xs < 0) & (col_hits >= max(3, col_hits.max() * 0.2)))[0]
        right_idx = np.where((xs > 0) & (col_hits >= max(3, col_hits.max() * 0.2)))[0]
        if len(left_idx) and len(right_idx):
            # Pick strongest peak in outer left & outer right band
            li = left_idx[np.argmax(col_hits[left_idx])]
            ri = right_idx[np.argmax(col_hits[right_idx])]
            return float(xs[li]), float(xs[ri]), float(xs[ri] - xs[li])
        return None

    def wall_span_y(x_min, x_max):
        xmask = (xs >= x_min) & (xs <= x_max)
        row_hits = occ[:, xmask].sum(axis=1)
        bot_idx = np.where((ys < 0) & (row_hits >= max(3, row_hits.max() * 0.2)))[0]
        top_idx = np.where((ys > 0) & (row_hits >= max(3, row_hits.max() * 0.2)))[0]
        if len(bot_idx) and len(top_idx):
            bi = bot_idx[np.argmax(row_hits[bot_idx])]
            ti = top_idx[np.argmax(row_hits[top_idx])]
            return float(ys[bi]), float(ys[ti]), float(ys[ti] - ys[bi])
        return None

    # Pair 1: Main room width along X (middle band y in [-0.2, 0.8])
    d1 = wall_span_x(-0.2, 0.8)
    # Pair 2: Main room length along Y (middle band x in [-0.8, 0.8])
    d2 = wall_span_y(-0.8, 0.8)
    # Pair 3: Upper corridor/room width along X (upper band y in [1.0, 2.0])
    d3 = wall_span_x(1.0, 2.0)
    return {
        "D1_width_X_mid_m": {"y_band": [-0.2, 0.8], "x_left": d1[0], "x_right": d1[1], "span_m": d1[2]} if d1 else None,
        "D2_length_Y_mid_m": {"x_band": [-0.8, 0.8], "y_bot": d2[0], "y_top": d2[1], "span_m": d2[2]} if d2 else None,
        "D3_width_X_top_m": {"y_band": [1.0, 2.0], "x_left": d3[0], "x_right": d3[1], "span_m": d3[2]} if d3 else None,
    }


def main():
    img, meta, extent = load_map(M01 / "map.yaml")
    walls = measure_wall_pairs(img, meta)

    # --- M01 trajectories & loop closure ---
    with (M01 / "odom_rf2o.csv").open() as f:
        od = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    with (M01 / "pose_slam_tf.csv").open() as f:
        tf = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]

    o0 = mean_pose([(r["x"], r["y"], r["yaw"]) for r in od[:10]])
    o1 = mean_pose([(r["x"], r["y"], r["yaw"]) for r in od[-10:]])
    rf2o_dx = (o1[0] - o0[0]) * 100.0
    rf2o_dy = (o1[1] - o0[1]) * 100.0
    rf2o_dist = math.hypot(rf2o_dx, rf2o_dy)
    rf2o_dth = math.degrees(wrap(o1[2] - o0[2]))
    path_len = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(od, od[1:]))
    speeds = [math.hypot(r["vx"], r["vy"]) for r in od]

    s0 = mean_pose([(r["map_x"], r["map_y"], r["map_yaw"]) for r in tf[:10]])
    s1 = mean_pose([(r["map_x"], r["map_y"], r["map_yaw"]) for r in tf[-10:]])
    slam_dx = (s1[0] - s0[0]) * 100.0
    slam_dy = (s1[1] - s0[1]) * 100.0
    slam_dist = math.hypot(slam_dx, slam_dy)
    slam_dth = math.degrees(wrap(s1[2] - s0[2]))

    # ESP32 sensor stats during M01
    bus_vals, cur_vals, wz_vals, faults = [], [], [], set()
    with (M01 / "esp32_sensors.csv").open() as f:
        for r in csv.DictReader(f):
            if r["topic"] == "/mecanum/sensors":
                p = r["line"].split(",")
                if p[0] == "S" and len(p) == 12:
                    wz_vals.append(int(p[3]) * 0.001)
                    bus_vals.append(int(p[5]) / 1000.0)
                    cur_vals.append(int(p[6]))
                    faults.add(int(p[11]))

    m01_summary = {
        "map_shape": [int(img.shape[1]), int(img.shape[0])],
        "resolution_m": float(meta["resolution"]),
        "origin": meta["origin"],
        "duration_s": od[-1]["elapsed_s"] - od[0]["elapsed_s"],
        "path_length_m": path_len,
        "max_speed_m_s": max(speeds),
        "rf2o_closure": {"dx_cm": rf2o_dx, "dy_cm": rf2o_dy, "dist_cm": rf2o_dist, "dtheta_deg": rf2o_dth},
        "slam_closure": {"dx_cm": slam_dx, "dy_cm": slam_dy, "dist_cm": slam_dist, "dtheta_deg": slam_dth},
        "map_wall_spans": walls,
        "esp32_sensors_m01": {
            "n_samples": len(bus_vals),
            "bus_V_min": min(bus_vals) if bus_vals else None,
            "bus_V_mean": statistics.mean(bus_vals) if bus_vals else None,
            "cur_mA_mean": statistics.mean(cur_vals) if cur_vals else None,
            "cur_mA_max": max(cur_vals) if cur_vals else None,
            "max_abs_wz_rad_s": max(abs(w) for w in wz_vals) if wz_vals else None,
            "fault_codes_seen": sorted(faults),
        },
    }

    # --- M02 checkpoints ---
    cp_order = ["M02_O_init", "M02_M1", "M02_M2", "M02_M3", "M02_M4", "M02_M5", "M02_O_return"]
    cps = []
    for name in cp_order:
        p = M02 / "checkpoints" / f"{name}.json"
        if p.exists():
            d = json.loads(p.read_text())
            am = d["amcl"]
            od_c = d["odom_rf2o"]
            diff_pos = None
            diff_yaw = None
            if am and od_c:
                diff_pos = math.hypot(am["x_m"] - od_c["x_m"], am["y_m"] - od_c["y_m"]) * 100.0
                diff_yaw = math.degrees(wrap(math.radians(am["yaw_deg"] - od_c["yaw_deg"])))
            std_p = math.hypot(am["std_x_cm"], am["std_y_cm"]) if am else None
            cps.append({
                "label": name,
                "x_m": am["x_m"], "y_m": am["y_m"], "yaw_deg": am["yaw_deg"],
                "std_x_cm": am["std_x_cm"], "std_y_cm": am["std_y_cm"],
                "std_p_cm": std_p, "std_yaw_deg": am["std_yaw_deg"],
                "rf2o_x_m": od_c["x_m"] if od_c else None,
                "rf2o_y_m": od_c["y_m"] if od_c else None,
                "rf2o_yaw_deg": od_c["yaw_deg"] if od_c else None,
                "amcl_minus_rf2o_cm": diff_pos,
                "amcl_minus_rf2o_deg": diff_yaw,
                "ep_gt_cm": d["error"]["ep_cm"] if d["error"] else None,
                "abs_epsi_gt_deg": d["error"]["abs_epsi_deg"] if d["error"] else None,
            })

    with (ROOT / "m02_checkpoints.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(cps[0].keys()))
        w.writeheader()
        w.writerows(cps)

    m02_summary = {
        "n_checkpoints": len(cps),
        "known_gt_checkpoints": [c for c in cps if c["ep_gt_cm"] is not None],
        "std_p_cm_mean": statistics.mean(c["std_p_cm"] for c in cps),
        "std_p_cm_max": max(c["std_p_cm"] for c in cps),
        "std_yaw_deg_mean": statistics.mean(c["std_yaw_deg"] for c in cps),
        "std_yaw_deg_max": max(c["std_yaw_deg"] for c in cps),
        "checkpoints": cps,
    }

    (ROOT / "summary_m01_m02.json").write_text(
        json.dumps({"M01": m01_summary, "M02": m02_summary}, indent=2, ensure_ascii=False) + "\n"
    )

    # ---- Figure M01: Map + RF2O vs SLAM loop trajectory + wall dimensions ----
    fig, ax = plt.subplots(figsize=(7.2, 6.8), layout="constrained")
    ax.imshow(img, cmap="gray", origin="upper", extent=extent, interpolation="nearest")
    ax.plot([r["x"] for r in od], [r["y"] for r in od],
            color="#d95f02", linestyle="--", linewidth=1.7, alpha=0.9,
            label=f"Quỹ đạo RF2O thuần (lệch khép vòng {rf2o_dist:.1f} cm; {rf2o_dth:+.1f}°)".replace(".", ","))
    ax.plot([r["map_x"] for r in tf], [r["map_y"] for r in tf],
            color="#1f77b4", linewidth=2.0, alpha=0.95,
            label=f"Quỹ đạo SLAM Toolbox (lệch khép vòng {slam_dist:.1f} cm; {slam_dth:+.1f}°)".replace(".", ","))
    ax.scatter([s0[0]], [s0[1]], color="#2ca02c", marker="o", s=70, zorder=6, label="Gốc O (xuất phát)")
    ax.scatter([s1[0]], [s1[1]], color="#1f77b4", marker="s", s=55, zorder=6, label="Điểm dừng O (SLAM)")
    ax.scatter([o1[0]], [o1[1]], color="#d95f02", marker="^", s=65, zorder=6, label="Điểm dừng O (RF2O)")

    # Annotate 3 wall spans
    if walls["D1_width_X_mid_m"]:
        w1 = walls["D1_width_X_mid_m"]
        ax.annotate("", xy=(w1["x_right"], 0.30), xytext=(w1["x_left"], 0.30),
                    arrowprops=dict(arrowstyle="<->", color="#e31a1c", lw=1.6))
        ax.text((w1["x_left"] + w1["x_right"]) / 2, 0.36, f"D1 = {w1['span_m']:.2f} m".replace(".", ","),
                color="#e31a1c", fontsize=9, fontweight="bold", ha="center",
                bbox=dict(facecolor="white", alpha=0.8, edgecolor="none", pad=1.5))
    if walls["D2_length_Y_mid_m"]:
        w2 = walls["D2_length_Y_mid_m"]
        ax.annotate("", xy=(0.15, w2["y_top"]), xytext=(0.15, w2["y_bot"]),
                    arrowprops=dict(arrowstyle="<->", color="#6a3d9a", lw=1.6))
        ax.text(0.22, (w2["y_bot"] + w2["y_top"]) / 2, f"D2 = {w2['span_m']:.2f} m".replace(".", ","),
                color="#6a3d9a", fontsize=9, fontweight="bold", va="center",
                bbox=dict(facecolor="white", alpha=0.8, edgecolor="none", pad=1.5))
    if walls["D3_width_X_top_m"]:
        w3 = walls["D3_width_X_top_m"]
        ax.annotate("", xy=(w3["x_right"], 1.55), xytext=(w3["x_left"], 1.55),
                    arrowprops=dict(arrowstyle="<->", color="#1b9e77", lw=1.6))
        ax.text((w3["x_left"] + w3["x_right"]) / 2, 1.62, f"D3 = {w3['span_m']:.2f} m".replace(".", ","),
                color="#1b9e77", fontsize=9, fontweight="bold", ha="center",
                bbox=dict(facecolor="white", alpha=0.8, edgecolor="none", pad=1.5))

    ax.set_title("M01 — Bản đồ SLAM (0,02 m/ô) & Quỹ đạo khép vòng O→A→B→G→O")
    ax.set_xlabel("Tọa độ X (m)")
    ax.set_ylabel("Tọa độ Y (m)")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(alpha=0.25, color="#888888", linestyle=":")
    ax.legend(loc="lower left", fontsize=8.0, framealpha=0.92)
    ax.xaxis.set_major_formatter(FuncFormatter(comma_fmt))
    ax.yaxis.set_major_formatter(FuncFormatter(comma_fmt))
    fig.savefig(ROOT / "figure_M01_map_and_loop.png", dpi=220, bbox_inches="tight")
    fig.savefig(ROOT / "figure_M01_map_and_loop.pdf", bbox_inches="tight")
    plt.close(fig)

    # ---- Figure M02: Map with 7 AMCL checkpoints + uncertainty ellipses & RF2O comparison ----
    fig2, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 5.6), layout="constrained",
                                    gridspec_kw={"width_ratios": [1.35, 1.0]})
    ax1.imshow(img, cmap="gray", origin="upper", extent=extent, interpolation="nearest")
    short_lbl = {"M02_O_init": "O (đầu)", "M02_M1": "M1", "M02_M2": "M2",
                 "M02_M3": "M3", "M02_M4": "M4", "M02_M5": "M5", "M02_O_return": "O (về)"}
    for i, c in enumerate(cps):
        x, y, yaw = c["x_m"], c["y_m"], math.radians(c["yaw_deg"])
        col = "#2ca02c" if "O_init" in c["label"] else ("#e31a1c" if "O_return" in c["label"] else "#1f77b4")
        ax1.scatter([x], [y], color=col, s=55, zorder=6)
        ax1.arrow(x, y, 0.22 * math.cos(yaw), 0.22 * math.sin(yaw),
                  head_width=0.06, head_length=0.06, fc=col, ec=col, zorder=6)
        # 2-sigma ellipse (in meters)
        ell = Ellipse((x, y), width=4 * c["std_x_cm"] / 100.0, height=4 * c["std_y_cm"] / 100.0,
                      edgecolor=col, facecolor="none", linestyle="--", linewidth=1.1, alpha=0.8)
        ax1.add_patch(ell)
        dy_txt = 0.14 if "O_init" not in c["label"] else -0.18
        ax1.text(x + 0.08, y + dy_txt, short_lbl[c["label"]], color=col, fontsize=8.8, fontweight="bold",
                 bbox=dict(facecolor="white", alpha=0.82, edgecolor="none", pad=1.2), zorder=7)
        if c["rf2o_x_m"] is not None:
            ax1.scatter([c["rf2o_x_m"]], [c["rf2o_y_m"]], color="#d95f02", marker="x", s=45, zorder=5,
                        label="Vị trí RF2O thuần" if i == 0 else None)

    ax1.scatter([], [], color="#1f77b4", label="Vị trí AMCL (OmniMotionModel) + mũi tên hướng")
    ax1.plot([], [], color="#1f77b4", linestyle="--", label="Elip hội tụ đám hạt AMCL (±2σ)")
    ax1.set_title("a) 7 mốc định vị AMCL trên bản đồ đã lưu")
    ax1.set_xlabel("Tọa độ X (m)")
    ax1.set_ylabel("Tọa độ Y (m)")
    ax1.set_aspect("equal", adjustable="box")
    ax1.grid(alpha=0.22, color="#888888", linestyle=":")
    ax1.legend(loc="lower left", fontsize=7.8, framealpha=0.92)
    ax1.xaxis.set_major_formatter(FuncFormatter(comma_fmt))
    ax1.yaxis.set_major_formatter(FuncFormatter(comma_fmt))

    # Panel b: Particle std & AMCL-vs-RF2O correction across checkpoints
    x_idx = np.arange(len(cps))
    lbls = [short_lbl[c["label"]] for c in cps]
    std_ps = [c["std_p_cm"] for c in cps]
    diffs = [c["amcl_minus_rf2o_cm"] if c["amcl_minus_rf2o_cm"] is not None else 0.0 for c in cps]
    w_bar = 0.38
    ax2.bar(x_idx - w_bar / 2, std_ps, width=w_bar, color="#1f77b4", label="Độ bất định vị trí đám hạt σ_p (cm)")
    ax2.bar(x_idx + w_bar / 2, diffs, width=w_bar, color="#d95f02", label="Chênh AMCL − RF2O (cm)")
    ax2.axhline(10.0, color="#2ca02c", linestyle="--", linewidth=1.2, label="Mốc tham chiếu 10 cm")
    ax2.set_xticks(x_idx)
    ax2.set_xticklabels(lbls, fontsize=8.5)
    ax2.set_ylabel("Giá trị (cm)")
    ax2.set_title("b) Độ hội tụ AMCL & mức hiệu chỉnh so với RF2O")
    ax2.grid(axis="y", alpha=0.25)
    ax2.legend(frameon=False, fontsize=8.2, loc="upper left")
    ax2.yaxis.set_major_formatter(FuncFormatter(comma_fmt))

    fig2.savefig(ROOT / "figure_M02_amcl_checkpoints.png", dpi=220, bbox_inches="tight")
    fig2.savefig(ROOT / "figure_M02_amcl_checkpoints.pdf", bbox_inches="tight")
    plt.close(fig2)

    print("=== M01 SUMMARY ===")
    print(json.dumps(m01_summary, indent=2))
    print("=== M02 SUMMARY ===")
    print(json.dumps(m02_summary, indent=2))


if __name__ == "__main__":
    main()
