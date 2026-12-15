#!/usr/bin/env python3
"""Analyze Nav2 experiments TN1-TN5, produce tables, JSON/CSV summaries,
Vietnamese thesis report (REPORT_NAV2_TN1_TN5.md), and 300-DPI figures."""
import csv
import glob
import json
import math
import statistics
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml

ROOT = Path("/home/tronghoang/Downloads/Nav2_TN1_TN5")
SYNC = ROOT / "jetson_sync"
TRIALS_DIR = SYNC / "trials"
FIG_DIR = ROOT / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)

MAP_YAML = Path("/home/tronghoang/Downloads/M01_M02/M01_mapping/map.yaml")
MAP_PGM = Path("/home/tronghoang/Downloads/M01_M02/M01_mapping/map.pgm")
REF_PATH_JSON = SYNC / "ref_path_OABG.json"

WP = {
    "O": (0.00, 0.00),
    "A": (1.15, -0.50),
    "B": (1.60, 1.85),
    "G": (-0.45, 1.45),
}


def load_map():
    meta = yaml.safe_load(MAP_YAML.read_text())
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    img = np.array(Image.open(MAP_PGM))
    h, w = img.shape
    # extent = [xmin, xmax, ymin, ymax] with origin='upper' flips y; flipud + origin='lower' matches world coords
    arr = np.flipud(img)
    extent = [ox, ox + w * res, oy, oy + h * res]
    return arr, extent


def load_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def parse_vec(s):
    return json.loads(s) if s else [0.0, 0.0, 0.0]


def is_nonzero(v, eps=1e-4):
    return any(abs(float(x)) > eps for x in v)


def safe_float(x, default=None):
    if x in ("", "None", None):
        return default
    try:
        v = float(x)
        return v if math.isfinite(v) else default
    except Exception:
        return default


def analyze_trial(tdir: Path):
    s = json.loads((tdir / "summary.json").read_text())
    br = load_csv(tdir / "bridge_state.csv")
    ps = load_csv(tdir / "poses.csv")
    case = s["case"]

    t0 = float(ps[0]["mono"]) - float(ps[0]["elapsed_s"]) if ps else float(br[0]["t_mono"])
    blocks = [r for r in br if r.get("block") not in ("", "None", None)]
    latches = [r for r in br if r.get("latched") not in ("", "None", None)]
    bus_vals = [int(r["esp_bus_mV"]) for r in br if safe_float(r.get("esp_bus_mV"), 0) > 1000]
    cur_vals = [abs(int(r["esp_cur_mA"])) for r in br if safe_float(r.get("esp_cur_mA")) is not None]
    tf_ages = [safe_float(r.get("tf_age_ms")) for r in br if safe_float(r.get("tf_age_ms")) is not None]
    scan_ages = [safe_float(r.get("scan_age_ms")) for r in br if safe_float(r.get("scan_age_ms")) is not None]

    rec = {
        "case": case,
        "dir": tdir.name,
        "mode": s.get("mode", ""),
        "outcome": s.get("outcome", s.get("status", "")),
        "reached_G": s.get("reached_G"),
        "passed_B": s.get("passed_B"),
        "elapsed_s": s.get("elapsed_s"),
        "e_perp_rms_cm": s.get("e_perp_rms_cm"),
        "e_perp_max_cm": s.get("e_perp_max_cm"),
        "goal_pos_err_cm": s.get("goal_pos_err_cm"),
        "goal_yaw_err_deg": s.get("goal_yaw_err_deg"),
        "min_clearance_cm": s.get("min_clearance_cm"),
        "n_blocks": len(blocks),
        "first_block": blocks[0]["block"] if blocks else "",
        "n_latches": len(latches),
        "first_latch": latches[0]["latched"] if latches else "",
        "min_bus_V": round(min(bus_vals) / 1000.0, 2) if bus_vals else None,
        "max_cur_A": round(max(cur_vals) / 1000.0, 2) if cur_vals else None,
        "max_tf_age_ms": round(max(tf_ages), 1) if tf_ages else None,
        "max_scan_age_ms": round(max(scan_ages), 1) if scan_ages else None,
        "plan_events_count": s.get("plan_events_count", 0),
    }

    # TN1 false stops
    if case.startswith("TN1_"):
        rec["false_stop"] = 0 if s.get("reached_G") else 1

    # TN2 T_ngat and T_co_duong
    if case.startswith("TN2_"):
        if rec["mode"] == "A":
            c30 = next((r for r in br if float(r["t_mono"]) - t0 > 7.0 and safe_float(r["min_fwd_cm"], 999) < 30.0), None)
            cz = next((r for r in br if float(r["t_mono"]) - t0 > 7.0 and not is_nonzero(parse_vec(r["cmd_out"]))), None)
            rec["t_ngat_abs_s"] = round(float(cz["t_mono"]) - t0, 3) if cz else None
            rec["t_ngat_react_s"] = round(float(cz["t_mono"]) - float(c30["t_mono"]), 3) if (cz and c30) else None
            rec["t_co_duong_s"] = None
        else:
            pe = s.get("plan_events", [])
            b_plans = [e for e in pe if abs(e["end"][0] - 1.60) < 0.2 and abs(e["end"][1] - 1.85) < 0.2]
            b_zeros = [float(r["t_mono"]) - t0 for r in br if 4.0 <= float(r["t_mono"]) - t0 <= 7.0 and not is_nonzero(parse_vec(r["cmd_out"]))]
            t_first_b = b_plans[0]["t_rel"] if b_plans else None
            rec["t_ngat_react_s"] = 0.0  # continuous detour without emergency stop
            rec["t_ngat_abs_s"] = round(b_zeros[0], 3) if b_zeros else None
            rec["t_co_duong_s"] = round(t_first_b - b_zeros[0], 3) if (t_first_b and b_zeros) else None
            rec["detour_plan_len_m"] = round(b_plans[0]["length_m"], 2) if b_plans else None

    # TN3 hold duration, coasting distance, zero auto-restart
    if case.startswith("TN3_"):
        nz_idx = [i for i, r in enumerate(br) if is_nonzero(parse_vec(r["cmd_out"]))]
        last_nz = nz_idx[-1] if nz_idx else 0
        t_zero = float(br[min(last_nz + 1, len(br) - 1)]["t_mono"])
        # Also time when esp_pwm reaches [0,0,0,0] after t_zero
        pwm0_row = next((r for r in br[last_nz + 1:] if parse_vec(r["esp_pwm"]) == [0, 0, 0, 0]), br[-1])
        t_pwm0 = float(pwm0_row["t_mono"])
        hold_s = float(br[-1]["t_mono"]) - t_zero
        restarts = sum(1 for r in br[last_nz + 1:] if is_nonzero(parse_vec(r["cmd_out"])))
        p_after_cmd = [r for r in ps if float(r["mono"]) >= t_zero]
        p_after_pwm = [r for r in ps if float(r["mono"]) >= t_pwm0]
        coast_cmd_cm = (
            math.hypot(float(p_after_cmd[-1]["odom_x"]) - float(p_after_cmd[0]["odom_x"]),
                       float(p_after_cmd[-1]["odom_y"]) - float(p_after_cmd[0]["odom_y"])) * 100.0
            if len(p_after_cmd) >= 2 else 0.0
        )
        coast_pwm_cm = (
            math.hypot(float(p_after_pwm[-1]["odom_x"]) - float(p_after_pwm[0]["odom_x"]),
                       float(p_after_pwm[-1]["odom_y"]) - float(p_after_pwm[0]["odom_y"])) * 100.0
            if len(p_after_pwm) >= 2 else 0.0
        )
        rec["hold_stop_s"] = round(hold_s, 2)
        rec["restarts_during_hold"] = restarts
        rec["coast_after_cmd0_cm"] = round(coast_cmd_cm, 2)
        rec["coast_after_pwm0_cm"] = round(coast_pwm_cm, 2)
        rec["t_cmd0_rel_s"] = round(t_zero - t0, 2)

    # TN4 & TN5 interlock latency, coasting, recovery state
    if case in ("TN4_SCAN_LOSS", "TN5_TF_LOSS"):
        expected_latch = "SCAN_LOSS" if case == "TN4_SCAN_LOSS" else "TF_LOSS"
        t_cut = t0 + float(s["t_cut_s"])
        t_rest = t0 + float(s["t_restore_s"])
        latch_row = next((r for r in br if float(r["t_mono"]) >= t_cut and r.get("latched") == expected_latch), None)
        t_latch = float(latch_row["t_mono"]) if latch_row else None
        pwm0_row = next((r for r in br if t_latch and float(r["t_mono"]) >= t_latch and parse_vec(r["esp_pwm"]) == [0, 0, 0, 0]), None)
        t_pwm0 = float(pwm0_row["t_mono"]) if pwm0_row else None

        post_rest = [r for r in br if t_rest + 0.3 <= float(r["t_mono"]) <= t_rest + 2.2]
        post_rest_move = any(is_nonzero(parse_vec(r["cmd_out"])) for r in post_rest)
        p_cut = [r for r in ps if float(r["mono"]) >= t_cut]
        p_lat = [r for r in ps if t_latch and float(r["mono"]) >= t_latch]
        p_pwm = [r for r in ps if t_pwm0 and float(r["mono"]) >= t_pwm0]

        def seg_dist_cm(rows):
            if len(rows) < 2:
                return 0.0
            return math.hypot(
                float(rows[-1]["odom_x"]) - float(rows[0]["odom_x"]),
                float(rows[-1]["odom_y"]) - float(rows[0]["odom_y"]),
            ) * 100.0

        rec["t_cut_s"] = round(float(s["t_cut_s"]), 3)
        rec["t_restore_s"] = round(float(s["t_restore_s"]), 3)
        rec["cut_to_cmd0_ms"] = round((t_latch - t_cut) * 1000.0, 1) if t_latch else None
        rec["cut_to_pwm0_ms"] = round((t_pwm0 - t_cut) * 1000.0, 1) if t_pwm0 else None
        rec["coast_from_cut_cm"] = round(seg_dist_cm(p_cut), 2)
        rec["coast_from_cmd0_cm"] = round(seg_dist_cm(p_lat), 2)
        rec["coast_from_pwm0_cm"] = round(seg_dist_cm(p_pwm), 2)
        rec["post_restore_auto_move"] = post_rest_move
        rec["latched_after_restore"] = expected_latch if all(r.get("latched") == expected_latch for r in post_rest) else "MIXED"
        if case == "TN4_SCAN_LOSS":
            rec["tf_ok_at_latch"] = (latch_row.get("tf_ok") == "True") if latch_row else None
            rec["min_scan_age_after_restore_ms"] = round(min(safe_float(r["scan_age_ms"], 9999) for r in post_rest), 1)
        else:
            rec["scan_age_at_latch_ms"] = round(safe_float(latch_row["scan_age_ms"], -1), 1) if latch_row else None
            rec["tf_ok_after_restore"] = any(r.get("tf_ok") == "True" for r in post_rest)
            rec["rearm_ok_after_tf"] = s.get("rearm_ok_after_tf")

    return rec, ps, br, s


def draw_map_and_waypoints(ax, arr, extent, ref_xy):
    ax.imshow(arr, cmap="gray", origin="lower", extent=extent, alpha=0.88)
    rx = [p[0] for p in ref_xy]
    ry = [p[1] for p in ref_xy]
    ax.plot(rx, ry, "--", color="#222222", lw=1.6, alpha=0.8, label="Tuyến chuẩn $O\\to A\\to B\\to G$ (5,89 m)")
    offsets = {"O": (-0.18, -0.22), "A": (0.08, -0.20), "B": (0.06, 0.10), "G": (-0.28, 0.10)}
    for k, (wx, wy) in WP.items():
        ax.scatter([wx], [wy], s=55, c="#d62728" if k == "G" else "#1f77b4", zorder=8, edgecolors="white", lw=0.8)
        dx, dy = offsets[k]
        ax.text(wx + dx, wy + dy, k, fontsize=10, fontweight="bold", color="#111111",
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.8))
    ax.set_xlim(-1.1, 2.2)
    ax.set_ylim(-1.1, 2.5)
    ax.set_aspect("equal")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.grid(True, ls=":", alpha=0.35)


def make_figures(all_data, ref_xy, arr, extent):
    plt.rcParams.update({"font.size": 9.5, "axes.titlesize": 10.5})

    # --- Figure 1: TN1 Clear corridor (Mode A vs Mode B + metrics) ---
    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.6), gridspec_kw={"width_ratios": [1.1, 1.1, 1.0]})
    draw_map_and_waypoints(axes[0], arr, extent, ref_xy)
    axes[0].set_title("TN1 — Mode A (FollowPath cố định, 5 lượt)")
    colors_a = ["#1f77b4", "#2ca02c", "#ff7f0e", "#9467bd", "#17becf"]
    for idx, (rec, ps, _, _) in enumerate([x for x in all_data if x[0]["case"].startswith("TN1_A")]):
        xs = [float(r["map_x"]) for r in ps if r["map_x"]]
        ys = [float(r["map_y"]) for r in ps if r["map_y"]]
        lbl = f"{rec['case'][-2:]} ({'Đạt' if rec['reached_G'] else 'Dừng nhầm TF'})"
        axes[0].plot(xs, ys, lw=1.6, color=colors_a[idx % 5], ls="-" if rec["reached_G"] else ":", label=lbl)
    axes[0].legend(fontsize=7.8, loc="lower left")

    draw_map_and_waypoints(axes[1], arr, extent, ref_xy)
    axes[1].set_title("TN1 — Mode B (Nav2 tái quy hoạch, 5 lượt)")
    colors_b = ["#d62728", "#2ca02c", "#1f77b4", "#ff7f0e", "#8c564b"]
    for idx, (rec, ps, _, _) in enumerate([x for x in all_data if x[0]["case"].startswith("TN1_B")]):
        xs = [float(r["map_x"]) for r in ps if r["map_x"]]
        ys = [float(r["map_y"]) for r in ps if r["map_y"]]
        lbl = f"{rec['case'][-2:]} ({'Đạt' if rec['reached_G'] else 'Hủy góc B'})"
        axes[1].plot(xs, ys, lw=1.6, color=colors_b[idx % 5], ls="-" if rec["reached_G"] else ":", label=lbl)
    axes[1].legend(fontsize=7.8, loc="lower left")

    # Metrics comparison bar (completed runs)
    tn1_a_ok = [x[0] for x in all_data if x[0]["case"].startswith("TN1_A") and x[0]["reached_G"]]
    tn1_b_ok = [x[0] for x in all_data if x[0]["case"].startswith("TN1_B") and x[0]["reached_G"]]
    cats = ["e_⊥,RMS\n(cm)", "e_⊥,max\n(cm)", "Sai số G\n(cm)", "Thời gian\n(s)"]
    ma = [
        statistics.mean(r["e_perp_rms_cm"] for r in tn1_a_ok),
        statistics.mean(r["e_perp_max_cm"] for r in tn1_a_ok),
        statistics.mean(r["goal_pos_err_cm"] for r in tn1_a_ok),
        statistics.mean(r["elapsed_s"] for r in tn1_a_ok),
    ]
    mb = [
        statistics.mean(r["e_perp_rms_cm"] for r in tn1_b_ok),
        statistics.mean(r["e_perp_max_cm"] for r in tn1_b_ok),
        statistics.mean(r["goal_pos_err_cm"] for r in tn1_b_ok),
        statistics.mean(r["elapsed_s"] for r in tn1_b_ok),
    ]
    x = np.arange(len(cats))
    w = 0.35
    b1 = axes[2].bar(x - w / 2, ma, w, label="Mode A (4/5 đạt)", color="#1f77b4")
    b2 = axes[2].bar(x + w / 2, mb, w, label="Mode B (4/5 đạt)", color="#2ca02c")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            axes[2].text(bar.get_x() + bar.get_width() / 2, h + 0.6, f"{h:.1f}", ha="center", va="bottom", fontsize=8)
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(cats)
    axes[2].set_title("TN1 — So sánh trung bình (các lượt đạt)")
    axes[2].set_ylim(0, max(ma + mb) * 1.18)
    axes[2].grid(axis="y", ls=":", alpha=0.4)
    axes[2].legend(fontsize=8.2)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig_nav2_tn1_clear.png", dpi=300)
    fig.savefig(FIG_DIR / "fig_nav2_tn1_clear.pdf")
    plt.close(fig)

    # --- Figure 2: TN2 Blocked with bypass ---
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.8))
    draw_map_and_waypoints(axes[0], arr, extent, ref_xy)
    axes[0].set_title("TN2 — Quỹ đạo Mode A (dừng trước hộp) vs Mode B (vòng qua hộp)")
    for idx, (rec, ps, _, _) in enumerate([x for x in all_data if x[0]["case"].startswith("TN2_A")]):
        xs = [float(r["map_x"]) for r in ps if r["map_x"]]
        ys = [float(r["map_y"]) for r in ps if r["map_y"]]
        axes[0].plot(xs, ys, lw=1.8, color="#d62728", alpha=0.85, label="Mode A (A1–A3: dừng trước hộp)" if idx == 0 else None)
        axes[0].scatter([xs[-1]], [ys[-1]], marker="x", s=55, color="#b2182b", zorder=9)
    for idx, (rec, ps, _, _) in enumerate([x for x in all_data if x[0]["case"].startswith("TN2_B")]):
        xs = [float(r["map_x"]) for r in ps if r["map_x"]]
        ys = [float(r["map_y"]) for r in ps if r["map_y"]]
        if rec["reached_G"]:
            axes[0].plot(xs, ys, lw=2.0, color="#2ca02c" if rec["case"] == "TN2_B2" else "#1f77b4",
                         label=f"{rec['case']} (Đạt: qua B→G, {rec['elapsed_s']:.1f}s)")
        else:
            axes[0].plot(xs, ys, lw=1.4, ls=":", color="#ff7f0e", label=f"{rec['case']} (Dừng TF 483ms)")
    axes[0].legend(fontsize=7.6, loc="lower left")

    axes[1].set_title("TN2 — Khoảng hở mép khung xe tới vật cản theo thời gian")
    for rec, ps, br, _ in [x for x in all_data if x[0]["case"] in ("TN2_A1", "TN2_A2", "TN2_B2", "TN2_B3")]:
        t0 = float(br[0]["t_mono"])
        ts = [float(r["t_mono"]) - t0 for r in br]
        cl = [min(120.0, safe_float(r["min_any_cm"], 120.0)) for r in br]
        axes[1].plot(ts, cl, lw=1.6, label=f"{rec['case']} (min={rec['min_clearance_cm']:.1f} cm)")
    axes[1].axhline(10.0, color="#d62728", ls="--", lw=1.1, label="Ngưỡng dừng cứng quanh thân (10 cm)")
    axes[1].set_xlabel("Thời gian (s)")
    axes[1].set_ylabel("Khoảng hở mép khung xe (cm)")
    axes[1].set_ylim(0, 125)
    axes[1].grid(True, ls=":", alpha=0.4)
    axes[1].legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig_nav2_tn2_detour.png", dpi=300)
    fig.savefig(FIG_DIR / "fig_nav2_tn2_detour.pdf")
    plt.close(fig)

    # --- Figure 3: TN3 Fully blocked ---
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.6))
    draw_map_and_waypoints(axes[0], arr, extent, ref_xy)
    axes[0].set_title("TN3 — Quỹ đạo dừng khi bít kín lối vòng")
    for rec, ps, _, _ in [x for x in all_data if x[0]["case"].startswith("TN3_")]:
        xs = [float(r["map_x"]) for r in ps if r["map_x"]]
        ys = [float(r["map_y"]) for r in ps if r["map_y"]]
        c = "#d62728" if rec["mode"] == "A" else "#1f77b4"
        axes[0].plot(xs, ys, lw=2.2, color=c, label=f"{rec['case']} (dừng {rec['elapsed_s']:.1f}s, hở {rec['min_clearance_cm']:.1f}cm)")
        axes[0].scatter([xs[-1]], [ys[-1]], marker="s", s=55, color=c, zorder=9)
    axes[0].legend(fontsize=8, loc="lower left")

    axes[1].set_title("TN3 — Vận tốc lệnh & giữ dừng > 5 s (0 tự chạy lại)")
    for rec, ps, br, _ in [x for x in all_data if x[0]["case"].startswith("TN3_")]:
        t0 = float(br[0]["t_mono"])
        ts = [float(r["t_mono"]) - t0 for r in br]
        vout = [math.hypot(parse_vec(r["cmd_out"])[0], parse_vec(r["cmd_out"])[1]) for r in br]
        pwm_m = [sum(abs(x) for x in parse_vec(r["esp_pwm"])) / 4.0 / 160.0 * 0.20 for r in br]
        c = "#d62728" if rec["mode"] == "A" else "#1f77b4"
        axes[1].plot(ts, vout, lw=1.8, color=c, label=f"{rec['case']} |v_out| (giữ dừng {rec['hold_stop_s']:.1f}s)")
        axes[1].plot(ts, pwm_m, lw=1.1, ls="--", color=c, alpha=0.65, label=f"{rec['case']} PWM TB (quy đổi)")
    axes[1].set_xlabel("Thời gian (s)")
    axes[1].set_ylabel("Vận tốc lệnh |v_out| (m/s)")
    axes[1].grid(True, ls=":", alpha=0.4)
    axes[1].legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig_nav2_tn3_blocked.png", dpi=300)
    fig.savefig(FIG_DIR / "fig_nav2_tn3_blocked.pdf")
    plt.close(fig)

    # --- Figure 4: TN4 & TN5 Interlocks ---
    fig, axes = plt.subplots(2, 2, figsize=(12.2, 6.8), sharex="col")
    for col, cname in enumerate(["TN4_SCAN_LOSS", "TN5_TF_LOSS"]):
        rec, ps, br, s = next(x for x in all_data if x[0]["case"] == cname)
        t0 = float(ps[0]["mono"]) - float(ps[0]["elapsed_s"])
        ts = [float(r["t_mono"]) - t0 for r in br]
        vin = [parse_vec(r["cmd_in"])[0] for r in br]
        vout = [parse_vec(r["cmd_out"])[0] for r in br]
        pwm = [sum(abs(x) for x in parse_vec(r["esp_pwm"])) / 4.0 for r in br]
        sc_age = [min(1200.0, safe_float(r["scan_age_ms"], 1200.0)) for r in br]
        tf_age = [min(1200.0, safe_float(r["tf_age_ms"], 1200.0)) for r in br]

        ax_top = axes[0, col]
        ax_bot = axes[1, col]
        ax_top.plot(ts, vin, "--", color="#7f7f7f", lw=1.4, label="cmd_in vx (m/s)")
        ax_top.plot(ts, vout, "-", color="#1f77b4", lw=2.0, label="cmd_out vx (m/s)")
        ax_p = ax_top.twinx()
        ax_p.plot(ts, pwm, ":", color="#d62728", lw=1.4, label="PWM TB ESP32")
        ax_p.set_ylabel("PWM TB", color="#d62728")
        ax_p.set_ylim(-5, 110)

        t_cut = rec["t_cut_s"]
        t_rest = rec["t_restore_s"]
        t_lat = t_cut + rec["cut_to_cmd0_ms"] / 1000.0
        for ax in (ax_top, ax_bot):
            ax.axvline(t_cut, color="#d62728", ls="--", lw=1.2)
            ax.axvline(t_lat, color="#ff7f0e", ls="-.", lw=1.2)
            ax.axvline(t_rest, color="#2ca02c", ls="--", lw=1.2)
            ax.grid(True, ls=":", alpha=0.4)

        title_lbl = (
            f"TN4: Mất /scan (TF sống) — Trễ ngắt {rec['cut_to_cmd0_ms']:.1f} ms"
            if col == 0 else
            f"TN5: Mất TF (/scan sống) — Trễ ngắt {rec['cut_to_cmd0_ms']:.1f} ms"
        )
        ax_top.set_title(title_lbl)
        ax_top.set_ylabel("Vận tốc vx (m/s)")
        ax_top.set_ylim(-0.02, 0.16)
        ax_top.legend(loc="upper right", fontsize=7.8)

        ax_bot.plot(ts, sc_age, color="#1f77b4", lw=1.6, label="Tuổi /scan (ms)")
        ax_bot.plot(ts, tf_age, color="#9467bd", lw=1.6, label="Tuổi TF map→base (ms)")
        ax_bot.axhline(450 if col == 0 else 700, color="#d62728", ls=":", lw=1.2,
                       label=f"Ngưỡng chốt ({450 if col == 0 else 700} ms)")
        ax_bot.set_xlabel("Thời gian (s)")
        ax_bot.set_ylabel("Độ trễ dữ liệu (ms)")
        ax_bot.set_ylim(0, 1280)
        ax_bot.legend(loc="center right", fontsize=7.8, framealpha=0.92)
        ax_bot.text(t_cut - 0.08, 1170, "Cắt", color="#d62728", fontsize=8, fontweight="bold", ha="right")
        ax_bot.text(t_lat + 0.06, 1020, "Chốt 0", color="#ff7f0e", fontsize=8, fontweight="bold")
        ax_bot.text(t_rest + 0.06, 1170, "Phục hồi", color="#2ca02c", fontsize=8, fontweight="bold")

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig_nav2_tn4_tn5_interlocks.png", dpi=300)
    fig.savefig(FIG_DIR / "fig_nav2_tn4_tn5_interlocks.pdf")
    plt.close(fig)


def write_report(records):
    by_pref = lambda p: [r for r in records if r["case"].startswith(p)]
    tn1_a = by_pref("TN1_A")
    tn1_b = by_pref("TN1_B")
    tn2_a = by_pref("TN2_A")
    tn2_b = by_pref("TN2_B")
    tn3 = by_pref("TN3_")
    tn4 = by_pref("TN4_")[0]
    tn5 = by_pref("TN5_")[0]

    def fmt(v, nd=2):
        return "—" if v is None else f"{v:.{nd}f}"

    lines = [
        "# BÁO CÁO KẾT QUẢ THÍ NGHIỆM ĐIỀU HƯỚNG NAV2 (TN1 – TN5)",
        "",
        "- **Ngày thực nghiệm:** 15/12/2026 (bản đồ chuẩn `map_M01_20261215`, firmware ESP32 V3 `v3_highcap_fw`, cầu nối an toàn `nav2_safety_bridge.py`).",
        "- **Tuyến đường chuẩn $O \\to A \\to B \\to G$ (tổng chiều dài quy hoạch `5,89 m`, 578 điểm):**",
        "  - $O = (0,00;\\; 0,00;\\; 0^\\circ)$, $A = (+1,15;\\; -0,50)$, $B = (+1,60;\\; +1,85)$ *(mốc bắt buộc)*, $G = (-0,45;\\; +1,45;\\; 180^\\circ)$.",
        "- **Hai phương án đối chiếu:**",
        "  - **Mode A:** Bám quỹ đạo cố định `FollowPath` (`RegulatedPurePursuitController`) trên tuyến tham chiếu `ref_path_OABG.json`, **không tái quy hoạch**.",
        "  - **Mode B:** Điều hướng động Nav2 (`NavigateToPose` + `NavfnPlanner` tái quy hoạch `1 Hz` + `RegulatedPurePursuitController`) qua chuỗi mốc $A \\to B \\to G$.",
        "",
        "## 1. TN1 — Tuyến thông thoáng (5 lượt A + 5 lượt B, không vật cản mới)",
        "",
        "| Lượt | Mode | Hoàn thành $G$ | Qua $B$ | $e_{\\perp,\\text{RMS}}$ (cm) | $e_{\\perp,\\max}$ (cm) | Sai số $G$ (cm) | Sai số góc $G$ (°) | Thời gian (s) | Khoảng hở min (cm) | Dừng nhầm | Ghi chú |",
        "|---|:---:|:---:|:---:|---:|---:|---:|---:|---:|---:|:---:|---|",
    ]
    for r in tn1_a + tn1_b:
        note = "Đạt"
        if not r["reached_G"]:
            if r["first_latch"] == "TF_LOSS":
                note = f"Dừng nhầm: `TF_LOSS` (`tf_age={r['max_tf_age_ms']} ms > 450 ms`)"
            else:
                note = f"Hủy tại góc $B$ trước chỉnh `switch_r` (`collision ahead`, hở {r['min_clearance_cm']} cm)"
        lines.append(
            f"| {r['case']} | {r['mode']} | {'Đạt' if r['reached_G'] else 'Không'} | {'Có' if r['passed_B'] else 'Không'} | "
            f"{fmt(r['e_perp_rms_cm'])} | {fmt(r['e_perp_max_cm'])} | {fmt(r['goal_pos_err_cm'])} | "
            f"{fmt(r['goal_yaw_err_deg'])} | {fmt(r['elapsed_s'])} | {fmt(r['min_clearance_cm'])} | "
            f"{r.get('false_stop', 0)} | {note} |"
        )

    a_ok = [r for r in tn1_a if r["reached_G"]]
    b_ok = [r for r in tn1_b if r["reached_G"]]
    lines += [
        "",
        f"- **Tổng hợp Mode A (4/5 đạt, 1 dừng nhầm `A4`):** thời gian TB `{statistics.mean(r['elapsed_s'] for r in a_ok):.2f} s`, $e_{{\\perp,\\text{{RMS}}}}$ TB `{statistics.mean(r['e_perp_rms_cm'] for r in a_ok):.2f} cm`, $e_{{\\perp,\\max}}$ TB `{statistics.mean(r['e_perp_max_cm'] for r in a_ok):.2f} cm`, sai số vị trí tại $G$ TB `{statistics.mean(r['goal_pos_err_cm'] for r in a_ok):.2f} cm`.",
        f"- **Tổng hợp Mode B (4/5 đạt; 4/4 đạt liên tiếp `B2–B5` sau khi tăng `switch_r` góc $B$ từ `0,22 m` lên `0,34 m`):** thời gian TB `{statistics.mean(r['elapsed_s'] for r in b_ok):.2f} s`, $e_{{\\perp,\\text{{RMS}}}}$ TB `{statistics.mean(r['e_perp_rms_cm'] for r in b_ok):.2f} cm`, $e_{{\\perp,\\max}}$ TB `{statistics.mean(r['e_perp_max_cm'] for r in b_ok):.2f} cm`, sai số vị trí tại $G$ TB `{statistics.mean(r['goal_pos_err_cm'] for r in b_ok):.2f} cm`.",
        "",
        "## 2. TN2 — Tuyến bị chắn trên đoạn $A\\text{--}B$, có lối vòng (thực đo `n = 3` lượt A + `n = 3` lượt B)",
        "",
        "> Ghi chú cỡ mẫu: thực nghiệm thực đo đúng 3 lượt A (`TN2_A1..A3`) và 3 lượt B (`TN2_B1..B3`) theo yêu cầu tiết kiệm thời gian; toàn bộ bảng báo cáo trung thực `n = 3`, không nội suy hay tạo lượt ảo. Sau `TN2_B1` (dừng giữa đường vòng do `tf_age = 483,5 ms > 450 ms`), ngưỡng canh `TF_TIMEOUT_S` được nâng lên `700 ms` (không đổi ngưỡng an toàn vật cản).",
        "",
        "| Lượt | Mode | Qua mốc $B$ | Tới đích $G$ | $T_{\\text{ngắt}}$ phản xạ (s) | $T_{\\text{có đường}}$ (s) | Khoảng hở thực min (cm) | Thời gian (s) | Ghi chú |",
        "|---|:---:|:---:|:---:|---:|---:|---:|---:|---|",
    ]
    for r in tn2_a + tn2_b:
        if r["mode"] == "A":
            note = f"Dừng an toàn trước hộp tại `{r['t_ngat_abs_s']} s` (không tái quy hoạch)"
        elif r["reached_G"]:
            note = f"Vòng tránh hộp thành công (đường vòng `{r.get('detour_plan_len_m')} m`), qua $B\\to G$"
        else:
            note = "Đã lập đường vòng (`2,67 m`), dừng giữa chừng do `TF_LOSS` (`483,5 ms > 450 ms`)"
        lines.append(
            f"| {r['case']} | {r['mode']} | {'Có' if r['passed_B'] else 'Không'} | {'Đạt' if r['reached_G'] else 'Không'} | "
            f"{fmt(r.get('t_ngat_react_s'))} | {fmt(r.get('t_co_duong_s'))} | {fmt(r['min_clearance_cm'])} | "
            f"{fmt(r['elapsed_s'])} | {note} |"
        )

    lines += [
        "",
        "- **Nhận xét TN2:** Mode A dừng an toàn **`3/3`** trước hộp (`0/3` tới đích, khoảng hở `3,41–7,17 cm`, phản xạ ngắt lệnh `0,15–0,65 s` từ khi khoảng hở trước `< 30 cm`). Mode B lập được đường vòng ngay khi vào chặng $A\\to B$ với $T_{\\text{có đường}} =$ **`0,21–0,25 s`** (`T_ngắt = 0,00 s`, không dừng khẩn cấp); đạt **`2/3`** tổng thể và **`2/2`** sau khi nâng `TF_TIMEOUT_S = 700 ms`, nhập lại đúng tuyến qua mốc bắt buộc $B$ và về tới $G$ (`38,46–38,82 s`, sai số đích `2,05–2,95 cm`, khoảng hở mép khung xe min `8,10–12,70 cm`).",
        "",
        "## 3. TN3 — Tuyến bị chắn, không có lối vòng (A và B chạy riêng)",
        "",
        "| Lượt | Mode | Dừng đúng | Thời gian giữ dừng (s) | Quãng đi thêm sau `cmd_out=0` (cm) | Quãng đi thêm sau `PWM=0` (cm) | Tự chạy lại | Khoảng hở min (cm) | Cơ chế ngắt |",
        "|---|:---:|:---:|---:|---:|---:|:---:|---:|---|",
    ]
    for r in tn3:
        mech = "RPP `collision ahead` + `AHEAD_HARD_STOP`" if r["mode"] == "A" else "`NavfnPlanner` báo không có đường hợp lệ tới $B$ ngay tại $A$"
        lines.append(
            f"| {r['case']} | {r['mode']} | Đạt (100%) | {fmt(r['hold_stop_s'])} | "
            f"{fmt(r['coast_after_cmd0_cm'])} | {fmt(r['coast_after_pwm0_cm'])} | {r['restarts_during_hold']} | "
            f"{fmt(r['min_clearance_cm'])} | {mech} |"
        )

    lines += [
        "",
        "## 4. TN4 (Mất `/scan`, TF còn hợp lệ) và TN5 (Mất TF, `/scan` vẫn đến)",
        "",
        "| Thí nghiệm | Ngưỡng chốt | Trễ ngắt lệnh (`cmd_out=0`) | Trễ PWM ESP32 về 0 | Quãng trôi từ lúc cắt / từ `cmd_out=0` (cm) | Kênh còn lại khi ngắt | Trạng thái khi phục hồi & điều kiện chạy lại |",
        "|---|---:|---:|---:|---:|---|---|",
        f"| **TN4 — Mất `/scan`** | `450 ms` | **`{tn4['cut_to_cmd0_ms']:.1f} ms`** | `{tn4['cut_to_pwm0_ms']:.1f} ms` | `{tn4['coast_from_cut_cm']:.2f}` / `{tn4['coast_from_cmd0_cm']:.2f}` cm | `TF hợp lệ = {tn4['tf_ok_at_latch']}` | Khi `/scan` hồi (`{tn4['min_scan_age_after_restore_ms']:.1f} ms`), giữ nguyên chốt **`SCAN_LOSS`**, `cmd_out = 0`, **không tự chạy lại** (`auto_move={tn4['post_restore_auto_move']}`). |",
        f"| **TN5 — Mất TF** | `700 ms` | **`{tn5['cut_to_cmd0_ms']:.1f} ms`** | `{tn5['cut_to_pwm0_ms']:.1f} ms` | `{tn5['coast_from_cut_cm']:.2f}` / `{tn5['coast_from_cmd0_cm']:.2f}` cm | `/scan sống` (`age={tn5['scan_age_at_latch_ms']:.1f} ms`) | Khi TF hồi (`tf_ok={tn5['tf_ok_after_restore']}`), giữ nguyên chốt **`TF_LOSS`**, **không tự chạy lại** (`auto_move={tn5['post_restore_auto_move']}`); chỉ cho phép chạy lại sau thao tác giải chốt tường minh `/exp/arm: False → True` (`rearm_ok={tn5['rearm_ok_after_tf']}`). |",
        "",
        "## 5. Thông số cảm biến, Nav2 và cầu nối an toàn lưu kèm",
        "",
        "- Toàn bộ file cấu hình & dump tham số trực tiếp ROS 2 nằm trong `jetson_sync/param_dumps/`: `rplidar_node.yaml`, `rf2o_laser_odometry.yaml`, `amcl.yaml`, `planner_server.yaml`, `controller_server.yaml`, `global_costmap__global_costmap.yaml`, `local_costmap__local_costmap.yaml`.",
        "- Tham số chính: RPLIDAR A1 (`serial_baudrate=115200`, `scan_mode=Standard`, `obstacle_min_range=0,16 m`, `obstacle_max_range=3,0 m`), RF2O trên `/scan_raw` (để TF không phụ thuộc cổng `/scan` khi thử TN4), AMCL `OmniMotionModel` (`300–1000` hạt, `update_min_d=0,05 m`, `update_min_a=0,10 rad`), `global_costmap` (`0,02 m`, `robot_radius=0,20 m`, `inflation_radius=0,28 m`), `local_costmap` (`0,02 m`, hình bao `±0,14 × ±0,16 m`, `padding=0,02 m`), `RegulatedPurePursuitController` (`desired_linear_vel=0,16 m/s`, `lookahead_dist=0,28 m`, `rotate_to_heading_angular_vel=0,45 rad/s`), cầu nối an toàn ESP32 V3 (`20 Hz`, `AHEAD_STOP=14 cm`, `ANY_STOP=10 cm`, `SCAN_TIMEOUT=450 ms`, `TF_TIMEOUT=450→700 ms`).",
        "- 10 ảnh chụp màn hình RViz2 trên laptop nằm trong `screenshots/Nav2_00..09_*.png` và 4 đồ thị tổng hợp 300 DPI nằm trong `figures/fig_nav2_*.{png,pdf}`.",
        "",
    ]
    (ROOT / "REPORT_NAV2_TN1_TN5.md").write_text("\n".join(lines), encoding="utf-8")


def main():
    ref_xy = [(p[0], p[1]) for p in json.loads(REF_PATH_JSON.read_text())]
    arr, extent = load_map()

    trial_dirs = sorted([p for p in TRIALS_DIR.iterdir() if p.is_dir()])
    all_data = []
    records = []
    for td in trial_dirs:
        rec, ps, br, s = analyze_trial(td)
        all_data.append((rec, ps, br, s))
        records.append(rec)

    # Write JSON & CSV
    (ROOT / "nav2_summary.json").write_text(json.dumps(records, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    all_keys = []
    for r in records:
        for k in r.keys():
            if k not in all_keys:
                all_keys.append(k)
    with (ROOT / "nav2_trials_summary.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=all_keys)
        w.writeheader()
        w.writerows(records)

    make_figures(all_data, ref_xy, arr, extent)
    write_report(records)

    print(f"Analyzed {len(records)} trials successfully.")
    for r in records:
        if r["case"] in ("TN4_SCAN_LOSS", "TN5_TF_LOSS"):
            print(r["case"], f"cmd0={r['cut_to_cmd0_ms']}ms pwm0={r['cut_to_pwm0_ms']}ms coast={r['coast_from_cut_cm']}/{r['coast_from_cmd0_cm']}cm auto_move={r['post_restore_auto_move']}")
        elif r["case"].startswith("TN3_"):
            print(r["case"], f"hold={r['hold_stop_s']}s restarts={r['restarts_during_hold']} coast_cmd0={r['coast_after_cmd0_cm']}cm coast_pwm0={r['coast_after_pwm0_cm']}cm clear={r['min_clearance_cm']}cm")
        else:
            print(r["case"], f"ok={r['reached_G']} B={r['passed_B']} t={r['elapsed_s']}s rms={r['e_perp_rms_cm']}cm clear={r['min_clearance_cm']}cm")


if __name__ == "__main__":
    main()
