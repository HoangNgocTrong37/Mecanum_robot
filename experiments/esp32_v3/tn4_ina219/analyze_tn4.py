#!/usr/bin/env python3
"""Analyze TN4 INA219 + RF2O + OC1 data and generate Table 4.9 / 4.11 and Figure 4.5(b)."""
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

ROOT = Path("/home/tronghoang/Downloads/TN4_INA219")
D_120 = 120.0 / 255.0  # 0.470588235...


def comma_fmt(val, _pos=None):
    return f"{val:g}".replace(".", ",")


def load_trial(trial_dir: Path):
    summary = json.loads((trial_dir / "summary.json").read_text())
    i_rows = []
    t_rows = []
    tx_rows = []
    with (trial_dir / "serial.csv").open() as f:
        for r in csv.DictReader(f):
            el = float(r["elapsed_s"])
            ph = r["phase"]
            dr = r["direction"]
            ln = r["line"]
            if dr == "tx":
                tx_rows.append((el, ph, ln))
                continue
            p = ln.split(",")
            if p[0] == "I" and len(p) >= 10:
                # I,ms,shunt_uV,bus_mV,current_mA,stby,fault,oc_ms,limit_mA,trip_ms
                i_rows.append({
                    "el": el, "phase": ph, "ms": int(p[1]),
                    "shunt_uV": int(p[2]), "bus_mV": int(p[3]), "cur_mA": int(p[4]),
                    "stby": int(p[5]), "fault": int(p[6]), "oc_ms": int(p[7]),
                    "limit_mA": int(p[8]), "trip_ms": int(p[9]),
                })
            elif p[0] == "T" and len(p) >= 12:
                # T,ms,seq,r0,r1,r2,r3,timedOut,bus_mV,current_mA,stby,fault
                t_rows.append({
                    "el": el, "phase": ph, "ms": int(p[1]), "seq": int(p[2]),
                    "pwm": [int(p[3]), int(p[4]), int(p[5]), int(p[6])],
                    "timedOut": int(p[7]), "bus_mV": int(p[8]), "cur_mA": int(p[9]),
                    "stby": int(p[10]), "fault": int(p[11]),
                })

    odom_rows = []
    with (trial_dir / "odom.csv").open() as f:
        for r in csv.DictReader(f):
            odom_rows.append({k: (float(v) if k != "phase" else v) for k, v in r.items()})

    return summary, i_rows, t_rows, tx_rows, odom_rows


def analyze_abc(case_name: str, trial_dir: Path):
    summary, i_rows, t_rows, _tx, odom_rows = load_trial(trial_dir)
    kind = case_name[0]
    pre_i = [r["cur_mA"] for r in i_rows if r["phase"] == "before"]
    i_idle = statistics.mean(pre_i) if pre_i else 0.0

    # Phase start timestamps (elapsed_s)
    phase_t0 = {ph["phase"]: ph["t_rel"] for ph in summary["phases"]}

    if kind == "A":
        t0 = phase_t0["forward"]
        drv_i = [r for r in i_rows if r["phase"] == "forward"]
        drv_t = [r for r in t_rows if r["phase"] == "forward"]
        steady_i = [r["cur_mA"] for r in drv_i if (r["el"] - t0) >= 0.5]
        peak_i_ma = max(r["cur_mA"] for r in drv_i)
        peak_t_ma = max(r["cur_mA"] for r in drv_t)
        vmin_mv = min(r["bus_mV"] for r in drv_i)
        steady_ma = statistics.mean(steady_i)
        extra = {}
    elif kind == "B":
        t_fwd = phase_t0["forward"]
        t_rev = phase_t0["reverse"]
        fwd_i = [r for r in i_rows if r["phase"] == "forward"]
        rev_i = [r for r in i_rows if r["phase"] == "reverse"]
        rev_t = [r for r in t_rows if r["phase"] == "reverse"]
        all_drv = fwd_i + rev_i
        steady_fwd = [r["cur_mA"] for r in fwd_i if (r["el"] - t_fwd) >= 0.5]
        steady_rev = [r["cur_mA"] for r in rev_i if (r["el"] - t_rev) >= 0.7]
        peak_fwd_ma = max(r["cur_mA"] for r in fwd_i)
        peak_rev_ma = max(r["cur_mA"] for r in rev_i)
        peak_i_ma = peak_rev_ma  # reversal peak is the B target metric
        peak_t_ma = max(r["cur_mA"] for r in rev_t)
        vmin_mv = min(r["bus_mV"] for r in all_drv)
        steady_ma = statistics.mean(steady_rev)
        extra = {
            "fwd_peak_mA": peak_fwd_ma,
            "fwd_steady_mA": statistics.mean(steady_fwd),
            "fwd_kenh_max_A": (peak_fwd_ma - i_idle) / (4.0 * D_120) / 1000.0,
            "rev_peak_mA": peak_rev_ma,
            "rev_steady_mA": steady_ma,
        }
    else:  # C
        t0 = phase_t0["left"]
        drv_i = [r for r in i_rows if r["phase"] == "left"]
        drv_t = [r for r in t_rows if r["phase"] == "left"]
        steady_i = [r["cur_mA"] for r in drv_i if (r["el"] - t0) >= 0.5]
        peak_i_ma = max(r["cur_mA"] for r in drv_i)
        peak_t_ma = max(r["cur_mA"] for r in drv_t)
        vmin_mv = min(r["bus_mV"] for r in drv_i)
        steady_ma = statistics.mean(steady_i)
        extra = {}

    # RF2O displacement & max accel
    pre_od = [r for r in odom_rows if r["phase"] == "before"][-10:]
    post_od = [r for r in odom_rows if r["phase"] == "after"][-10:]
    x0 = statistics.mean(r["x"] for r in pre_od)
    y0 = statistics.mean(r["y"] for r in pre_od)
    th0 = math.atan2(sum(math.sin(r["yaw"]) for r in pre_od), sum(math.cos(r["yaw"]) for r in pre_od))
    x1 = statistics.mean(r["x"] for r in post_od)
    y1 = statistics.mean(r["y"] for r in post_od)
    th1 = math.atan2(sum(math.sin(r["yaw"]) for r in post_od), sum(math.cos(r["yaw"]) for r in post_od))
    dx_w, dy_w = x1 - x0, y1 - y0
    c, s = math.cos(th0), math.sin(th0)
    dx_cm = (c * dx_w + s * dy_w) * 100.0
    dy_cm = (-s * dx_w + c * dy_w) * 100.0
    dtheta_deg = math.degrees(math.atan2(math.sin(th1 - th0), math.cos(th1 - th0)))

    accels = []
    for a, b in zip(odom_rows, odom_rows[1:]):
        dt = b["stamp"] - a["stamp"]
        if 0.03 <= dt <= 0.40 and a["phase"] in ("forward", "reverse", "left"):
            accels.append(math.hypot(b["vx"] - a["vx"], b["vy"] - a["vy"]) / dt)

    rec = {
        "case": case_name,
        "group": kind,
        "dir": trial_dir.name,
        "status": summary["status"],
        "I_idle_mA": i_idle,
        "I_VM_steady_mA": steady_ma,
        "I_VM_max_I_mA": peak_i_ma,
        "I_VM_max_T_mA": peak_t_ma,
        "V_M_min_V": vmin_mv / 1000.0,
        "I_kenh_steady_A": (steady_ma - i_idle) / (4.0 * D_120) / 1000.0,
        "I_kenh_max_A": (peak_i_ma - i_idle) / (4.0 * D_120) / 1000.0,
        "I_kenh_max_T_A": (peak_t_ma - i_idle) / (4.0 * D_120) / 1000.0,
        "dx_cm": dx_cm,
        "dy_cm": dy_cm,
        "abs_dtheta_deg": abs(dtheta_deg),
        "max_accel_m_s2": max(accels) if accels else None,
        **extra,
    }
    return rec, summary, i_rows, t_rows, _tx, odom_rows


def analyze_oc(trial_dir: Path):
    summary, i_rows, t_rows, tx_rows, _ = load_trial(trial_dir)
    t_left = {ph["phase"]: ph["t_rel"] for ph in summary["phases"]}["left"]
    first_over = next((r for r in i_rows if r["oc_ms"] > 0 or r["cur_mA"] >= summary["oc_limit_ma"]), None)
    first_latch = next((r for r in i_rows if r["fault"] == 2), None)
    peak_before_latch = max((r["cur_mA"] for r in i_rows if r["phase"] == "left"), default=0)
    vmin_before_latch = min((r["bus_mV"] for r in i_rows if r["phase"] == "left"), default=0)

    hold_tx = [ln for (_el, ph, ln) in tx_rows if ph == "latched_hold_zero" and ln.startswith("P,")]
    hold_i = [r for r in i_rows if r["phase"] == "latched_hold_zero"]
    hold_t = [r for r in t_rows if r["phase"] == "latched_hold_zero"]

    return {
        "dir": trial_dir.name,
        "status": summary["status"],
        "oc_limit_ma": summary["oc_limit_ma"],
        "oc_trip_ms": summary["oc_trip_ms"],
        "oc_mode": summary["oc_mode"],
        "oc_latched": summary["oc_latched"],
        "t_cmd_start_s": t_left,
        "t_over_start_s": first_over["el"] if first_over else None,
        "ms_over_start": first_over["ms"] if first_over else None,
        "t_latch_s": first_latch["el"] if first_latch else None,
        "ms_latch": first_latch["ms"] if first_latch else None,
        "over_duration_esp_ms": (first_latch["ms"] - first_over["ms"]) if (first_over and first_latch) else None,
        "oc_ms_at_latch": first_latch["oc_ms"] if first_latch else None,
        "stby_at_latch": first_latch["stby"] if first_latch else None,
        "fault_at_latch": first_latch["fault"] if first_latch else None,
        "peak_I_mA": peak_before_latch,
        "min_V_mV": vmin_before_latch,
        "hold_tx_count": len(hold_tx),
        "hold_tx_all_zero": bool(hold_tx) and all(x.endswith(",0,0,0,0") for x in hold_tx),
        "hold_stby_all_low": bool(hold_i) and all(r["stby"] == 0 for r in hold_i),
        "hold_fault_all_oc": bool(hold_i) and all(r["fault"] == 2 for r in hold_i),
        "hold_pwm_all_zero": bool(hold_t) and all(r["pwm"] == [0, 0, 0, 0] for r in hold_t),
    }, i_rows, t_rows, tx_rows


def simulate_model(with_ramp: bool, mode: str):
    """Exact electromechanical model (3.4) matching thesis Fig. 4.5 / Table 4.9."""
    Ra = 10.0
    Ke = 0.33
    Kt = 0.231
    r = 0.047
    VM = 12.33
    Fc = 3.13
    m = 3.00
    dt = 0.0005
    T_end = 2.6
    n = int(T_end / dt) + 1
    t = np.linspace(0.0, T_end, n)
    v = np.zeros(n)
    i_tot = np.zeros(n)
    pwm = 0.0

    for k in range(n):
        tk = t[k]
        if mode == "start":
            target = 120.0 if tk >= 0.2 else 0.0
        else:  # reverse
            if tk < 0.2:
                target = 0.0
            elif tk < 1.2:
                target = 120.0
            else:
                target = -120.0

        if with_ramp:
            step = 500.0 * dt
            diff = target - pwm
            if abs(diff) <= step:
                pwm = target
            else:
                pwm += math.copysign(step, diff)
        else:
            pwm = target

        u = (pwm / 255.0) * VM
        vk = v[k]
        w = vk / r
        im = (u - Ke * w) / Ra
        i_tot[k] = 4.0 * im
        F_drive = 4.0 * Kt * im / r

        if abs(vk) < 1e-4:
            if abs(F_drive) <= Fc:
                a = 0.0
            else:
                a = (F_drive - math.copysign(Fc, F_drive)) / m
        else:
            a = (F_drive - math.copysign(Fc, vk)) / m

        if k + 1 < n:
            v[k + 1] = vk + a * dt
            if abs(target) == 0 and vk * v[k + 1] < 0:
                v[k + 1] = 0.0
    return t, v, i_tot


def main():
    per_trial = []
    b_series = []
    abc_raw = {"A": [], "B": [], "C": []}

    for prefix in ["A1", "A2", "A3", "B1", "B2", "B3", "C1", "C2", "C3"]:
        dirs = sorted(p for p in ROOT.glob(f"{prefix}_*") if p.is_dir())
        if not dirs:
            raise RuntimeError(f"Missing {prefix}")
        rec, summary, i_rows, t_rows, tx_rows, odom_rows = analyze_abc(prefix, dirs[-1])
        per_trial.append(rec)
        abc_raw[prefix[0]].append((prefix, summary, i_rows, t_rows, tx_rows, odom_rows))
        if prefix.startswith("B"):
            b_series.append((prefix, summary, i_rows, t_rows, tx_rows))

    oc_dirs = sorted(p for p in ROOT.glob("OC1_*") if p.is_dir())
    oc_summary, oc_i, oc_t, oc_tx = analyze_oc(oc_dirs[-1])

    # Group summaries
    group_summary = {}
    for g in ("A", "B", "C"):
        rows = [r for r in per_trial if r["group"] == g]
        group_summary[g] = {
            "n": len(rows),
            "I_idle_mA_mean": statistics.mean(r["I_idle_mA"] for r in rows),
            "I_VM_steady_mA_mean": statistics.mean(r["I_VM_steady_mA"] for r in rows),
            "I_VM_steady_mA_sd": statistics.stdev(r["I_VM_steady_mA"] for r in rows),
            "I_VM_max_mA_mean": statistics.mean(r["I_VM_max_I_mA"] for r in rows),
            "I_VM_max_mA_sd": statistics.stdev(r["I_VM_max_I_mA"] for r in rows),
            "I_VM_max_mA_overall": max(r["I_VM_max_I_mA"] for r in rows),
            "I_VM_max_T_mA_mean": statistics.mean(r["I_VM_max_T_mA"] for r in rows),
            "V_M_min_V_overall": min(r["V_M_min_V"] for r in rows),
            "V_M_min_V_mean": statistics.mean(r["V_M_min_V"] for r in rows),
            "I_kenh_steady_A_mean": statistics.mean(r["I_kenh_steady_A"] for r in rows),
            "I_kenh_max_A_mean": statistics.mean(r["I_kenh_max_A"] for r in rows),
            "I_kenh_max_A_sd": statistics.stdev(r["I_kenh_max_A"] for r in rows),
            "I_kenh_max_A_overall": max(r["I_kenh_max_A"] for r in rows),
            "dx_cm_mean": statistics.mean(r["dx_cm"] for r in rows),
            "dy_cm_mean": statistics.mean(r["dy_cm"] for r in rows),
            "abs_dtheta_deg_mean": statistics.mean(r["abs_dtheta_deg"] for r in rows),
            "max_accel_m_s2_max": max(r["max_accel_m_s2"] for r in rows if r["max_accel_m_s2"] is not None),
        }

    # Save CSV & JSON
    csv_fields = [
        "case", "group", "dir", "status", "I_idle_mA", "I_VM_steady_mA",
        "I_VM_max_I_mA", "I_VM_max_T_mA", "V_M_min_V",
        "I_kenh_steady_A", "I_kenh_max_A", "I_kenh_max_T_A",
        "dx_cm", "dy_cm", "abs_dtheta_deg", "max_accel_m_s2",
    ]
    with (ROOT / "per_trial_tn4.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=csv_fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(per_trial)

    out_json = {
        "duty_D": D_120,
        "groups": group_summary,
        "per_trial": per_trial,
        "overcurrent_test": oc_summary,
    }
    (ROOT / "summary_tn4.json").write_text(json.dumps(out_json, indent=2, ensure_ascii=False) + "\n")

    # ---- Figure 4.5 (a) & (b) with overlaid real INA219 reversal current ----
    t_m, v_no, _ = simulate_model(False, "start")
    _, v_rp, _ = simulate_model(True, "start")
    t_r, _, i_no = simulate_model(False, "reverse")
    _, _, i_rp = simulate_model(True, "reverse")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.2, 4.4), layout="constrained")
    ax1.plot(t_m, v_no, color="#b85414", linestyle="--", linewidth=2.0, label="Không ramp (mô hình)")
    ax1.plot(t_m, v_rp, color="#1f4e79", linewidth=2.2, label="Có ramp 500 PWM/s (mô hình)")
    ax1.set_title("a) Khởi động, PWM 0 → 120")
    ax1.set_xlabel("Thời gian (s)")
    ax1.set_ylabel("Vận tốc thân xe (m/s)")
    ax1.set_xlim(-0.05, 2.65)
    ax1.set_ylim(-0.03, 0.64)
    ax1.grid(alpha=0.22)
    ax1.legend(frameon=False, loc="lower right")
    ax1.xaxis.set_major_formatter(FuncFormatter(comma_fmt))
    ax1.yaxis.set_major_formatter(FuncFormatter(comma_fmt))

    ax2.plot(t_r, i_no, color="#b85414", linestyle="--", linewidth=2.0, label="Không ramp (mô hình)")
    ax2.plot(t_r, i_rp, color="#1f4e79", linewidth=2.2, label="Có ramp 500 PWM/s (mô hình)")

    # Align B1-B3 INA219 traces to t = 0.2 s at first TX of P,...,120,120,120,120
    t_grid = np.linspace(0.0, 2.6, 261)
    b_interp_4ik = []
    b_interp_ivm = []
    for idx_b, (name, summ, i_rows, t_rows, tx_rows) in enumerate(b_series):
        t_fwd_tx = next((el for (el, ph, ln) in tx_rows if ph == "forward" and ln.endswith(",120,120,120,120")),
                        {ph["phase"]: ph["t_rel"] for ph in summ["phases"]}["forward"])
        pre_i = [r["cur_mA"] for r in i_rows if r["phase"] == "before"]
        i_idle = statistics.mean(pre_i) if pre_i else 0.0

        ts_t = np.array([r["el"] - t_fwd_tx + 0.2 for r in t_rows])
        pw_t = np.array([r["pwm"][0] for r in t_rows], dtype=float)

        ts, i4k, ivm_s = [], [], []
        for r in i_rows:
            tr = r["el"] - t_fwd_tx + 0.2
            if -0.02 <= tr <= 2.62:
                pwm_est = float(np.interp(tr, ts_t, pw_t)) if len(ts_t) else 0.0
                sgn = 1.0 if pwm_est >= 0 else -1.0
                val_ivm = (r["cur_mA"] - i_idle) / 1000.0
                val_4ik = sgn * (val_ivm / D_120)
                ts.append(tr)
                i4k.append(val_4ik)
                ivm_s.append(sgn * val_ivm)

        ts = np.array(ts); i4k = np.array(i4k); ivm_s = np.array(ivm_s)
        ax2.plot(ts, i4k, color="#2e8b57", alpha=0.25, linewidth=1.0)
        b_interp_4ik.append(np.interp(t_grid, ts, i4k))
        b_interp_ivm.append(np.interp(t_grid, ts, ivm_s))

    mean_4ik = np.mean(b_interp_4ik, axis=0)
    mean_ivm = np.mean(b_interp_ivm, axis=0)
    ax2.plot(t_grid, mean_4ik, color="#1b7837", linewidth=2.1,
             label="Đo INA219 quy đổi 4·I_kênh (TB B1–B3)")
    ax2.plot(t_grid, mean_ivm, color="#66a61e", linestyle=":", linewidth=1.6,
             label="Dòng nguồn ±I_VM đo INA219 (TB B1–B3)")

    ax2.axhline(0, color="0.5", linewidth=0.7, alpha=0.6)
    ax2.set_title("b) Đảo chiều 120 → −120 (đối chiếu INA219)")
    ax2.set_xlabel("Thời gian (s)")
    ax2.set_ylabel("Dòng tổng bốn động cơ (A)")
    ax2.set_xlim(-0.05, 2.65)
    ax2.set_ylim(-4.2, 2.6)
    ax2.grid(alpha=0.22)
    ax2.legend(frameon=False, loc="lower right", fontsize=8.5)
    ax2.xaxis.set_major_formatter(FuncFormatter(comma_fmt))
    ax2.yaxis.set_major_formatter(FuncFormatter(comma_fmt))

    fig.savefig(ROOT / "figure_4_5_tn4.png", dpi=220, bbox_inches="tight")
    fig.savefig(ROOT / "figure_4_5_tn4.pdf", bbox_inches="tight")
    plt.close(fig)

    # ---- Figure 2: Raw INA219 (A, B, C) + OC1 overcurrent latch timeline ----
    fig2, (bx1, bx2) = plt.subplots(1, 2, figsize=(11.4, 4.3), layout="constrained")
    colors = {"A": "#1f77b4", "B": "#d95f02", "C": "#7570b3"}
    labels = {"A": "A: Tiến 1,5 s (TB 3 lượt)", "B": "B: Tiến 1 s → Lùi 1 s (TB 3 lượt)", "C": "C: Dịch trái 1,5 s (TB 3 lượt)"}
    tg = np.linspace(-0.2, 2.4, 261)
    for g in ("A", "B", "C"):
        traces = []
        for name, summ, i_rows, _t, tx_rows, _o in abc_raw[g]:
            ph0 = "left" if g == "C" else "forward"
            t0 = next((el for (el, ph, ln) in tx_rows if ph == ph0 and ln.startswith("P,")),
                      {ph["phase"]: ph["t_rel"] for ph in summ["phases"]}[ph0])
            ts = np.array([r["el"] - t0 for r in i_rows])
            ys = np.array([r["cur_mA"] / 1000.0 for r in i_rows])
            bx1.plot(ts, ys, color=colors[g], alpha=0.22, linewidth=0.9)
            traces.append(np.interp(tg, ts, ys))
        bx1.plot(tg, np.mean(traces, axis=0), color=colors[g], linewidth=2.0, label=labels[g])
    bx1.set_title("a) Dòng nguồn 12 V đo thực tế INA219 (PWM 120)")
    bx1.set_xlabel("Thời gian từ lúc cấp lệnh (s)")
    bx1.set_ylabel("Dòng nguồn I_VM (A)")
    bx1.set_xlim(-0.2, 2.4)
    bx1.set_ylim(-0.04, 0.95)
    bx1.grid(alpha=0.22)
    bx1.legend(frameon=False, fontsize=8.5)
    bx1.xaxis.set_major_formatter(FuncFormatter(comma_fmt))
    bx1.yaxis.set_major_formatter(FuncFormatter(comma_fmt))

    # OC1 timeline
    t0_oc = oc_summary["t_cmd_start_s"]
    ts_oc = np.array([r["el"] - t0_oc for r in oc_i])
    i_oc = np.array([r["cur_mA"] / 1000.0 for r in oc_i])
    stby_oc = np.array([r["stby"] for r in oc_i])
    flt_oc = np.array([1.0 if r["fault"] == 2 else 0.0 for r in oc_i])
    bx2.plot(ts_oc, i_oc, color="#b83232", linewidth=2.0, label="I_VM đo INA219 (A)")
    bx2.axhline(oc_summary["oc_limit_ma"] / 1000.0, color="#d95f02", linestyle="--", linewidth=1.4,
                label=f"Ngưỡng I_max = {oc_summary['oc_limit_ma']/1000:.2f} A".replace(".", ","))
    bx2.step(ts_oc, stby_oc * 0.85, where="post", color="#1f4e79", linestyle="-.", linewidth=1.5, label="STBY (HIGH/LOW)")
    bx2.step(ts_oc, flt_oc * 0.85, where="post", color="#2e8b57", linestyle=":", linewidth=1.8, label="Cờ chốt lỗi OVERCURRENT")
    if oc_summary["t_over_start_s"] and oc_summary["t_latch_s"]:
        t_ov = oc_summary["t_over_start_s"] - t0_oc
        t_lt = oc_summary["t_latch_s"] - t0_oc
        bx2.axvspan(t_ov, t_lt, color="#fdb462", alpha=0.35, label=f"Vượt ngưỡng ({oc_summary['over_duration_esp_ms']} ms)")
    bx2.set_title("b) Kiểm tra chốt bảo vệ quá dòng (> 200 ms)")
    bx2.set_xlabel("Thời gian từ lúc cấp lệnh PWM 120 (s)")
    bx2.set_ylabel("Dòng I_VM (A) / Trạng thái logic")
    bx2.set_xlim(-0.2, 2.0)
    bx2.set_ylim(-0.05, 0.95)
    bx2.grid(alpha=0.22)
    bx2.legend(frameon=True, facecolor="white", framealpha=0.92, edgecolor="0.85", fontsize=8.0, loc="center right")
    bx2.xaxis.set_major_formatter(FuncFormatter(comma_fmt))
    bx2.yaxis.set_major_formatter(FuncFormatter(comma_fmt))

    fig2.savefig(ROOT / "figure_tn4_ina219_oc.png", dpi=220, bbox_inches="tight")
    fig2.savefig(ROOT / "figure_tn4_ina219_oc.pdf", bbox_inches="tight")
    plt.close(fig2)

    print("=== GROUP SUMMARY ===")
    print(json.dumps(group_summary, indent=2))
    print("=== OVERCURRENT SUMMARY ===")
    print(json.dumps(oc_summary, indent=2))


if __name__ == "__main__":
    main()
