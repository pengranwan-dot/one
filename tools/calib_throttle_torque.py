#!/usr/bin/env python3
"""Throttle -> wheel-side torque calibration analyzer for HAIMA_W10.

Pipeline
  input (rosbag2 with /control + /vehicle_state proto in UInt8MultiArray,
         or CSV) -> steady-segment extraction per throttle target ->
  per-target motor/axle torque stats -> through-origin fit for
  throttle_scale -> torque_init / torque_limit suggestions -> plots + csv.

Model (per control_config comments):
  axle_torque[Nm] = motor_torque[Nm] * gear_ratio
  axle_torque[Nm] = throttle_scale * throttle[%]
  traction_force[N] = axle_torque / wheel_radius

Usage
  # rosbag (one or more)
  python3 tools/calib_throttle_torque.py --bag ~/bags/run1 ~/bags/run2
  # csv with columns t,throt_cmd,throt_act,torque,rpm,v,acc,k,brake,gear
  python3 tools/calib_throttle_torque.py --csv data.csv
  # no-data environment check (synthetic csv + synthetic bag, end to end)
  python3 tools/calib_throttle_torque.py --selftest

Outputs in --outdir: steady_segments.csv, 01..04 png, suggested yaml on console.
"""
import argparse
import os
import shutil
import sys

import numpy as np
import pandas as pd

GEAR_MAP = {"D": 2, "N": 1, "R": 3, "P": 4}
GEAR_DRIVE_OK = {2, 0}  # D, or unknown/absent

COLUMN_ALIASES = {
    "t": ["t", "time", "stamp", "timestamp", "sec"],
    "throt_cmd": ["throt_cmd", "throttle_cmd", "cmd", "throttle_command"],
    "throt_act": ["throt_act", "throttle_act", "act", "throttle"],
    "torque": ["torque", "motor_torque", "torque_act", "mtr_torque"],
    "rpm": ["rpm", "motor_rpm", "spd", "speed_rpm"],
    "v": ["v", "speed", "vel", "vehicle_speed"],
    "acc": ["acc", "accel", "acceleration", "long_acc"],
    "k": ["k", "curv", "curvature"],
    "brake": ["brake", "brk", "brake_act"],
    "gear": ["gear", "gear_act", "gear_mode"],
}

REQUIRED = ["t"]


def normalize_columns(df):
    df = df.copy()
    df.columns = [str(c).strip() for c in df.columns]
    lower = {c.lower(): c for c in df.columns}
    out = pd.DataFrame(index=df.index)
    for std, aliases in COLUMN_ALIASES.items():
        col = None
        for a in aliases:
            if a in lower:
                col = lower[a]
                break
        out[std] = df[col] if col is not None else np.nan
    for c in REQUIRED:
        if out[c].isna().all():
            raise SystemExit(f"[ERR] csv: no usable time column ({COLUMN_ALIASES['t']})")
    for c in out.columns:
        if c == "gear":
            out[c] = out[c].map(
                lambda x: GEAR_MAP.get(str(x).strip().upper(), x)
                if isinstance(x, str) else x)
        out[c] = pd.to_numeric(out[c], errors="coerce")
    return out.sort_values("t").reset_index(drop=True).assign(run=0)


# ----------------------------------------------------------- rosbag loading
def _parse_msg(cls, raw):
    m = cls()
    try:
        out = m.parse(raw)
        return out if out is not None else m
    except TypeError:
        return cls.parse(raw)


def _payload_bytes(data):
    if isinstance(data, (bytes, bytearray)):
        return bytes(data)
    for attr in ("tobytes", "tostring"):
        if hasattr(data, attr):
            return bytes(getattr(data, attr)())
    if hasattr(data, "serialized_data"):
        return _payload_bytes(data.serialized_data)
    if hasattr(data, "data"):
        return _payload_bytes(data.data)
    raise TypeError(f"unsupported payload type: {type(data)}")


def _first(seq):
    if seq is None or len(seq) == 0:
        return np.nan
    x = seq[0]
    return np.nan if x is None else float(x)


def load_one_bag(bag_path, ctrl_topic, vs_topic):
    import autonomous_proto as ap
    from rclpy.serialization import deserialize_message
    from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
    from std_msgs.msg import UInt8MultiArray

    reader = SequentialReader()
    opened, last_err = False, ""
    for storage_id in ("sqlite3", "mcap"):
        try:
            reader.open(StorageOptions(uri=str(bag_path), storage_id=storage_id),
                        ConverterOptions("", ""))
            opened = True
            break
        except Exception as e:
            last_err = str(e)
    if not opened:
        print(f"[WARN] {bag_path}: cannot open ({last_err}), skipped")
        return None

    def norm(t):
        return "/" + t.lstrip("/")

    want = {norm(ctrl_topic): "ctrl", norm(vs_topic): "vs"}
    ctrl_rows, vs_rows = [], []
    n = {"ctrl": 0, "vs": 0}
    n_skip, all_topics = 0, set()
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns * 1e-9
        all_topics.add(norm(topic))
        kind = want.get(norm(topic))
        if kind is None:
            continue
        try:
            ros_msg = deserialize_message(_payload_bytes(data), UInt8MultiArray)
            raw = bytes(ros_msg.data)
        except Exception:
            raw = _payload_bytes(data)
        if kind == "ctrl":
            try:
                c = _parse_msg(ap.Control, raw)
            except Exception:
                n_skip += 1
                continue
            ctrl_rows.append((t, _first(c.throttle)))
            n["ctrl"] += 1
        else:
            try:
                vs = _parse_msg(ap.VehicleState, raw)
            except Exception:
                n_skip += 1
                continue
            tq = rpm = np.nan
            if vs.engine:
                e = vs.engine[0]
                tq = np.nan if e.torque is None else float(e.torque)
                rpm = np.nan if e.rpm is None else float(e.rpm)
            gear = np.nan
            if vs.gear:
                try:
                    gear = int(vs.gear[0].mode)
                except (TypeError, ValueError):
                    gear = np.nan
            vs_rows.append((t, _first(vs.throttle), tq, rpm, _first(vs.v),
                            _first(vs.acc), _first(vs.k), _first(vs.brake),
                            gear))
            n["vs"] += 1
    print(f"[INFO] {bag_path}: ctrl={n['ctrl']} vs={n['vs']} skipped={n_skip}")
    if n["vs"] == 0:
        missing = [t for t, k in want.items() if n[k] == 0]
        print(f"[WARN] {bag_path}: no /control//vehicle_state data; "
              f"topics seen: {sorted(all_topics)}; missing: {missing}")
        return None
    vs = pd.DataFrame(vs_rows, columns=["t", "throt_act", "torque", "rpm",
                                        "v", "acc", "k", "brake", "gear"])
    if ctrl_rows:
        ctrl = pd.DataFrame(ctrl_rows, columns=["t", "throt_cmd"]).sort_values("t")
        vs = pd.merge_asof(vs.sort_values("t"), ctrl, on="t",
                           direction="backward", tolerance=1.0)
    else:
        print("[WARN] no /control msgs, throt_cmd=NaN")
        vs["throt_cmd"] = np.nan
    return vs.sort_values("t").reset_index(drop=True)


def load_bags(bag_list, ctrl_topic, vs_topic):
    dfs, offset = [], 0.0
    for ri, bp in enumerate(bag_list):
        d = load_one_bag(bp, ctrl_topic, vs_topic)
        if d is None or len(d) == 0:
            continue
        d = d.copy()
        d["t"] = d["t"] - d["t"].iloc[0] + offset
        d["run"] = ri
        d["bag"] = str(bp)
        offset = d["t"].iloc[-1] + 60.0
        dfs.append(d)
    if not dfs:
        raise SystemExit("[ERR] no valid bag data")
    return pd.concat(dfs, ignore_index=True).sort_values("t").reset_index(drop=True)


def add_dvdt(df, win_s=1.0):
    """Longitudinal accel from differentiated speed (CAN acc has offset)."""
    df = df.copy()
    t = df["t"].to_numpy(dtype=float)
    v = df["v"].to_numpy(dtype=float)
    run = df["run"].to_numpy() if "run" in df.columns else np.zeros(len(df))
    dv = np.full(len(df), np.nan)
    dt_med = float(np.median(np.diff(t))) if len(t) > 10 else 0.05
    win = max(3, int(round(win_s / max(1e-3, dt_med))))
    if win % 2 == 0:
        win += 1
    vs = pd.Series(v).rolling(win, center=True, min_periods=1).mean().to_numpy()
    for r in np.unique(run):
        m = np.where(run == r)[0]
        if len(m) < 3:
            continue
        dv[m] = np.gradient(vs[m], t[m])
    df["acc_dvdt"] = dv
    df["acc_dvdt_win_s"] = win_s
    return df


# ------------------------------------------------------- steady extraction
def find_steady(df, target, args, relax=False):
    f = 2.0 if relax else 1.0
    acc_col = "acc_dvdt" if args.acc_source == "dvdt" else "acc"
    if acc_col not in df.columns:
        acc_col = "acc"
    acc = df[acc_col].abs()
    cmd_ok = (np.abs(df["throt_cmd"] - target) <= args.cmd_tol * f
              if df["throt_cmd"].notna().any()
              else np.ones(len(df), dtype=bool))
    m_base = (cmd_ok
              & (np.abs(df["throt_act"] - target) <= args.act_tol * f)
              & df["torque"].notna()
              & (acc <= args.max_acc * f)
              & (df["k"].abs() <= args.max_k * f)
              & (df["brake"].fillna(0) <= 0.5))
    if "gear" in df.columns and df["gear"].notna().any():
        m = m_base & (df["gear"].isna() | df["gear"].isin(GEAR_DRIVE_OK))
    else:
        m = m_base
    idx = np.where(m.values)[0]
    if len(idx) == 0:
        return None
    t = df["t"].to_numpy()
    run = df["run"].to_numpy() if "run" in df.columns else np.zeros(len(df))
    blocks, start, prev = [], idx[0], idx[0]
    for i in idx[1:]:
        if (t[i] - t[prev] > args.max_gap_s) or (i - prev > args.max_hole) \
                or (run[i] != run[prev]):
            blocks.append((start, prev))
            start = i
        prev = i
    blocks.append((start, prev))
    dt_med = float(np.median(np.diff(t))) if len(t) > 10 else 0.05
    fs = max(1.0, 1.0 / max(1e-3, dt_med))
    win = max(5, int(args.window_s * fs))
    best = None
    for a, b in blocks:
        if t[b] - t[a] < args.min_len_s:
            continue
        seg = df.iloc[a:b + 1].reset_index(drop=True)
        tq = seg["torque"].to_numpy(dtype=float)
        if len(tq) < win:
            continue
        stds = pd.Series(tq).rolling(win, center=True, min_periods=win).std().to_numpy()
        ok = np.nan_to_num(stds < args.max_tq_std * f, nan=False)
        j = 0
        while j < len(ok):
            if not ok[j]:
                j += 1
                continue
            k = j
            while k < len(ok) and ok[k]:
                k += 1
            dur = float(seg["t"].iloc[min(k - 1, len(seg) - 1)] - seg["t"].iloc[j])
            if dur >= args.min_len_s and (best is None or dur > best[1]):
                best = (seg.iloc[j:k].copy(), dur)
            j = k
    if best is None:
        return None
    seg, dur = best
    n = len(seg)
    lo, hi = int(n * 0.2), int(n * 0.8)
    seg = seg.iloc[lo:hi] if hi > lo else seg
    seg = seg.copy()
    seg["target"] = target
    seg["dur"] = dur
    return seg


# ---------------------------------------------------------------- analysis
def analyze(df, args):
    rows, steady = [], []
    per_run_rows, per_run_segs = [], []
    for tgt in args.targets:
        # global best segment for fitting (unchanged behavior)
        seg = find_steady(df, tgt, args, relax=False)
        src = "strict"
        if seg is None:
            seg = find_steady(df, tgt, args, relax=True)
            src = "relaxed"
        if seg is None or len(seg) == 0:
            print(f"[MISS] target {tgt:g}%: no steady segment "
                  f"(relax --act-tol/--max-acc/--max-tq-std/--min-len-s)")
            continue
        steady.append(seg)
        tm = float(seg["torque"].mean())
        acc_col = "acc_dvdt" if args.acc_source == "dvdt" else "acc"
        if acc_col not in seg.columns:
            acc_col = "acc"
        rows.append(dict(
            target_pct=tgt, source=src, n=len(seg),
            dur_s=float(seg["t"].iloc[-1] - seg["t"].iloc[0]),
            throt_act_mean=float(seg["throt_act"].mean()),
            throt_act_std=float(seg["throt_act"].std()),
            torque_mean_Nm=tm, torque_std_Nm=float(seg["torque"].std()),
            acc_mean=float(seg[acc_col].mean()),
            acc_absmax=float(seg[acc_col].abs().max()),
            acc_used=acc_col,
            v_mean_mps=float(seg["v"].mean()) if seg["v"].notna().any() else np.nan,
            v_start=float(seg["v"].iloc[0]) if seg["v"].notna().any() else np.nan,
            v_end=float(seg["v"].iloc[-1]) if seg["v"].notna().any() else np.nan,
            rpm_mean=float(seg["rpm"].mean()) if seg["rpm"].notna().any() else np.nan,
            t_axle_ideal_Nm=tm * args.ratio,
            t_axle_eta_Nm=tm * args.ratio * args.eta,
            force_N=tm * args.ratio / args.radius,
            force_eta_N=tm * args.ratio * args.eta / args.radius,
            rpm_per_v=(float(seg["rpm"].mean()) / float(seg["v"].mean())
                       if seg["rpm"].notna().any() and seg["v"].notna().any()
                       and abs(float(seg["v"].mean())) > 0.3 else np.nan),
            t_start=float(seg["t"].iloc[0]), t_end=float(seg["t"].iloc[-1])))
        print(f"[OK] target {tgt:g}% ({src}): motor={tm:.2f}"
              f"+/-{rows[-1]['torque_std_Nm']:.2f}Nm "
              f"axle={rows[-1]['t_axle_ideal_Nm']:.1f}Nm "
              f"F={rows[-1]['force_N']:.0f}N acc_mean={rows[-1]['acc_mean']:+.3f} "
              f"v={rows[-1]['v_mean_mps']:.2f} dur={rows[-1]['dur_s']:.1f}s")
        # per-run segments for annotation: one best segment per bag/run,
        # so all 8 runs show a value even though only 3 feed the fit.
        for r in sorted(df["run"].unique()):
            sub = df[df["run"] == r]
            s2 = find_steady(sub, tgt, args, relax=False)
            src2 = "strict"
            if s2 is None:
                s2 = find_steady(sub, tgt, args, relax=True)
                src2 = "relaxed"
            if s2 is None or len(s2) == 0:
                continue
            s2 = s2.copy()
            am2 = float(s2[acc_col].mean()) if acc_col in s2.columns \
                else float(s2["acc"].mean())
            per_run_segs.append(s2)
            per_run_rows.append(dict(
                target_pct=tgt, source=src2, run=int(r),
                bag=str(s2["bag"].iloc[0]) if "bag" in s2.columns else "",
                n=len(s2),
                dur_s=float(s2["t"].iloc[-1] - s2["t"].iloc[0]),
                acc_mean=am2,
                t_start=float(s2["t"].iloc[0]),
                t_end=float(s2["t"].iloc[-1])))
            print(f"  [run{int(r)}] target {tgt:g}% ({src2}): "
                  f"acc_mean={am2:+.3f} dur={per_run_rows[-1]['dur_s']:.1f}s")
    res = pd.DataFrame(rows).sort_values("target_pct") if rows else None
    per_run = pd.DataFrame(per_run_rows).sort_values(
        ["target_pct", "run"]) if per_run_rows else None
    return res, steady, per_run, per_run_segs


def suggest_params(res, args):
    if res is None or len(res) == 0:
        return {}
    x = res["throt_act_mean"].to_numpy(dtype=float)
    y = res["t_axle_ideal_Nm"].to_numpy(dtype=float)
    sxx, sxy = float(np.dot(x, x)), float(np.dot(x, y))
    scale = sxy / sxx if sxx > 0 else np.nan
    yhat = scale * x
    ss_res = float(np.sum((y - yhat) ** 2))
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else np.nan
    sug = {"throttle_scale": scale, "fit_r2": r2, "fit_n": len(res)}
    low = res.iloc[0]
    sug["torque_init"] = round(low["t_axle_ideal_Nm"] * 0.7 / 10.0) * 10.0
    sug["torque_init_from_pct"] = float(low["target_pct"])
    sug["torque_limit_conservative"] = round(res["t_axle_ideal_Nm"].max() * 1.2 / 100.0) * 100.0
    return sug


# ------------------------------------------------------------------- plots
def make_plots(df, steady, res, sug, args, per_run=None, per_run_segs=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = df["t"].iloc[0]
    tr = df["t"] - t0
    plot_df = df
    if "acc_dvdt" not in plot_df.columns:
        plot_df = add_dvdt(plot_df, win_s=getattr(args, "dvdt_win_s", 1.0))
    # annotation segments: prefer per-run list (all 8 runs), fall back to
    # the 3 global fit segments.
    ann = per_run_segs if per_run_segs else steady
    fig, axes = plt.subplots(5, 1, figsize=(13, 12), sharex=True)
    axes[0].plot(tr, plot_df["throt_act"], lw=0.9, label="throt_act")
    if plot_df["throt_cmd"].notna().any():
        axes[0].plot(tr, plot_df["throt_cmd"], lw=0.9, label="throt_cmd")
    axes[0].set_ylabel("throttle %")
    axes[0].legend(loc="upper right")
    axes[0].grid(True, alpha=0.3)
    axes[1].plot(tr, plot_df["torque"], lw=0.9, color="tab:orange")
    axes[1].set_ylabel("motor torque Nm")
    axes[1].grid(True, alpha=0.3)
    axes[2].plot(tr, plot_df["v"], lw=0.9, color="tab:green")
    axes[2].set_ylabel("v m/s")
    axes[2].grid(True, alpha=0.3)
    axes[3].plot(tr, plot_df["acc_dvdt"], lw=0.9, color="tab:purple")
    axes[3].axhline(0.0, color="k", lw=0.8, alpha=0.5)
    axes[3].set_ylabel("acc from v (dv/dt) m/s^2")
    axes[3].grid(True, alpha=0.3)
    # Fix y-range so small cruise accelerations are visible (brake spikes
    # otherwise squash the scale). Use brake-free percentiles, clip to a
    # sane window, and annotate each selected segment with its mean value.
    try:
        free = plot_df["acc_dvdt"].to_numpy(dtype=float)[
            plot_df["brake"].fillna(0).to_numpy() <= 0.5]
        free = free[np.isfinite(free)]
        if free.size > 10:
            lo = float(np.percentile(free, 0.5))
            hi = float(np.percentile(free, 99.5))
            lo = max(lo, -2.0)
            hi = min(max(hi, 0.8), 3.0)
            if hi - lo < 0.5:
                hi = lo + 0.5
            axes[3].set_ylim(lo, hi)
    except Exception:
        pass
    axes[4].plot(tr, plot_df["acc"], lw=0.9, color="tab:red")
    axes[4].set_ylabel("acc CAN raw m/s^2")
    axes[4].set_xlabel("t s")
    axes[4].grid(True, alpha=0.3)
    # shade FIRST so labels draw on top: global fit segments blue,
    # per-run-only segments light gray
    fit_keys = {(float(s["t"].iloc[0]), float(s["t"].iloc[-1])) for s in steady}
    for seg in ann:
        key = (float(seg["t"].iloc[0]), float(seg["t"].iloc[-1]))
        s0, s1 = seg["t"].iloc[0] - t0, seg["t"].iloc[-1] - t0
        color = "tab:blue" if key in fit_keys else "tab:gray"
        alpha = 0.25 if key in fit_keys else 0.30
        for ax in axes:
            ax.axvspan(s0, s1, alpha=alpha, color=color, zorder=1)
    for seg in ann:
        try:
            col = "acc_dvdt" if "acc_dvdt" in seg.columns else "acc"
            am = float(seg[col].mean())
            r = int(seg["run"].iloc[0]) if "run" in seg.columns else -1
            xc = (seg["t"].iloc[0] + seg["t"].iloc[-1]) / 2.0 - t0
            # Only the 4th panel (dv/dt accel) gets a numeric label.
            ax = axes[3]
            yl, yh = ax.get_ylim()
            ax.text(xc, yh - 0.08 * (yh - yl),
                    f"R{r} {am:+.3f}",
                    ha="center", va="top", fontsize=8, zorder=5,
                    color="white",
                    bbox=dict(boxstyle="round,pad=0.2", fc="tab:purple",
                               ec="none", alpha=0.95))
        except Exception:
            pass
    fig.suptitle("steady-segment overview (shaded = selected)")
    fig.tight_layout()
    fig.savefig(os.path.join(args.outdir, "01_timeseries.png"), dpi=150)
    plt.close(fig)

    if res is not None and len(res) > 0:
        fig, ax1 = plt.subplots(figsize=(8, 5.5))
        ax1.errorbar(res["target_pct"], res["torque_mean_Nm"],
                     yerr=res["torque_std_Nm"], fmt="o-", capsize=4,
                     label="motor torque")
        ax1.errorbar(res["target_pct"], res["t_axle_ideal_Nm"] / args.ratio * 0
                     + res["t_axle_ideal_Nm"], yerr=res["torque_std_Nm"] * args.ratio,
                     fmt="s--", capsize=4, label="axle torque (x ratio)")
        if sug.get("throttle_scale") == sug.get("throttle_scale"):
            sc = sug["throttle_scale"]
            xs = np.linspace(0, res["target_pct"].max() * 1.1, 20)
            ax1.plot(xs, sc * xs / args.ratio, lw=1.0, color="tab:gray",
                     label=f"fit motor: {sc / args.ratio:.2f}*thr")
            ax1.plot(xs, sc * xs, lw=1.0, ls=":", color="k",
                     label=f"fit axle: {sc:.1f}*thr")
        ax1.set_xlabel("throttle %")
        ax1.set_ylabel("torque Nm")
        ax1.grid(True, alpha=0.3)
        ax1.legend(loc="upper left")
        ax2 = ax1.twinx()
        ax2.plot(res["target_pct"], res["force_N"], "^-", color="tab:green",
                 ms=4, label=f"traction F (eta=1)")
        ax2.plot(res["target_pct"], res["force_eta_N"], "v--",
                 color="tab:olive", ms=4, label=f"traction F (eta={args.eta})")
        ax2.set_ylabel("traction force N")
        ax2.legend(loc="lower right")
        fig.tight_layout()
        fig.savefig(os.path.join(args.outdir, "02_throttle_torque_map.png"), dpi=150)
        plt.close(fig)

    if steady:
        fig, axes = plt.subplots(len(steady), 2, figsize=(12, 3.0 * len(steady)),
                                 squeeze=False)
        for i, seg in enumerate(steady):
            ax = axes[i][0]
            ax.plot(seg["t"] - seg["t"].iloc[0], seg["torque"], lw=0.9)
            ax.axhline(seg["torque"].mean(), color="r", ls="--", lw=1.0,
                       label=f"mean {seg['torque'].mean():.2f} "
                             f"std {seg['torque'].std():.2f}")
            ax.set_title(f"thr {seg['target'].iloc[0]:g}% torque trace")
            ax.set_xlabel("t s")
            ax.set_ylabel("Nm")
            ax.legend(fontsize=8)
            ax.grid(True, alpha=0.3)
            ax = axes[i][1]
            ax.hist(seg["torque"].to_numpy(dtype=float), bins=30)
            ax.set_title(f"thr {seg['target'].iloc[0]:g}% histogram")
            ax.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(args.outdir, "03_steady_detail.png"), dpi=150)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 5))
    m = df["rpm"].notna() & df["v"].notna() & (df["v"].abs() > 0.3)
    if m.any():
        ax.scatter(df.loc[m, "v"], df.loc[m, "rpm"], s=4, alpha=0.35,
                   label="measured")
        vmax = float(df.loc[m, "v"].abs().max())
    else:
        vmax = 2.0
        ax.text(0.05, 0.9, "no rpm/v data", transform=ax.transAxes)
    xs = np.linspace(0, max(1.0, vmax), 50)
    k_th = args.ratio * 60.0 / (2 * np.pi * args.radius)
    ax.plot(xs, k_th * xs, "r--", label=f"theory rpm/v={k_th:.0f}")
    ax.set_xlabel("v m/s")
    ax.set_ylabel("motor rpm")
    ax.legend()
    ax.grid(True, alpha=0.3)
    ax.set_title(f"rpm-v sanity check (ratio={args.ratio}, r={args.radius})")
    fig.tight_layout()
    fig.savefig(os.path.join(args.outdir, "04_rpm_v_check.png"), dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------- selftest
def _synth_df():
    rng = np.random.default_rng(7)
    fs, ratio = 20.0, 12.793
    scale_true = 52.0
    segs = [(0, 20, 0.0, 1, True), (20, 60, 5.0, 2, False),
            (60, 68, 0.0, 2, True), (68, 108, 10.0, 2, False),
            (108, 116, 0.0, 2, True), (116, 156, 15.0, 2, False),
            (156, 159, 5.0, 2, False), (159, 170, 0.0, 2, True)]
    rows = []
    for t0s, t1s, u, gear, filler in segs:
        for t in np.arange(t0s, t1s, 1.0 / fs):
            if filler:
                v = 0.0
                tq = rng.normal(0, 0.5)
            else:
                v = min(u * 0.1, 0.1 * (t - t0s)) + 0.3 if u > 0 else 0.0
                axle = scale_true * u
                tq = axle / ratio + rng.normal(0, 1.0)
                if abs(u - 10.0) < 1e-6 and 80 <= t < 82:  # spike to reject
                    tq += 10.0
            rows.append(dict(
                t=t, throt_cmd=u, throt_act=u + rng.normal(0, 0.15),
                torque=tq, rpm=405.8 * v + rng.normal(0, 20),
                v=v + rng.normal(0, 0.01), acc=rng.normal(0, 0.03),
                k=0.0, brake=0.0, gear=gear))
    return pd.DataFrame(rows)


def _df_to_bag(df, bag_path):
    import autonomous_proto as ap
    from rclpy.serialization import serialize_message
    from rosbag2_py import (SequentialWriter, StorageOptions, ConverterOptions)
    from std_msgs.msg import UInt8MultiArray
    try:
        from rosbag2_py import TopicMetadata
    except ImportError:
        from rclpy.serialization import serialize_message  # noqa
        TopicMetadata = None
    shutil.rmtree(bag_path, ignore_errors=True)
    w = SequentialWriter()
    w.open(StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
           ConverterOptions("", ""))

    def meta(name):
        if TopicMetadata is not None:
            return TopicMetadata(name=name, type="std_msgs/msg/UInt8MultiArray",
                                 serialization_format="cdr")
        return {"name": name, "type": "std_msgs/msg/UInt8MultiArray",
                "serialization_format": "cdr"}

    w.create_topic(meta("/control"))
    w.create_topic(meta("/vehicle_state"))
    t_base = 1_700_000_000.0
    for r in df.itertuples(index=False):
        c = ap.Control(throttle=[float(r.throt_cmd)], brake=[float(r.brake)],
                       v=[float(r.v)], k=[float(r.k)], direction=[1])
        vs = ap.VehicleState(
            throttle=[float(r.throt_act)], v=[float(r.v)], acc=[float(r.acc)],
            k=[float(r.k)], brake=[float(r.brake)],
            gear=[ap.VehicleStateGear(mode=int(r.gear))],
            engine=[ap.VehicleStateEngine(rpm=float(r.rpm),
                                          torque=float(r.torque))])
        t_ns = int((t_base + r.t) * 1e9)
        w.write("/control", serialize_message(
            UInt8MultiArray(data=list(bytes(c)))), t_ns)
        w.write("/vehicle_state", serialize_message(
            UInt8MultiArray(data=list(bytes(vs)))), t_ns)
    return bag_path


def selftest(args):
    print("==== SELFTEST: synthetic data end-to-end ====")
    df = _synth_df()
    scale_true, ratio = 52.0, 12.793
    tmp = "/tmp/haima_calib_selftest"
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp)
    csv_path = os.path.join(tmp, "synth.csv")
    df.to_csv(csv_path, index=False)

    a1 = argparse.Namespace(**vars(args))
    a1.csv, a1.bag, a1.outdir = csv_path, [], os.path.join(tmp, "out_csv")
    ok = run(a1)
    csv_ok = bool(ok) and abs(ok["throttle_scale"] - scale_true) < 3.0

    bag_path = _df_to_bag(df, os.path.join(tmp, "synth_bag"))
    a2 = argparse.Namespace(**vars(args))
    a2.csv, a2.bag, a2.outdir = "", [bag_path], os.path.join(tmp, "out_bag")
    ok2 = run(a2)
    bag_ok = bool(ok2) and abs(ok2["throttle_scale"] - scale_true) < 3.0

    print(f"selftest csv: scale={ok['throttle_scale']:.2f} (true {scale_true}) "
          f"-> {'PASS' if csv_ok else 'FAIL'}")
    print(f"selftest bag: scale={ok2['throttle_scale']:.2f} (true {scale_true}) "
          f"-> {'PASS' if bag_ok else 'FAIL'}")
    print(f"artifacts under {tmp}")
    if csv_ok and bag_ok:
        print("SELFTEST PASS")
        return 0
    print("SELFTEST FAIL")
    return 1


# -------------------------------------------------------------------- main
def run(args):
    if args.bag:
        df = load_bags(args.bag, args.ctrl_topic, args.vs_topic)
    else:
        df = normalize_columns(pd.read_csv(args.csv))
    if args.acc_source == "dvdt":
        df = add_dvdt(df, win_s=args.dvdt_win_s)
    dt = np.median(np.diff(df["t"].to_numpy())) if len(df) > 10 else float("nan")
    print(f"[INFO] loaded {len(df)} rows, median dt={dt * 1000:.1f}ms, "
          f"torque notna={df['torque'].notna().sum()}, "
          f"throt_cmd notna={df['throt_cmd'].notna().sum()}")
    os.makedirs(args.outdir, exist_ok=True)
    res, steady, per_run, per_run_segs = analyze(df, args)
    sug = suggest_params(res, args)
    if res is not None:
        res.to_csv(os.path.join(args.outdir, "steady_segments.csv"), index=False)
        if per_run is not None:
            per_run.to_csv(os.path.join(args.outdir, "per_run_segments.csv"),
                           index=False)
            with pd.option_context("display.width", 200):
                print(per_run.round(3).to_string(index=False))
        with pd.option_context("display.width", 200):
            print(res.round(3).to_string(index=False))
        print("\n---- suggested yaml (edit control_config yourself) ----")
        print(f"throttle_scale: {sug['throttle_scale']:.1f}   "
              f"(through-origin fit on axle torque, n={sug['fit_n']}, "
              f"R2={sug['fit_r2']:.4f})")
        print(f"torque_init:    {sug['torque_init']:.0f}   "
              f"(= {sug['torque_init_from_pct']:g}% axle torque x 0.7, "
              f"first guess, refine with creep test)")
        print(f"torque_limit:   {sug['torque_limit_conservative']:.0f}   "
              f"(conservative 1.2x max measured axle torque; "
              f"motor rated x ratio is the real ceiling)")
        print("keep unchanged: v_p_gain, throttle_limit, brake_scale "
              "(not calibratable from constant-throttle data)")
        if (res["acc_absmax"] > args.max_acc).any():
            print("[NOTE] some segments saw |acc| above threshold before "
                  "trimming; check acc_mean column - still-accelerating data "
                  "biases torque low")
    else:
        print("[ERR] no steady segments found at all")
    make_plots(df, steady, res, sug, args, per_run, per_run_segs)
    print(f"outputs in {args.outdir}: steady_segments.csv per_run_segments.csv "
          f"01_timeseries.png 02_throttle_torque_map.png "
          f"03_steady_detail.png 04_rpm_v_check.png")
    return sug


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", nargs="*", default=[])
    ap.add_argument("--csv", default="")
    ap.add_argument("--targets", nargs="+", type=float, default=[5.0, 10.0, 15.0])
    ap.add_argument("--ctrl-topic", default="/control")
    ap.add_argument("--vs-topic", default="/vehicle_state")
    ap.add_argument("--cmd-tol", type=float, default=0.6)
    ap.add_argument("--act-tol", type=float, default=0.8)
    ap.add_argument("--max-acc", type=float, default=0.4)
    ap.add_argument("--max-k", type=float, default=0.02)
    ap.add_argument("--max-tq-std", type=float, default=2.5)
    ap.add_argument("--window-s", type=float, default=3.0)
    ap.add_argument("--min-len-s", type=float, default=4.0)
    ap.add_argument("--max-gap-s", type=float, default=0.5)
    ap.add_argument("--max-hole", type=int, default=20)
    ap.add_argument("--ratio", type=float, default=12.793,
                    help="final drive ratio (motor -> axle)")
    ap.add_argument("--radius", type=float, default=0.301,
                    help="wheel rolling radius m")
    ap.add_argument("--eta", type=float, default=0.93,
                    help="driveline efficiency, reference plots only")
    ap.add_argument("--acc-source", default="dvdt",
                    choices=["dvdt", "can"],
                    help="dvdt: differentiate v (default; CAN acc has offset "
                         "on this vehicle). can: use raw CAN acc field")
    ap.add_argument("--dvdt-win-s", type=float, default=1.0,
                    help="smoothing window for dv/dt accel estimate")
    ap.add_argument("--outdir", default="tools/output",
                    help="output dir for csv + png (default: tools/output, "
                         "relative to repo root)")
    ap.add_argument("--selftest", action="store_true",
                    help="run end-to-end synthetic data check, no real data needed")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest(args))
    if not args.bag and not args.csv:
        ap.print_help()
        sys.exit(2)
    run(args)


if __name__ == "__main__":
    main()
