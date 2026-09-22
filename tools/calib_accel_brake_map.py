#!/usr/bin/env python3
"""Pedal -> acceleration map builder for HAIMA_W10 (autoware accel/brake map).

Pipeline
  rosbag2 (/control + /vehicle_state proto in UInt8MultiArray) or CSV ->
  constant-command segment extraction (accel / brake / coast) ->
  per (pedal, speed-bin) acceleration stats -> monotonic table fill ->
  autoware accel_map.csv + brake_map.csv + plots.

Table convention (same as autoware_raw_vehicle_cmd_converter data/from_force):
  row index : pedal command 0..100
  column    : vehicle speed m/s
  cell      : measured steady acceleration m/s^2
  accel_map row 0 = coast drag, cells strictly increasing down each column
  brake_map row 0 = coast drag, cells strictly decreasing down each column
  (strict monotonicity is enforced because CSVLoader::validateMap rejects ties)

Usage
  python3 tools/calib_accel_brake_map.py --bag ~/bags/thr_sweep ~/bags/brk_sweep
  python3 tools/calib_accel_brake_map.py --csv data.csv
  python3 tools/calib_accel_brake_map.py --selftest
"""
import argparse
import os
import shutil
import sys

import numpy as np
import pandas as pd

GEAR_DRIVE_OK = {2, 0}

COLUMN_ALIASES = {
    "t": ["t", "time", "stamp", "timestamp", "sec"],
    "throt_cmd": ["throt_cmd", "throttle_cmd", "cmd", "throttle_command"],
    "brake_cmd": ["brake_cmd", "brk_cmd", "brake_command"],
    "throt_act": ["throt_act", "throttle_act", "act", "throttle"],
    "brake_act": ["brake_act", "brk_act", "brake"],
    "v": ["v", "speed", "vel", "vehicle_speed"],
    "acc": ["acc", "accel", "acceleration", "long_acc"],
    "k": ["k", "curv", "curvature"],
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
            ctrl_rows.append((t, _first(c.throttle), _first(c.brake)))
            n["ctrl"] += 1
        else:
            try:
                vs = _parse_msg(ap.VehicleState, raw)
            except Exception:
                n_skip += 1
                continue
            gear = np.nan
            if vs.gear:
                try:
                    gear = int(vs.gear[0].mode)
                except (TypeError, ValueError):
                    gear = np.nan
            vs_rows.append((t, _first(vs.throttle), _first(vs.brake), _first(vs.v),
                            _first(vs.acc), _first(vs.k), gear))
            n["vs"] += 1
    print(f"[INFO] {bag_path}: ctrl={n['ctrl']} vs={n['vs']} skipped={n_skip}")
    if n["vs"] == 0:
        missing = [t for t, k in want.items() if n[k] == 0]
        print(f"[WARN] {bag_path}: no /control//vehicle_state data; "
              f"topics seen: {sorted(all_topics)}; missing: {missing}")
        return None
    vs = pd.DataFrame(vs_rows, columns=["t", "throt_act", "brake_act", "v",
                                        "acc", "k", "gear"])
    if ctrl_rows:
        ctrl = pd.DataFrame(ctrl_rows, columns=["t", "throt_cmd", "brake_cmd"])
        vs = pd.merge_asof(vs.sort_values("t"), ctrl.sort_values("t"), on="t",
                           direction="backward", tolerance=1.0)
    else:
        print("[WARN] no /control msgs, pedal cmd=NaN")
        vs["throt_cmd"] = np.nan
        vs["brake_cmd"] = np.nan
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
    return df


def quantize(values, step):
    values = np.asarray(values, dtype=float)
    return np.floor(values / step + 0.5) * step


# ------------------------------------------------------- segment extraction
def extract_segments(df, args):
    t = df["t"].to_numpy(dtype=float)
    run = df["run"].to_numpy() if "run" in df.columns else np.zeros(len(df), dtype=int)
    tc = df["throt_cmd"].fillna(0.0).to_numpy(dtype=float)
    bc = df["brake_cmd"].fillna(0.0).to_numpy(dtype=float)

    kind = np.full(len(df), "none", dtype=object)
    pedal = np.zeros(len(df))
    m_coast = (tc <= args.coast_max) & (bc <= args.coast_max)
    m_acc = (tc >= args.pedal_min) & (bc <= args.coast_max)
    m_brk = (bc >= args.pedal_min) & (tc <= args.coast_max)
    kind[m_coast] = "coast"
    kind[m_acc] = "accel"
    pedal[m_acc] = tc[m_acc]
    kind[m_brk] = "brake"
    pedal[m_brk] = bc[m_brk]

    q = quantize(pedal, args.seg_quant)
    q[kind == "coast"] = 0.0
    new = np.ones(len(df), dtype=bool)
    new[1:] = (run[1:] != run[:-1]) | (kind[1:] != kind[:-1]) | (q[1:] != q[:-1])
    seg_id = np.cumsum(new) - 1

    segments = []
    for sid in np.unique(seg_id):
        idx = np.where(seg_id == sid)[0]
        k = kind[idx[0]]
        if k == "none":
            continue
        dur = t[idx[-1]] - t[idx[0]]
        if dur < args.min_len_s:
            continue
        p = float(np.median(pedal[idx]))
        if float(np.std(pedal[idx])) > args.cmd_tol:
            continue
        trim = min(args.trim_s, max(0.0, (dur - args.min_len_s) / 2.0))
        t0, t1 = t[idx[0]] + trim, t[idx[-1]] - trim
        keep = idx[(t[idx] >= t0) & (t[idx] <= t1)]
        if len(keep) < 3 or (t[keep[-1]] - t[keep[0]]) < args.min_len_s * 0.5:
            continue
        segments.append(dict(
            kind=k, pedal=float(quantize(p, args.pedal_step)),
            idx=keep, run=int(run[keep[0]]),
            t0=float(t[keep[0]]), t1=float(t[keep[-1]])))
    return segments


def analyze(df, args):
    acc_col = "acc_dvdt" if args.acc_source == "dvdt" else "acc"
    if acc_col not in df.columns:
        acc_col = "acc"
    segs = extract_segments(df, args)
    frames = []
    for s in segs:
        sub = df.iloc[s["idx"]]
        a = sub[acc_col].to_numpy(dtype=float)
        v = sub["v"].to_numpy(dtype=float)
        k = sub["k"].to_numpy(dtype=float) if "k" in sub.columns else np.zeros(len(sub))
        gear = sub["gear"].to_numpy(dtype=float) if "gear" in sub.columns else np.full(len(sub), np.nan)
        m = np.isfinite(a) & np.isfinite(v)
        m &= np.nan_to_num(np.abs(k), nan=0.0) <= args.max_k
        m &= np.isnan(gear) | np.isin(gear, list(GEAR_DRIVE_OK))
        m &= ~((np.abs(v) < args.stationary_v) & (np.abs(a) < args.stationary_a))
        if m.sum() == 0:
            continue
        frames.append(pd.DataFrame(dict(
            kind=s["kind"], pedal=s["pedal"], run=s["run"],
            v=v[m], a=a[m], t=sub["t"].to_numpy(dtype=float)[m])))
    pts = pd.concat(frames, ignore_index=True) if frames else pd.DataFrame(
        columns=["kind", "pedal", "run", "v", "a", "t"])
    return pts, segs


def aggregate(pts, args):
    if len(pts) == 0:
        return pd.DataFrame()
    p = pts.copy()
    p["v_bin"] = np.floor((p["v"] - args.vel_min) / args.vel_step + 1e-6).astype(int)
    p = p[p["v_bin"] >= 0]
    g = p.groupby(["kind", "pedal", "v_bin"])["a"]
    agg = g.agg(["median", "mean", "std", "count"]).reset_index()
    agg["value"] = agg["median"] if args.agg == "median" else agg["mean"]
    return agg


# --------------------------------------------------------------- map build
def build_table(agg, kind, coast, args):
    sub = agg[agg["kind"] == kind] if len(agg) else pd.DataFrame()
    observed = sorted(sub["pedal"].unique()) if len(sub) else []
    if not observed:
        return None
    max_pedal = max(observed)
    pedals = [float(x) for x in np.arange(0.0, max_pedal + args.pedal_step * 0.5,
                                          args.pedal_step)]
    ncol = int(round((args.vel_max - args.vel_min) / args.vel_step)) + 1
    vels = [args.vel_min + i * args.vel_step for i in range(ncol)]
    values = np.full((len(pedals), ncol), np.nan)
    measured = np.zeros((len(pedals), ncol), dtype=bool)
    row_of = {float(p): i for i, p in enumerate(pedals)}

    for _, r in sub.iterrows():
        row = row_of.get(float(r["pedal"]))
        j = int(r["v_bin"])
        if row is None or not (0 <= j < ncol) or r["count"] < args.min_count:
            continue
        values[row, j] = r["value"]
        measured[row, j] = True

    def row_interp(row, extrapolate):
        m = ~np.isnan(row)
        if m.sum() == 0:
            return row
        out = row.copy()
        if m.sum() == 1:
            if extrapolate:
                out[:] = row[m][0]
            return out
        idx = np.where(m)[0]
        lo, hi = idx[0], idx[-1]
        out[lo:hi + 1] = np.interp(np.asarray(vels)[lo:hi + 1],
                                   np.asarray(vels)[m], row[m])
        if extrapolate:
            out[:lo] = row[idx[0]]
            out[hi + 1:] = row[idx[-1]]
        return out

    i0 = row_of.get(0.0)
    if i0 is not None:
        cm = np.full(ncol, np.nan)
        if len(coast):
            j = coast["v_bin"].to_numpy(dtype=int)
            m = (j >= 0) & (j < ncol) & coast["value"].notna().to_numpy()
            if m.any():
                cm[j[m]] = coast["value"].to_numpy()[m]
        if not np.isnan(cm).all():
            cm = row_interp(cm, extrapolate=True)
            values[i0] = cm
        else:
            print(f"[WARN] {kind}: no coast samples, row 0 interpolated from neighbors")

    for i in range(len(pedals)):
        if i == i0 and not np.isnan(values[i]).any():
            continue
        values[i] = row_interp(values[i], extrapolate=False)

    for j in range(ncol):
        col = values[:, j]
        m = ~np.isnan(col)
        if m.sum() == 0:
            continue
        nan = ~m
        if nan.any():
            vals = np.interp(pedals, np.asarray(pedals)[m], col[m])
            values[nan, j] = vals[nan]

    if np.isnan(values).any():
        n = int(np.isnan(values).sum())
        print(f"[WARN] {kind}: {n} cells had no source, filled with column mean")
        means = np.nanmean(values, axis=0)
        for j in range(ncol):
            nan = np.isnan(values[:, j])
            if nan.any():
                values[nan, j] = means[j] if not np.isnan(means[j]) else 0.0
    return dict(pedals=pedals, vels=vels, values=values, measured=measured)


def enforce_monotonic(table, increasing, eps=1e-4):
    v = table["values"].copy()
    n = v.shape[0]
    for j in range(v.shape[1]):
        col = v[:, j]
        m = ~np.isnan(col)
        if m.sum() == 0:
            continue
        lo = np.interp(np.arange(n), np.where(m)[0], col[m])
        if increasing:
            lo = np.maximum.accumulate(lo) + eps * np.arange(n)
        else:
            lo = np.minimum.accumulate(lo) - eps * np.arange(n)
        v[:, j] = lo
    table["values"] = v
    return table


def lookup_table(table, pedal, vel):
    pedals = np.asarray(table["pedals"], dtype=float)
    vels = np.asarray(table["vels"], dtype=float)
    values = table["values"]
    row = np.array([np.interp(vel, vels, values[i]) for i in range(len(pedals))])
    return float(np.interp(pedal, pedals, row))


def write_map_csv(path, name, table):
    pedals, vels, values = table["pedals"], table["vels"], table["values"]
    with open(path, "w") as f:
        f.write(name + "," + ",".join(f"{v:.2f}" for v in vels) + "\n")
        for i, p in enumerate(pedals):
            f.write(f"{p:g}," + ",".join(f"{x:.6f}" for x in values[i]) + "\n")


# ------------------------------------------------------------------- plots
def make_plots(agg, accel, brake, args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    for kind, table, fname, title in (
            ("accel", accel, "01_accel_fit.png", "throttle sweep"),
            ("brake", brake, "02_brake_fit.png", "brake sweep")):
        if table is None or len(agg) == 0:
            continue
        sub = agg[agg["kind"] == kind]
        if len(sub) == 0:
            continue
        fig, ax = plt.subplots(figsize=(9, 6))
        for p in sorted(sub["pedal"].unique()):
            s = sub[sub["pedal"] == p]
            ax.scatter(s["v_bin"] * args.vel_step + args.vel_min, s["median"],
                       s=18, label=f"{p:g}%")
        for i, p in enumerate(table["pedals"]):
            ax.plot(table["vels"], table["values"][i], lw=1.0, alpha=0.6)
        ax.set_xlabel("v m/s")
        ax.set_ylabel("acc m/s^2")
        ax.set_title(f"{title}: measured points + filled table")
        ax.grid(True, alpha=0.3)
        if sub["pedal"].nunique() <= 25:
            ax.legend(ncol=2, fontsize=7, loc="lower left")
        fig.tight_layout()
        fig.savefig(os.path.join(args.outdir, fname), dpi=150)
        plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(11, 8))
    for ax, table, name in ((axes[0], accel, "accel_map"), (axes[1], brake, "brake_map")):
        if table is None:
            continue
        im = ax.imshow(table["values"], aspect="auto", origin="lower",
                       extent=[table["vels"][0], table["vels"][-1],
                               table["pedals"][0], table["pedals"][-1]],
                       cmap="viridis")
        ax.set_xlabel("v m/s")
        ax.set_ylabel("pedal %")
        ax.set_title(name)
        fig.colorbar(im, ax=ax)
    fig.tight_layout()
    fig.savefig(os.path.join(args.outdir, "03_map_heatmap.png"), dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(11, 8))
    for ax, table, name in ((axes[0], accel, "accel"), (axes[1], brake, "brake")):
        if table is None:
            continue
        im = ax.imshow(table["measured"].astype(float), aspect="auto", origin="lower",
                       extent=[table["vels"][0], table["vels"][-1],
                               table["pedals"][0], table["pedals"][-1]],
                       cmap="Greys", vmin=0, vmax=1)
        ax.set_xlabel("v m/s")
        ax.set_ylabel("pedal %")
        ax.set_title(f"{name} coverage (black = measured)")
        fig.colorbar(im, ax=ax)
    fig.tight_layout()
    fig.savefig(os.path.join(args.outdir, "04_coverage.png"), dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------- selftest
def _accel_model(thr, v):
    return 3.5 * thr / 100.0 - 0.02 * v * v - 0.12


def _brake_model(brk, v):
    drag = 0.12 + 0.02 * v * v
    return -drag - 0.90 * brk / 100.0 * (1.0 + 0.10 * v)


def _synth_df():
    rng = np.random.default_rng(11)
    fs = 20.0
    dt = 1.0 / fs
    tau = 0.08
    rows = []
    state = {"t": 0.0, "v": 0.0, "a": 0.0}

    def segment(kind, value, dur):
        n = int(dur * fs)
        for _ in range(n):
            if kind == "accel":
                target = _accel_model(value, state["v"])
            elif kind == "brake":
                target = _brake_model(value, state["v"])
            else:
                target = _accel_model(0.0, state["v"])
            state["a"] += (target - state["a"]) * dt / tau
            state["v"] = max(0.0, state["v"] + state["a"] * dt)
            tc = value if kind in ("accel", "coast") else 0.0
            bc = value if kind == "brake" else 0.0
            rows.append(dict(
                t=state["t"], throt_cmd=tc, brake_cmd=bc,
                throt_act=tc + rng.normal(0, 0.2),
                brake_act=bc + rng.normal(0, 0.2),
                v=state["v"] + rng.normal(0, 0.01),
                acc=state["a"] + 0.03 + rng.normal(0, 0.03),
                k=0.0, gear=2))
            state["t"] += dt

    segment("coast", 0.0, 1.0)
    for thr in range(0, 101, 5):
        segment("accel", float(thr), 3.0)
        segment("brake", 100.0, 8.0)
    for brk in range(0, 101, 5):
        segment("accel", 80.0, 5.0)
        segment("brake", float(brk), 8.0)
    segment("accel", 80.0, 5.0)
    segment("coast", 0.0, 15.0)
    return pd.DataFrame(rows)


def _df_to_bag(df, bag_path):
    import autonomous_proto as ap
    from rclpy.serialization import serialize_message
    from rosbag2_py import (SequentialWriter, StorageOptions, ConverterOptions)
    from std_msgs.msg import UInt8MultiArray
    try:
        from rosbag2_py import TopicMetadata
    except ImportError:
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
        c = ap.Control(throttle=[float(r.throt_cmd)], brake=[float(r.brake_cmd)],
                       v=[float(r.v)], k=[float(r.k)], direction=[1])
        vs = ap.VehicleState(
            throttle=[float(r.throt_act)], brake=[float(r.brake_act)],
            v=[float(r.v)], acc=[float(r.acc)], k=[float(r.k)],
            gear=[ap.VehicleStateGear(mode=int(r.gear))])
        t_ns = int((t_base + r.t) * 1e9)
        w.write("/control", serialize_message(
            UInt8MultiArray(data=list(bytes(c)))), t_ns)
        w.write("/vehicle_state", serialize_message(
            UInt8MultiArray(data=list(bytes(vs)))), t_ns)
    return bag_path


def selftest(args):
    print("==== SELFTEST: synthetic accel/brake map end-to-end ====")
    df = _synth_df()
    tmp = "/tmp/haima_accel_brake_selftest"
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp)
    csv_path = os.path.join(tmp, "synth.csv")
    df.to_csv(csv_path, index=False)

    a1 = argparse.Namespace(**vars(args))
    a1.csv, a1.bag, a1.outdir = csv_path, [], os.path.join(tmp, "out_csv")
    r1 = run(a1)

    bag_path = _df_to_bag(df, os.path.join(tmp, "synth_bag"))
    a2 = argparse.Namespace(**vars(args))
    a2.csv, a2.bag, a2.outdir = "", [bag_path], os.path.join(tmp, "out_bag")
    r2 = run(a2)

    truth_a = _accel_model(50.0, 4.0)
    truth_b = _brake_model(50.0, 4.0)

    def check(res):
        if res is None or res.get("accel") is None or res.get("brake") is None:
            return None
        ea = lookup_table(res["accel"], 50.0, 4.0)
        eb = lookup_table(res["brake"], 50.0, 4.0)
        da = np.diff(res["accel"]["values"], axis=0)
        db = np.diff(res["brake"]["values"], axis=0)
        mono = bool((da > 0).all() and (db < 0).all())
        return ea, eb, mono

    c1, c2 = check(r1), check(r2)
    ok = True
    for name, c in (("csv", c1), ("bag", c2)):
        if c is None:
            print(f"selftest {name}: FAIL (no table)")
            ok = False
            continue
        ea, eb, mono = c
        good = abs(ea - truth_a) < 0.15 and abs(eb - truth_b) < 0.15 and mono
        ok &= good
        print(f"selftest {name}: accel(50%,4m/s)={ea:.3f} (true {truth_a:.3f}), "
              f"brake(50%,4m/s)={eb:.3f} (true {truth_b:.3f}), monotonic={mono} "
              f"-> {'PASS' if good else 'FAIL'}")
    print(f"artifacts under {tmp}")
    print("SELFTEST " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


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
          f"throt_cmd notna={df['throt_cmd'].notna().sum()}, "
          f"brake_cmd notna={df['brake_cmd'].notna().sum()}")
    os.makedirs(args.outdir, exist_ok=True)
    pts, segs = analyze(df, args)
    for kind in ("accel", "brake", "coast"):
        sel = [s for s in segs if s["kind"] == kind]
        pedals = sorted({s["pedal"] for s in sel})
        print(f"[INFO] {kind} segments={len(sel)} "
              f"pedal coverage={[f'{p:g}' for p in pedals]}")
    if len(pts) == 0:
        raise SystemExit("[ERR] no usable segments found")
    agg = aggregate(pts, args)
    agg.to_csv(os.path.join(args.outdir, "raw_points.csv"), index=False)

    coast = agg[agg["kind"] == "coast"] if len(agg) else pd.DataFrame()
    accel = build_table(agg, "accel", coast, args)
    brake = build_table(agg, "brake", coast, args)
    if accel is None and brake is None:
        raise SystemExit("[ERR] neither throttle nor brake data found")

    for name, table, inc in (("accel", accel, True), ("brake", brake, False)):
        if table is None:
            print(f"[WARN] {name}: no data, map not written")
            continue
        if args.enforce_monotonic:
            enforce_monotonic(table, increasing=inc,
                              eps=args.monotonic_eps)
        miss = int((~table["measured"]).sum())
        total = table["measured"].size
        print(f"[INFO] {name}_map: {len(table['pedals'])} rows x "
              f"{len(table['vels'])} cols, measured={total - miss}/{total}")
        if table["pedals"][-1] < 100.0:
            print(f"[WARN] {name}_map only covers pedal 0..{table['pedals'][-1]:g}%; "
                  f"extend the sweep if higher values are needed")

    if accel is not None:
        write_map_csv(os.path.join(args.outdir, "accel_map.csv"), args.vehicle_name, accel)
    if brake is not None:
        write_map_csv(os.path.join(args.outdir, "brake_map.csv"), args.vehicle_name, brake)
    make_plots(agg, accel, brake, args)
    print(f"outputs in {args.outdir}: accel_map.csv brake_map.csv raw_points.csv "
          f"01_accel_fit.png 02_brake_fit.png 03_map_heatmap.png 04_coverage.png")
    if accel is not None:
        for v in (0.0, 4.0, 8.0):
            print(f"  accel_map @ v={v:g}m/s: " + " ".join(
                f"{p:g}%={lookup_table(accel, p, v):+.3f}" for p in
                (0, 20, 50, 100) if p <= accel["pedals"][-1]))
    if brake is not None:
        for v in (0.0, 4.0, 8.0):
            print(f"  brake_map @ v={v:g}m/s: " + " ".join(
                f"{p:g}%={lookup_table(brake, p, v):+.3f}" for p in
                (0, 20, 50, 100) if p <= brake["pedals"][-1]))
    return {"accel": accel, "brake": brake, "outdir": args.outdir}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", nargs="*", default=[])
    ap.add_argument("--csv", default="")
    ap.add_argument("--ctrl-topic", default="/control")
    ap.add_argument("--vs-topic", default="/vehicle_state")
    ap.add_argument("--acc-source", default="dvdt", choices=["dvdt", "can"],
                    help="dvdt: differentiate v (default; CAN acc has offset). "
                         "can: use raw CAN acc field")
    ap.add_argument("--dvdt-win-s", type=float, default=1.0,
                    help="smoothing window for dv/dt accel estimate")
    ap.add_argument("--pedal-step", type=float, default=5.0,
                    help="pedal row grid step %%")
    ap.add_argument("--seg-quant", type=float, default=0.5,
                    help="command quantization for segment splitting")
    ap.add_argument("--pedal-min", type=float, default=3.0,
                    help="min command considered an active pedal press")
    ap.add_argument("--coast-max", type=float, default=0.5,
                    help="both pedals below this = coast")
    ap.add_argument("--cmd-tol", type=float, default=1.0,
                    help="max std of command inside one segment")
    ap.add_argument("--trim-s", type=float, default=1.0,
                    help="seconds trimmed at both segment edges (dynamic lag)")
    ap.add_argument("--min-len-s", type=float, default=2.0)
    ap.add_argument("--vel-min", type=float, default=0.0)
    ap.add_argument("--vel-max", type=float, default=8.5)
    ap.add_argument("--vel-step", type=float, default=1.0)
    ap.add_argument("--max-k", type=float, default=0.05,
                    help="max |curvature| for accepted samples (straight line)")
    ap.add_argument("--stationary-v", type=float, default=0.3,
                    help="below this speed samples are ignored when also still")
    ap.add_argument("--stationary-a", type=float, default=0.05)
    ap.add_argument("--agg", default="median", choices=["median", "mean"])
    ap.add_argument("--min-count", type=int, default=2,
                    help="min samples in one (pedal, speed-bin) cell to trust it")
    ap.add_argument("--enforce-monotonic", action="store_true", default=True)
    ap.add_argument("--monotonic-eps", type=float, default=1e-4)
    ap.add_argument("--vehicle-name", default="haima_w10")
    ap.add_argument("--outdir", default="tools/output_accel_brake")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest(args))
    if not args.bag and not args.csv:
        ap.print_help()
        sys.exit(2)
    run(args)


if __name__ == "__main__":
    main()
