#!/usr/bin/env python3
"""Automatic brake sweep runner for HAIMA_W10 brake-map calibration.

For each brake value: accelerate with a fixed throttle up to --init-speed,
then switch to (throttle=0, brake=N) and hold until the vehicle stops.
Optionally record every run into a CSV and print per-run deceleration stats.

The node publishes the same /control (autonomous_proto.Control in
std_msgs/UInt8MultiArray) that fake_pub sends and reads speed/gear from
/vehicle_state, so it can run from the operator PC while haima runs on the
domain controller (DDS must see both topics).

Safety: nothing is published unless --arm is given. --plan-only just prints
the estimated distance budget from the accel/brake map CSVs.

Usage
  python3 tools/brake_sweep_runner.py --plan-only
  python3 tools/brake_sweep_runner.py                       # monitor only
  python3 tools/brake_sweep_runner.py --arm --brakes 5 10 15 20
  python3 tools/brake_sweep_runner.py --arm --init-speed 5 --accel-throttle 35
"""
import argparse
import csv
import os
import sys
import time

_PROTO_PATHS = [
    "/home/wan/autonomous/communication/s120/communication_utilities/"
    "communication_utilities_base/autonomous_proto/python_lib/src",
    "/home/nvidia/communication/s120/communication_utilities/"
    "communication_utilities_base/autonomous_proto/python_lib/src",
]

MAP_DIR = ("/home/wan/autonomous/autoware_raw_vehicle_cmd_converter/data/from_force")


def load_proto():
    try:
        import autonomous_proto as ap
        return ap
    except ImportError:
        for p in _PROTO_PATHS:
            if os.path.isdir(p) and p not in sys.path:
                sys.path.insert(0, p)
        try:
            import autonomous_proto as ap
            return ap
        except ImportError as e:
            raise SystemExit(
                f"[ERR] cannot import autonomous_proto ({e}).\n"
                f"Run this on the operator PC (betterproto installed) or run "
                f"pip3 install betterproto")


def load_pedal_map(path):
    import numpy as np
    with open(path) as f:
        rows = list(csv.reader(f))
    vels = np.array([float(x) for x in rows[0][1:]])
    pedals = np.array([float(r[0]) for r in rows[1:]])
    values = np.array([[float(x) for x in r[1:]] for r in rows[1:]])
    return pedals, vels, values


def row_for_pedal(pedals, values, pedal):
    return values[int(np.argmin(np.abs(pedals - pedal)))]


def distance_between(vels, row, v0, v1, step=0.05):
    """Integrate d = int v / a(v) dv from v0 to v1; None if it cannot reach v1."""
    import numpy as np
    if v1 < v0:
        vs = np.arange(v0, v1, -step)
    else:
        vs = np.arange(v0, v1, step)
    if len(vs) < 2:
        return 0.0
    a = np.interp(vs, vels, row)
    d = 0.0
    for i in range(len(vs) - 1):
        v_mid = 0.5 * (vs[i] + vs[i + 1])
        a_mid = 0.5 * (a[i] + a[i + 1])
        if v1 < v0 and a_mid >= -1e-6:
            return None
        if v1 > v0 and a_mid <= 1e-6:
            return None
        d += v_mid * step / abs(a_mid)
    return d


def plan(args):
    import numpy as np
    accel_path = os.path.join(args.map_dir, "accel_map.csv")
    brake_path = os.path.join(args.map_dir, "brake_map.csv")
    aped, avels, aval = load_pedal_map(accel_path)
    bped, bvels, bval = load_pedal_map(brake_path)

    arow = row_for_pedal(aped, aval, args.accel_throttle)
    d_acc = distance_between(avels, arow, 0.0, args.init_speed)
    print(f"map dir: {args.map_dir}")
    print(f"speed profile: 0 -> {args.init_speed:.2f} m/s "
          f"({args.init_speed * 3.6:.1f} km/h) -> 0")
    if d_acc is None:
        a0 = np.interp(0.0, avels, arow)
        print(f"[ERR] accel_map says {args.accel_throttle:g}% throttle cannot "
              f"reach {args.init_speed:.2f} m/s (a@0={a0:+.2f}). "
              f"Use a bigger --accel-throttle on this map.")
        return
    print(f"accel distance estimate: {d_acc:.1f} m "
          f"({args.accel_throttle:g}% throttle, table-based)")
    print()
    print(f"{'brake%':>7} {'decel@init':>11} {'brake dist':>11} "
          f"{'total m':>8} {'required m (x1.5+20)':>21}")
    worst = 0.0
    for b in args.brakes:
        brow = row_for_pedal(bped, bval, b)
        a_init = float(np.interp(args.init_speed, bvels, brow))
        d_brk = distance_between(bvels, brow, args.init_speed, 0.0)
        if d_brk is None:
            print(f"{b:7g} {a_init:+11.3f} {'cannot stop':>11} "
                  f"{'':>8} {'--':>21}")
            continue
        total = d_acc + d_brk
        worst = max(worst, total)
        print(f"{b:7g} {a_init:+11.3f} {d_brk:11.1f} {total:8.1f} "
              f"{total * 1.5 + 20:21.1f}")
    print()
    refs = "  ".join(f"a={a:g}->{args.init_speed ** 2 / (2 * a):.0f}m"
                     for a in (0.5, 1.0, 1.5, 2.0, 3.0))
    print(f"reference brake distance from {args.init_speed:.2f} m/s: {refs}")
    print("[NOTE] from_force is an untested model map; weak-brake rows may be "
          "far off.")
    print("       First run weak brakes at a low --init-speed (e.g. 4 m/s) on "
          "the real vehicle.")
    print(f"[SUGGEST] if the weakest brake tested decelerates at >= 0.8 m/s^2, "
          f"a {d_acc + args.init_speed ** 2 / 1.6 + 20:.0f} m straight lane is "
          f"enough for {args.init_speed:.2f} m/s runs")


class Runner:
    def __init__(self, args, ap):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import UInt8MultiArray

        self.args = args
        self.ap = ap
        self.rclpy = rclpy
        rclpy.init()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node = Node("brake_sweep_runner")
        self.pub = self.node.create_publisher(UInt8MultiArray, "/control", qos)
        self.sub = self.node.create_subscription(
            UInt8MultiArray, "/vehicle_state", self.on_vs, qos)
        self.other_pubs = 0
        try:
            self.other_pubs = max(0, self.node.count_publishers("/control") - 1)
        except Exception:
            pass
        self.log_f = None

        self.v = None
        self.gear = None
        self.mode = None
        self.vs_stamp = 0.0
        self.count = 0
        self.log_rows = []
        self.summary = []
        self.aborted = False
        self._abort_notified = False
        self.active = args.arm
        self.round_queue = [b for b in args.brakes for _ in range(args.rounds)]
        self.round_idx = 0
        self.cur_brake = None
        self.state = "WAIT"
        self.state_since = time.monotonic()
        self.stop_since = None
        self.run_start = None
        self.v_start = None
        self.dist = 0.0
        self.prev_v = None
        self.prev_t = None
        self.log_path = None

        names = ",".join(str(b) for b in self.round_queue)
        print(f"[PLAN] rounds={len(self.round_queue)} brakes=[{names}] "
              f"accel_throttle={args.accel_throttle:g}% "
              f"init_speed={args.init_speed:.2f}m/s")
        print(f"[MODE] {'ARMED (will publish /control)' if args.arm else 'monitor only (no publish)'}")
        if not args.arm:
            print("[HINT] add --arm to actually drive the vehicle")

    # ------------------------------------------------------------- callbacks
    def on_vs(self, msg):
        try:
            vs = self.ap.VehicleState().parse(bytes(msg.data))
        except Exception:
            return
        self.v = float(vs.v[0]) if vs.v else None
        if vs.gear:
            self.gear = int(vs.gear[0].mode)
        try:
            self.mode = int(vs.mode.vehicle)
        except Exception:
            self.mode = None
        self.vs_stamp = time.monotonic()

    def publish(self, thr, brk):
        ap = self.ap
        c = ap.Control()
        c.mode = ap.ControlModeValue.autonomous
        c.direction = [ap.ControlDirectionValue.forward]
        c.k = [0.0]
        c.v = [0.0]
        c.acc = [0.0]
        c.throttle = [float(thr)]
        c.brake = [float(brk)]
        info = ap.MessageInfo()
        info.module_name = ap.MessageInfoModuleNameValue.undefined
        info.topic_name = ap.MessageInfoTopicNameValue.control
        self.count += 1
        info.count = self.count
        info.timestamp = time.time_ns()
        c.header = ap.Header(info=info)
        c.priority = ap.ControlPriority(
            mode=2, direction=2, k=2, kv=2, v=2, acc=2, throttle=2, brake=2)
        from std_msgs.msg import UInt8MultiArray
        m = UInt8MultiArray()
        m.data = list(bytes(c))
        self.pub.publish(m)

    # ---------------------------------------------------------------- states
    def set_state(self, s):
        self.state = s
        self.state_since = time.monotonic()

    def elapsed(self):
        return time.monotonic() - self.state_since

    def next_round(self):
        if self.round_idx >= len(self.round_queue):
            self.set_state("DONE")
            self.publish(0.0, self.args.hold_brake)
            print(f"\n[DONE] all {len(self.round_queue)} runs finished, "
                  f"holding brake={self.args.hold_brake:g}. "
                  f"Ctrl+C to release the runner (vehicle stays commanded).")
            return
        self.cur_brake = self.round_queue[self.round_idx]
        self.round_idx += 1
        print(f"\n[RUN {self.round_idx}/{len(self.round_queue)}] "
              f"accel with throttle={self.args.accel_throttle:g}% -> "
              f"brake={self.cur_brake:g}%")
        self.set_state("ACCEL")

    def tick(self):
        if self.other_pubs > 0:
            n = self.other_pubs
            self.other_pubs = 0
            print(f"[WARN] another /control publisher was present at startup "
                  f"(bridge/fake_pub?); make sure only this runner commands "
                  f"the vehicle")

        if self.v is None:
            if self.elapsed_time() > 5.0 and self.state == "WAIT":
                print("[ERR] no /vehicle_state received (check DDS/domain). "
                      "Use the monitor mode to debug.")
                self.set_state("DONE")
            return

        if not self.active:
            self.monitor()
            return

        if self.logging_enabled():
            self.log_row()

        st = self.state
        if st == "WAIT":
            self.check_ready()
        elif st == "COUNTDOWN":
            self.publish(0.0, 0.0)
            if self.elapsed() >= self.args.countdown:
                print("[START]")
                self.run_start = time.monotonic()
                self.next_round()
        elif st == "ACCEL":
            self.publish(self.args.accel_throttle, 0.0)
            if self.v >= self.args.max_speed:
                self.abort(f"overspeed {self.v:.2f} > {self.args.max_speed:.2f}")
            elif self.v >= self.args.init_speed - self.args.switch_lead:
                self.v_start = self.v
                self.run_start = time.monotonic()
                self.dist = 0.0
                self.prev_v = self.v
                self.prev_t = time.monotonic()
                self.stop_since = None
                print(f"  switch @ v={self.v:.2f} m/s -> brake={self.cur_brake:g}%")
                self.set_state("BRAKE")
            elif self.elapsed() > self.args.accel_timeout:
                self.abort(f"accel timeout: v={self.v:.2f} < target "
                           f"{self.args.init_speed - self.args.switch_lead:.2f} "
                           f"(increase --accel-throttle / lower --init-speed)")
        elif st == "BRAKE":
            self.publish(0.0, self.cur_brake)
            now = time.monotonic()
            if self.prev_t is not None and self.prev_v is not None:
                dt = now - self.prev_t
                if dt > 0:
                    self.dist += 0.5 * (self.v + self.prev_v) * dt
            self.prev_v, self.prev_t = self.v, now
            if self.v <= self.args.stop_speed:
                if self.stop_since is None:
                    self.stop_since = now
                elif now - self.stop_since >= self.args.stop_hold:
                    self.finish_round()
            else:
                self.stop_since = None
            if self.elapsed() > self.args.brake_timeout:
                self.abort(f"brake timeout with brake={self.cur_brake:g}% "
                           f"(v={self.v:.2f}); keep clear, take manual control")
        elif st == "PAUSE":
            self.publish(0.0, self.args.hold_brake)
            if self.elapsed() >= self.args.pause:
                self.next_round()
        elif st == "DONE":
            self.publish(0.0, self.args.hold_brake)
        elif st == "ABORT":
            self.publish(0.0, self.args.abort_brake)
            if not self._abort_notified:
                self._abort_notified = True
                print("[ABORT] brake command held. Press Ctrl+C after the "
                      "vehicle is secured.")
        else:
            pass

    def elapsed_time(self):
        return time.monotonic() - self.state_since

    def check_ready(self):
        ok = True
        if self.gear is not None and self.gear != 2 and not self.args.skip_gear_check:
            print(f"[ERR] gear is not D (mode={self.gear}); shift to D first")
            ok = False
        if self.mode is not None and self.mode != 1 and not self.args.skip_mode_check:
            print(f"[WARN] vehicle mode is {self.mode}, not autonomous(1); "
                  f"commands may be ignored (auto_enable not active?)")
        if abs(self.v) > 0.05:
            print(f"[ERR] vehicle is moving (v={self.v:.2f}); must start from rest")
            ok = False
        if not ok:
            self.set_state("ABORT")
            return
        print(f"[READY] v={self.v:.2f} m/s gear={self.gear} mode={self.mode} "
              f"countdown={self.args.countdown:g}s")
        self.set_state("COUNTDOWN")

    def finish_round(self):
        t_stop = time.monotonic() - self.run_start
        v0 = self.v_start if self.v_start is not None else float("nan")
        decel = (self.v - v0) / t_stop if t_stop > 0 else float("nan")
        self.summary.append(dict(
            round=self.round_idx, brake=self.cur_brake, v_start=v0,
            v_end=self.v, stop_time_s=t_stop, dist_m=self.dist,
            mean_decel=decel))
        print(f"  stopped: v0={v0:.2f} m/s, t={t_stop:.2f} s, "
              f"dist={self.dist:.1f} m, mean_decel={decel:+.3f} m/s^2")
        if self.round_idx < len(self.round_queue):
            self.set_state("PAUSE")
        else:
            self.finish_all()

    def finish_all(self):
        self.set_state("DONE")
        self.publish(0.0, self.args.hold_brake)
        self.write_summary()
        print(f"\n[DONE] all runs finished, holding brake={self.args.hold_brake:g}. "
              f"Ctrl+C to stop the runner.")
        for r in self.summary:
            print(f"  brake {r['brake']:>5g}%: v0={r['v_start']:.2f} "
                  f"mean_decel={r['mean_decel']:+.3f} m/s^2 dist={r['dist_m']:.1f}m")

    def abort(self, why):
        if self.state == "ABORT":
            return
        print(f"\n[ABORT] {why}")
        print(f"[ABORT] applying brake={self.args.abort_brake:g}%, "
              f"throttle=0; take manual control if needed")
        self.aborted = True
        self.set_state("ABORT")

    # ------------------------------------------------------------- monitor
    def monitor(self):
        now = time.monotonic()
        if now - getattr(self, "_mon_print", 0.0) >= 0.5:
            self._mon_print = now
            print(f"[monitor] v={self.v:+.2f} m/s ({self.v * 3.6:5.1f} km/h) "
                  f"gear={self.gear} mode={self.mode}", flush=True)

    # --------------------------------------------------------------- logging
    def logging_enabled(self):
        return self.args.arm and self.state not in ("WAIT", "COUNTDOWN", "DONE")

    def ensure_log(self):
        if self.log_path is not None:
            return
        os.makedirs(self.args.log_dir, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S")
        self.log_path = os.path.join(self.args.log_dir, f"brake_sweep_{ts}.csv")
        self.log_f = open(self.log_path, "w", newline="")
        self.log_w = csv.writer(self.log_f)
        self.log_w.writerow(["wall_s", "round", "brake_target", "phase",
                             "v_mps", "thr_cmd", "brk_cmd"])

    def log_row(self):
        self.ensure_log()
        if self.state == "ACCEL":
            thr, brk = self.args.accel_throttle, 0.0
        elif self.state == "BRAKE":
            thr, brk = 0.0, self.cur_brake
        elif self.state == "PAUSE":
            thr, brk = 0.0, self.args.hold_brake
        elif self.state == "ABORT":
            thr, brk = 0.0, self.args.abort_brake
        else:
            thr, brk = 0.0, 0.0
        self.log_w.writerow([f"{time.time():.3f}", self.round_idx,
                             self.cur_brake, self.state,
                             f"{self.v:.4f}", thr, brk])

    def write_summary(self):
        path = os.path.splitext(self.log_path)[0] + "_summary.csv" \
            if self.log_path else os.path.join(
                self.args.log_dir, "brake_sweep_summary.csv")
        os.makedirs(self.args.log_dir, exist_ok=True)
        with open(path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["round", "brake", "v_start",
                                              "v_end", "stop_time_s", "dist_m",
                                              "mean_decel"])
            w.writeheader()
            for r in self.summary:
                w.writerow(r)
        print(f"[LOG] summary -> {path}")
        if self.log_path:
            print(f"[LOG] timeseries -> {self.log_path}")

    # ------------------------------------------------------------------ run
    def run(self):
        self.node.create_timer(1.0 / self.args.rate, self.tick)
        self.set_state("WAIT")
        self.rclpy.spin(self.node)
        return 0

    def shutdown(self):
        try:
            if self.args.arm and self.rclpy.ok():
                print(f"[EXIT] publishing brake={self.args.abort_brake:g} "
                      f"for 3 s before shutting down")
                t_end = time.monotonic() + 3.0
                while time.monotonic() < t_end:
                    self.publish(0.0, self.args.abort_brake)
                    time.sleep(0.05)
        except Exception:
            pass
        if self.log_f is not None:
            self.log_f.close()
        if self.summary and self.log_path is not None:
            try:
                self.write_summary()
            except Exception:
                pass
        try:
            self.node.destroy_node()
        except Exception:
            pass
        try:
            if self.rclpy.ok():
                self.rclpy.shutdown()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--brakes", nargs="+", type=float,
                    default=[float(x) for x in range(5, 101, 5)],
                    help="brake pedal values to sweep (default 5..100 step 5)")
    ap.add_argument("--rounds", type=int, default=1,
                    help="repeat each brake value N times")
    ap.add_argument("--accel-throttle", type=float, default=40.0,
                    help="throttle %% used for the acceleration phase")
    ap.add_argument("--init-speed", type=float, default=8.33,
                    help="target speed when switching to brake, m/s "
                         "(8.33 = 30 km/h)")
    ap.add_argument("--switch-lead", type=float, default=0.3,
                    help="switch to brake this many m/s before --init-speed")
    ap.add_argument("--stop-speed", type=float, default=0.15,
                    help="speed considered stopped, m/s")
    ap.add_argument("--stop-hold", type=float, default=0.5,
                    help="hold stop speed this long to finish a run, s")
    ap.add_argument("--accel-timeout", type=float, default=30.0)
    ap.add_argument("--brake-timeout", type=float, default=40.0)
    ap.add_argument("--max-speed", type=float, default=10.5,
                    help="hard overspeed limit, abort with abort-brake")
    ap.add_argument("--pause", type=float, default=3.0,
                    help="pause between runs with hold brake, s")
    ap.add_argument("--countdown", type=float, default=5.0,
                    help="countdown before the first run, s")
    ap.add_argument("--hold-brake", type=float, default=30.0,
                    help="brake kept while between runs / at the end")
    ap.add_argument("--abort-brake", type=float, default=60.0,
                    help="brake used for abort / Ctrl+C")
    ap.add_argument("--rate", type=float, default=50.0,
                    help="command publish rate, Hz")
    ap.add_argument("--log-dir", default="tools/output_brake_sweep")
    ap.add_argument("--map-dir", default=MAP_DIR,
                    help="map CSVs for --plan-only distance estimate")
    ap.add_argument("--skip-mode-check", action="store_true")
    ap.add_argument("--skip-gear-check", action="store_true",
                    help="do not require gear feedback == D")
    ap.add_argument("--arm", action="store_true",
                    help="actually publish /control (otherwise monitor only)")
    ap.add_argument("--plan-only", action="store_true",
                    help="print distance budget from the map CSVs and exit")
    args = ap.parse_args()

    if args.plan_only:
        plan(args)
        return 0

    proto = load_proto()
    runner = Runner(args, proto)
    try:
        runner.run()
    except KeyboardInterrupt:
        print("\n[INT] Ctrl+C")
        if args.arm:
            runner.abort("Ctrl+C")
    except Exception as e:
        print(f"\n[ERR] {e}")
        if args.arm:
            runner.abort(f"unhandled error: {e}")
    finally:
        runner.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
