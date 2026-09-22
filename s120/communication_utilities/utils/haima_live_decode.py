#!/usr/bin/env python3
"""实时解码海马 W10 底盘 CAN 帧（默认单屏仪表盘刷新，不滚动刷屏）。

用法：
  x86 电脑上（默认，经 ssh 抓域控）：  python3 utils/haima_live_decode.py
  域控本机：                            python3 utils/haima_live_decode.py --local
  只看关键 6 帧：                       python3 utils/haima_live_decode.py --ids 1F1,1FA,2B5,2C5,22A,23A
  逐帧滚动（旧行为，刷屏快看不清）：     python3 utils/haima_live_decode.py --stream
  限时 N 秒自动退出：                   python3 utils/haima_live_decode.py --secs 6

仪表盘：一屏固定布局，每 0.5 秒原地刷新一次（--hz 可调），超 1 秒没更新的行标 [停更]。
Ctrl+C 退出。--stream 模式每帧一行：ID + 8 字节 + 人话，Checksum 错标 [CHK!]。
"""
import argparse
import os
import select
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DBC = os.path.join(HERE, "..", "platform", "haima_w10", "haima_w10.dbc")
REMOTE = "nvidia@192.168.8.21"

# 全部底盘→上位机反馈帧（DBC 里 Tx=VCU 的 15 条，排除上位机发的 5 条 MOD_*）
FEEDBACK_IDS = [0x50, 0x1F1, 0x1F9, 0x1FA, 0x20A, 0x22A, 0x23A, 0x24A,
                0x26A, 0x284, 0x2A1, 0x2B5, 0x2C5, 0x2C6, 0x2C7]

GEAR_CN = {0: "N(空)", 1: "D(前进)", 2: "R(倒车)", 3: "?"}
RUNMODE_CN = {0: "待机", 1: "无效", 2: "遥控", 3: "自动", 4: "紧急", 5: "云端"}
YESNO_CN = {0: "否", 1: "是"}


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--secs", type=float, default=0,
                    help="只跑 N 秒后退出；0=一直跑直到 Ctrl+C（默认）")
    ap.add_argument("--ids", default="",
                    help="只看这些 ID，逗号分隔 hex，如 1F1,2B5；空=全部反馈帧")
    ap.add_argument("--local", action="store_true",
                    help="直接读本机 CAN 口（在域控本机上跑用这个，不需要 sshpass）")
    ap.add_argument("--iface", default="can0",
                    help="CAN 口名（--local 时生效，默认 can0；vcan 测试用 vcan0）")
    ap.add_argument("--stream", action="store_true",
                    help="逐帧滚动打印（旧行为）；默认是单屏仪表盘")
    ap.add_argument("--hz", type=float, default=2.0,
                    help="仪表盘每秒刷新次数，默认 2（=0.5 秒一刷）")
    return ap.parse_args()


def open_stream(args):
    cmd = ["candump", args.iface, "-x", "-t", "z"]
    if args.local:
        return subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, bufsize=1)
    return subprocess.Popen(
        ["sshpass", "-p", "nvidia", "ssh", "-o", "StrictHostKeyChecking=no",
         "-o", "UserKnownHostsFile=/dev/null", REMOTE] + cmd,
        stdout=subprocess.PIPE, text=True, bufsize=1)


def parse_frame(line, iface):
    """容忍 -x 附加字段(RX - -)和时间戳：找 [8] 令牌，前一个是 ID，后 8 个是数据。"""
    f = line.split()
    if not f or f[0] != iface and iface not in f[:2]:
        return None
    try:
        i = next(j for j, t in enumerate(f) if t == "[8]")
        can_id = int(f[i - 1], 16)
        data = bytes(int(b, 16) for b in f[i + 1:i + 9])
        if len(data) != 8:
            return None
        return can_id, data
    except (ValueError, IndexError, StopIteration):
        return None


def fmt(v):
    if isinstance(v, float):
        return f"{v:.2f}".rstrip("0").rstrip(".")
    return str(v)


def decode_line(db, can_id, data):
    """--stream 模式用：单帧人话。"""
    try:
        d = db.decode_message(can_id, data, decode_choices=False, allow_truncated=True)
    except Exception as e:
        return f"  解码失败: {e}"
    return "  " + "  ".join(signal_parts(d)) + chk_tag(data)


def chk_tag(data):
    chk = (sum(data[:7]) ^ 0xFF) & 0xFF
    return "" if data[7] == chk else f" [CHK! 期望{chk:02X}]"


def signal_parts(d):
    """把解码字典里出现的关键信号转成人话片段列表（stream 模式用）。"""
    parts = []
    simple = [
        ("CGW_MCU_GearAct", "档位", lambda v: GEAR_CN.get(v, v)),
        ("CGW_Veh_LongtdnalSpd", "车速", lambda v: f"{v:.1f}km/h"),
        ("CGW_Veh_LongtdnalAccSpd", "加速度", lambda v: f"{v:.2f}m/s2"),
        ("CGW_Veh_Curvture", "曲率", lambda v: f"{v:.4f}1/m"),
        ("CGW_EPS_StrWhlAngle", "转角", lambda v: f"{v:.1f}deg"),
        ("CGW_EPS_WhlSpd", "角速度", lambda v: f"{v:.1f}deg/s"),
        ("CGW_EPS_StrTrq", "转向力矩", lambda v: f"{v:.1f}Nm"),
        ("CGW_EHB_BrkPedpos", "刹车踏板", lambda v: f"{v:.1f}%"),
        ("CGW_EHB_BrkPresur", "刹车压力", lambda v: f"{v:.1f}bar"),
        ("CGW_MCU_ThrotAct", "油门", lambda v: f"{v:.1f}%"),
        ("CGW_MCU_MtrSpd", "电机转速", lambda v: f"{fmt(v)}rpm"),
        ("CGW_MCU_MtrTorqueAct", "电机扭矩", lambda v: f"{v:.1f}Nm"),
        ("CGW_BMS_VehBatSOC", "SOC", lambda v: f"{v:.0f}%"),
        ("CGW_BMS_BatVolt", "高压", lambda v: f"{fmt(v)}V"),
        ("CGW_BMS_BatCurt", "电流", lambda v: f"{fmt(v)}A"),
        ("CGW_BMS_BatTemp", "电池温度", lambda v: f"{fmt(v)}C"),
        ("CGW_LvBat_Volt", "低压", lambda v: f"{v:.1f}V"),
        ("CGW_BMS_ChgConnectSt", "充电枪", lambda v: YESNO_CN.get(v, v)),
        ("CGW_BMS_ChgSt", "充电中", lambda v: YESNO_CN.get(v, v)),
        ("BcuChrgSts", "BCU充电", lambda v: YESNO_CN.get(v, v)),
        ("VehRdySts", "整车Ready", lambda v: YESNO_CN.get(v, v)),
        ("VehHVSts", "高压On", lambda v: YESNO_CN.get(v, v)),
        ("CGW_TotalODO_Meter", "总里程", lambda v: f"{v:.1f}km"),
        ("CGW_Remain_Mileage", "剩余里程", lambda v: f"{fmt(v)}km"),
    ]
    for key, name, f in simple:
        v = d.get(key)
        if v is not None:
            parts.append(f"{name}={f(v)}")
    rm = d.get("CGW_Veh_RunMode")
    if rm is not None:
        parts.append(f"模式={RUNMODE_CN.get(rm, rm)}")
    lock = d.get("CGW_Veh_RunLockRsn")
    if lock:
        parts.append(f"锁定原因={lock}")
    eb = d.get("CGW_VehEmgcySwh_St")
    if eb:
        parts.append("急停=按下!")
    eso = d.get("CGW_ADEmgcyStop_St")
    if eso:
        parts.append("AD急停=触发!")
    for who, sig in (("MCU", "CGW_MCU_ErrLevel"), ("EHB", "CGW_EHB_ErrLevel"),
                     ("EPS", "CGW_EPS_ErrLevel"), ("EPB", "CGW_EPB_ErrLevel"),
                     ("BMS", "CGW_BMS_ErrLevel"), ("PDU", "CGW_PDU_ErrLevel"),
                     ("整车", "CGW_Veh_ErrLevel")):
        v = d.get(sig)
        if v:
            parts.append(f"{who}故障=Lv{v}")
    bo = d.get("CGW_CANBusOff_St")
    if bo:
        parts.append(f"BusOff={bo}")
    prs = [d.get(k) for k in ("CGW_LfFtTirePressure", "CGW_RtFtTirePressure",
                              "CGW_LfRrTirePressure", "CGW_RtRrTirePressure")]
    if any(p is not None for p in prs):
        parts.append("胎压=" + "/".join(fmt(p) if p is not None else "-" for p in prs) + "kPa")
    wl = [d.get(k) for k in ("CGW_Veh_LfFtWhlSpd", "CGW_Veh_RtFtWhlSpd",
                             "CGW_Veh_LfRrWhlSpd", "CGW_Veh_RtRrWhlSpd")]
    if any(w is not None for w in wl):
        parts.append("轮速=" + "/".join(f"{w:.1f}" if w is not None else "-" for w in wl) + "km/h")
    epb = d.get("CGW_Park_St")
    if epb is not None:
        parts.append(f"EPB={YESNO_CN.get(epb, epb)}")
    return parts


def panel_row(latest, now, label, cid, fn, stale_after=1.0):
    e = latest.get(cid)
    if e is None:
        return f"{label:<10} 0x{cid:03X} --"
    age = now - e["t"]
    mark = "" if age < stale_after else f"  [停更{age:.0f}s]"
    return f"{label:<10} 0x{cid:03X} {fn(e['d'], e['raw'])}{mark}"


def build_panel(db, latest, now, src):
    g = lambda d, k, default=None: d.get(k, default)
    L = []
    L.append("海马W10 底盘实时状态        Ctrl+C 退出        源: " + src)
    L.append("-" * 64)
    L.append(panel_row(latest, now, "整车", 0x23A, lambda d, r: (
        f"模式={RUNMODE_CN.get(g(d,'CGW_Veh_RunMode'),'?'):<4} "
        f"锁定={g(d,'CGW_Veh_RunLockRsn') or '无'} "
        f"急停={'按下!' if g(d,'CGW_VehEmgcySwh_St') else '松开'} "
        f"故障={faults(d) or '无'}")))
    L.append(panel_row(latest, now, "模式", 0x50, lambda d, r: (
        f"Ready={'是' if g(d,'VehRdySts') else '否'} "
        f"高压={'On' if g(d,'VehHVSts') else 'Off'} "
        f"BCU充电={YESNO_CN.get(g(d,'BcuChrgSts'),'-')}")))
    L.append(panel_row(latest, now, "档位", 0x1F1, lambda d, r: (
        f"{GEAR_CN.get(g(d,'CGW_MCU_GearAct'),'?'):<6} "
        f"油门={g(d,'CGW_MCU_ThrotAct',0):.0f}% "
        f"转速={fmt(g(d,'CGW_MCU_MtrSpd',0))}rpm "
        f"MCU={g(d,'CGW_MCU_WorkMode','-')}")))
    L.append(panel_row(latest, now, "动力学", 0x2B5, lambda d, r: (
        f"车速={g(d,'CGW_Veh_LongtdnalSpd',0):.1f}km/h "
        f"加速度={g(d,'CGW_Veh_LongtdnalAccSpd',0):.2f}m/s2 "
        f"曲率={g(d,'CGW_Veh_Curvture',0):.4f}")))
    L.append(panel_row(latest, now, "转向", 0x1FA, lambda d, r: (
        f"转角={g(d,'CGW_EPS_StrWhlAngle',0):.1f}deg "
        f"角速度={g(d,'CGW_EPS_WhlSpd',0):.0f}deg/s "
        f"力矩={g(d,'CGW_EPS_StrTrq',0):.0f}Nm")))
    L.append(panel_row(latest, now, "制动", 0x2C5, lambda d, r: (
        f"踏板={g(d,'CGW_EHB_BrkPedpos',0):.0f}% "
        f"压力={g(d,'CGW_EHB_BrkPresur',0):.0f}bar "
        f"ABS={g(d,'CGW_AbsFunction_St','-')} TCS={g(d,'CGW_TcsFunction_St','-')}")))
    L.append(panel_row(latest, now, "驻车", 0x1F9, lambda d, r: (
        f"EPB={'拉' if g(d,'CGW_Park_St') else '松'} "
        f"释放开关={YESNO_CN.get(g(d,'CGW_ParkRelseSwh_St'),'-')}")))
    L.append(panel_row(latest, now, "电池", 0x22A, lambda d, r: (
        f"SOC={g(d,'CGW_BMS_VehBatSOC',0):.0f}% "
        f"电压={fmt(g(d,'CGW_BMS_BatVolt',0))}V "
        f"电流={fmt(g(d,'CGW_BMS_BatCurt',0))}A "
        f"温度={fmt(g(d,'CGW_BMS_BatTemp',0))}C "
        f"枪={'插着!' if g(d,'CGW_BMS_ChgConnectSt') else '未插'}")))
    L.append(panel_row(latest, now, "电机扭矩", 0x284, lambda d, r: (
        f"实际={fmt(g(d,'CGW_MCU_MtrTorqueAct',0))}Nm "
        f"峰值={fmt(g(d,'CGW_MCU_MtrTorquePeak',0))}Nm")))
    L.append(panel_row(latest, now, "轮速", 0x2C6, lambda d, r: (
        f"左前={g(d,'CGW_Veh_LfFtWhlSpd',0):.1f} 右前={g(d,'CGW_Veh_RtFtWhlSpd',0):.1f}")))
    L.append(panel_row(latest, now, "", 0x2C7, lambda d, r: (
        f"左后={g(d,'CGW_Veh_LfRrWhlSpd',0):.1f} 右后={g(d,'CGW_Veh_RtRrWhlSpd',0):.1f}")))
    L.append(panel_row(latest, now, "胎压", 0x24A, lambda d, r: (
        f"左前={fmt(g(d,'CGW_LfFtTirePressure',0))} 右前={fmt(g(d,'CGW_RtFtTirePressure',0))}kPa")))
    L.append(panel_row(latest, now, "", 0x2A1, lambda d, r: (
        f"左后={fmt(g(d,'CGW_LfRrTirePressure',0))} 右后={fmt(g(d,'CGW_RtRrTirePressure',0))}kPa")))
    L.append(panel_row(latest, now, "里程", 0x26A, lambda d, r: (
        f"总={g(d,'CGW_TotalODO_Meter',0):.1f}km 剩余={fmt(g(d,'CGW_Remain_Mileage',0))}km")))
    L.append(panel_row(latest, now, "灯光", 0x20A, lambda d, r: lamps_str(d)))
    last = latest.get("last_frame")
    L.append("-" * 64)
    L.append(f"帧数={last['n'] if last else 0}  "
             f"CHK错={last['bad'] if last else 0}  "
             f"最后收到 0x{last['cid']:03X} {last['t']:.1f}s前" if last else "等待数据…")
    return L


def faults(d):
    names = (("MCU", "CGW_MCU_ErrLevel"), ("EHB", "CGW_EHB_ErrLevel"),
             ("EPS", "CGW_EPS_ErrLevel"), ("EPB", "CGW_EPB_ErrLevel"),
             ("BMS", "CGW_BMS_ErrLevel"), ("PDU", "CGW_PDU_ErrLevel"),
             ("整车", "CGW_Veh_ErrLevel"))
    out = [f"{w}Lv{v}" for w, s in names if (v := d.get(s))]
    if d.get("CGW_CANBusOff_St"):
        out.append("BusOff")
    if d.get("CGW_ADEmgcyStop_St"):
        out.append("AD急停")
    return " ".join(out)


def lamps_str(d):
    on = [n.replace("CGW_", "").replace("_St", "")
          for n in ("CGW_HeadLamp_St", "CGW_BrkLamp_St", "CGW_TurnLLamp_St",
                    "CGW_TurnRLamp_St", "CGW_DblFlashLamp_St", "CGW_BackLamp_St",
                    "CGW_FogLamp_St", "CGW_HighBeamLamp_St")
          if d.get(n)]
    return "灯: " + (",".join(on) if on else "全关")


def main():
    args = parse_args()
    try:
        import cantools
        db = cantools.database.load_file(DBC)
    except Exception as e:
        print(f"DBC 加载失败 {DBC}: {e}")
        return 2

    ids = FEEDBACK_IDS
    if args.ids:
        want = {int(x, 16) for x in args.ids.split(",") if x.strip()}
        ids = [i for i in FEEDBACK_IDS if i in want] if want else FEEDBACK_IDS

    src = f"local:{args.iface}" if args.local else f"ssh:{REMOTE}:can0"
    p = open_stream(args)
    latest = {}
    n = 0
    bad = 0
    t_end = time.monotonic() + args.secs if args.secs > 0 else None
    period = 1.0 / max(args.hz, 0.5)
    next_draw = 0.0
    try:
        while True:
            if t_end and time.monotonic() > t_end:
                break
            if args.stream:
                r, _, _ = select.select([p.stdout], [], [], 0.2)
                if not r:
                    continue
                line = p.stdout.readline()
                if not line:
                    break
                fr = parse_frame(line, args.iface)
                if fr is None:
                    continue
                can_id, data = fr
                if can_id not in ids:
                    continue
                try:
                    d = db.decode_message(can_id, data, decode_choices=False,
                                          allow_truncated=True)
                except Exception:
                    continue
                print(f"0x{can_id:03X} {data.hex(' ')} " +
                      ("  ".join(signal_parts(d)) or "(无关键信号)") +
                      chk_tag(data))
                continue
            # 仪表盘：非阻塞读完当前积压，再按周期重绘
            import fcntl
            fd = p.stdout.fileno()
            fl = fcntl.fcntl(fd, fcntl.F_GETFL)
            fcntl.fcntl(fd, fcntl.F_SETFL, fl | os.O_NONBLOCK)
            try:
                while True:
                    chunk = os.read(fd, 65536)
                    if not chunk:
                        break
                    buf = getattr(main, "_buf", b"") + chunk
                    lines = buf.split(b"\n")
                    main._buf = lines[-1]
                    for raw in lines[:-1]:
                        fr = parse_frame(raw.decode(errors="ignore"), args.iface)
                        if fr is None:
                            continue
                        can_id, data = fr
                        if can_id not in ids:
                            continue
                        try:
                            d = db.decode_message(can_id, data, decode_choices=False,
                                                  allow_truncated=True)
                        except Exception:
                            continue
                        n += 1
                        chk = (sum(data[:7]) ^ 0xFF) & 0xFF
                        if data[7] != chk:
                            bad += 1
                        latest[can_id] = {"d": d, "raw": data, "t": time.monotonic()}
                        latest["last_frame"] = {"cid": can_id, "t": time.monotonic(),
                                               "n": n, "bad": bad}
            except BlockingIOError:
                pass
            if time.monotonic() >= next_draw:
                sys.stdout.write("\033[H\033[J" + "\n".join(
                    build_panel(db, latest, time.monotonic(), src)) + "\n")
                sys.stdout.flush()
                next_draw = time.monotonic() + period
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        p.terminate()
        if not args.stream:
            sys.stdout.write("\n")
    if not args.stream:
        print(f"共解码 {n} 帧，Checksum 错 {bad} 帧")
    return 0


def iter_nonblock(pipe):
    try:
        while True:
            line = pipe.readline()
            if not line:
                return
            yield line
    except BlockingIOError:
        return


if __name__ == "__main__":
    sys.exit(main())
