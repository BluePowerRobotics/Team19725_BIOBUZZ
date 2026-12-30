#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
电机一致性排查：单电机「静止 → 满功率 → 断电」速度曲线离线分析 / 多电机对比。

读取 `OpModes/Tuning/MotorSpeedCurveTuner`（Tune Motor Curve）写出的 CSV
（`<RC 外部存储>/tuning/motor_<电机名>_<时间戳>.csv`），对每个电机复算：
  稳态速度 vSteady / 稳态标准差 / 最大速度 vMax
  起速时间 tau63（63.2% 稳态）与 t90（90% 稳态）
  制动时间 tBrake（断电后降到 max(5%·vSteady, 1 tick/s)）与平均减速度 decelAvg
  减速段线性拟合减速度 decelFit（离线额外给出）
并把多个电机的曲线叠在同一张图上比较。

用法：
    python analyze_motor_curves.py <csv 或 目录> [更多输入...] [选项]

常用选项：
    --out DIR       图片与报告输出目录（默认：第一个输入所在目录）
    --no-plot       只出报告，不出图（无 matplotlib 环境时用）
    --stop-frac F   制动判据：速度降到稳态的 F 倍视为停住（默认 0.05）
    --stop-abs V    制动判据的绝对下限 (tick/s，默认 1.0)

产物（<out>/ 下，一图一件事）：
    motor_compare_report.txt          对比报告（同时打印到终端）
    motor_compare_velocity_accel.png  加速曲线叠图（|v| vs 加电后时间）
    motor_compare_velocity_brake.png  制动曲线叠图（|v| vs 断电后时间）
    motor_compare_steady_speed.png    稳态速度条形对比（含稳态σ 误差条）
    motor_compare_rise_time.png       起速时间对比（tau63 / t90 分组条形）
    motor_compare_brake_time.png      制动时间对比
    motor_compare_decel.png           制动减速度对比（decelFit）
    motor_compare_normalized_accel.png 归一化加速曲线（v/vSteady）
    motor_compare_normalized_brake.png 归一化制动曲线（v/vAtOff）

CSV 格式（由 TuningLogger 生成）：
    # 若干注释行（key=value，含 motorName / power / useBrake 等）
    t,phase,power,velocity,position,current,vbus
    0.0010,0,0.0000,0.00,0,0.000,12.80
    ...
    t 时间 (s)；phase 0=静止基线 1=加电 2=断电后；
    velocity tick/s（带符号，分析取绝对值）；position tick；current A；vbus V。

  也支持 FTC Dashboard → Logging 导出的 CSV（拿不到 RC 外部存储文件时用）：
  OpMode 的 dashboardLog=true 会把每个采样点发布成同名遥测键（t/phase/power/velocity/
  position/current/vbus），Logging 导出的表里首列 time 是时钟字符串、还混有汇总遥测列；
  本脚本会忽略非数值列、只取数值列，并按 t 去重。注意要用真正的导出日志
  （含 t/velocity 曲线列），只在测试结束后才导出的"汇总"日志没有曲线数据，会被跳过。

注意：
  * 速度列恒为 0 时：若 position 列有变化，会用位置差分重建速度；
    两者都不变则判为「编码器无信号或电机未转」，该次数据无效（报告里标出）。
  * 稳态窗口长度取 CSV 注释里的 steadyWindowSec（缺省 0.5 s），窗口位于满功率段末尾。
  * 本脚本不做「通过/不通过」判定，只给数值与相对差异，并附经验带提示（见 report）。
"""

from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import re
import sys

import numpy as np

# ---------------------------------------------------------------------------
# 经验带（只作提示，不是代码里的硬判据）
# ---------------------------------------------------------------------------

STEADY_SPREAD_PCT = 10.0   # 稳态速度相对差超过它 → 明显不一致
RISE_SPREAD_PCT = 30.0     # 起速时间相对差超过它 → 起速明显不一致
BRAKE_SPREAD_PCT = 30.0    # 制动时间相对差超过它 → 制动明显不一致

_KV = re.compile(r"([A-Za-z_][A-Za-z0-9_]*)=([^\s,;]+)")


# ---------------------------------------------------------------------------
# CSV 读取
# ---------------------------------------------------------------------------

def iter_inputs(paths):
    files = []
    for p in paths:
        if os.path.isdir(p):
            files.extend(sorted(glob.glob(os.path.join(p, "**", "*.csv"), recursive=True)))
        elif os.path.isfile(p):
            files.append(p)
        else:
            print(f"[跳过] 找不到：{p}")
    seen = set()
    out = []
    for f in files:
        key = os.path.abspath(f)
        if key in seen:
            continue
        seen.add(key)
        out.append(f)
    return out


def read_motor_csv(path):
    """
    解析 MotorSpeedCurveTuner 的 CSV，两种来源都识别；不是该格式时返回 None。

    1. RC 外部存储的 TuningLogger CSV：`#` 注释 + 表头 + 数据行；
    2. FTC Dashboard → Logging 导出的 CSV：首列 `time` 是时钟字符串，同一行还混有
       汇总遥测/字符串列（如 `CSV`、`motorName (Dashboard)`、`power / useBrake`）。
       这里按列尝试转成数值：非数值列（time、日志路径等）直接忽略，只保留数值列；
       曲线列名与 TuningLogger CSV 相同（t/phase/power/velocity/position/current/vbus）。

    返回的 cols 只包含至少有一个数值的列。
    """
    meta = {}
    data_lines = []
    with open(path, "r", encoding="utf-8-sig", errors="replace", newline="") as fh:
        for raw in fh:
            s = raw.strip()
            if not s:
                continue
            if s.startswith("#"):
                for m in _KV.finditer(s):
                    meta[m.group(1)] = m.group(2)
                continue
            data_lines.append(raw)
    if not data_lines:
        return None

    reader = csv.reader(data_lines)
    try:
        header = [h.strip() for h in next(reader)]
    except StopIteration:
        return None
    raw_rows = list(reader)
    if not raw_rows:
        return None

    n = len(raw_rows)
    cols = {}
    for j, name in enumerate(header):
        if not name:
            continue
        vals = np.full(n, np.nan, dtype=float)
        hits = 0
        for i, row in enumerate(raw_rows):
            if j >= len(row):
                continue
            txt = row[j].strip()
            if not txt or txt.lower() == "nan":
                continue
            try:
                vals[i] = float(txt)
                hits += 1
            except ValueError:
                pass
        if hits > 0:
            cols[name] = vals

    if "t" not in cols or "velocity" not in cols:
        return None

    # Dashboard 导出 CSV 没有 '#' 元数据：从文本列补 motorName / power / useBrake
    def first_text(col_name):
        if col_name not in header:
            return ""
        j = header.index(col_name)
        for row in raw_rows:
            if j < len(row) and row[j].strip():
                return row[j].strip()
        return ""

    if "motorName" not in meta:
        for h in header:
            if "motorName" in h:
                v = first_text(h)
                if v:
                    meta["motorName"] = v
                break
    if "useBrake" not in meta:
        for h in header:
            if "useBrake" in h:
                v = first_text(h)
                if "/" in v:
                    left, right = [x.strip() for x in v.split("/", 1)]
                    if "power" not in meta and left:
                        meta["power"] = left
                    if "BRAKE" in right.upper():
                        meta["useBrake"] = "true"
                    elif "FLOAT" in right.upper():
                        meta["useBrake"] = "false"
                break

    return {"meta": meta, "header": header, "cols": cols, "path": path}


# ---------------------------------------------------------------------------
# 指标复算
# ---------------------------------------------------------------------------

def _first_crossing(t, v, thr):
    """v（>=0）首次达到 thr 的时刻（线性插值）；未达到返回 NaN。"""
    idx = np.nonzero(v >= thr)[0]
    if idx.size == 0:
        return math.nan
    i = int(idx[0])
    if i == 0:
        return float(t[0])
    v0, v1 = float(v[i - 1]), float(v[i])
    t0, t1 = float(t[i - 1]), float(t[i])
    if not np.isfinite(v0) or v1 <= v0 + 1e-12:
        return t1
    frac = (thr - v0) / (v1 - v0)
    return t0 + frac * (t1 - t0)


def _label(meta, path, index):
    motor = meta.get("motorName") or os.path.splitext(os.path.basename(path))[0]
    brake = meta.get("useBrake", "")
    if brake.lower() == "true":
        brake_txt = "BRAKE"
    elif brake.lower() == "false":
        brake_txt = "FLOAT"
    else:
        brake_txt = "?"
    pwr = meta.get("power", "?")
    return f"{motor} [{brake_txt} p={pwr}]"


def analyze_one(data, stop_frac=0.05, stop_abs=1.0):
    """返回一个结果 dict（含曲线数据与指标）。数据无效时 status != 'ok' 并尽量给原因。"""
    meta, cols, path = data["meta"], data["cols"], data["path"]
    fname = os.path.basename(path)

    t = np.asarray(cols["t"], dtype=float)
    v_run = np.asarray(cols["velocity"], dtype=float)
    ok_rows = np.isfinite(t) & np.isfinite(v_run)
    if ok_rows.sum() < 5:
        return {"path": path, "file": fname, "status": "too-few-rows", "meta": meta}
    t = t[ok_rows]
    v = v_run[ok_rows].copy()
    if "phase" in cols:
        ph_f = cols["phase"][ok_rows]
        phase = np.where(np.isfinite(ph_f), ph_f, -1).astype(int)
    else:
        phase = None
    pos = cols["position"][ok_rows] if "position" in cols else None
    power_col = cols["power"][ok_rows] if "power" in cols else None

    # ---- Dashboard Logging 可能把同一采样重复记录：按 t 去重并升序 ----
    _, uniq_idx = np.unique(t, return_index=True)
    if uniq_idx.size != t.size:
        t = t[uniq_idx]
        v = v[uniq_idx]
        if phase is not None:
            phase = phase[uniq_idx]
        if pos is not None:
            pos = pos[uniq_idx]
        if power_col is not None:
            power_col = power_col[uniq_idx]

    # ---- 无 phase 列时从 power 列推断分段 ----
    if phase is None:
        act = np.zeros(len(t), dtype=bool)
        if power_col is not None:
            act = np.abs(np.nan_to_num(power_col, nan=0.0)) > 1e-6
        if not act.any():
            return {"path": path, "file": fname, "status": "no-powered-segment", "meta": meta}
        first = int(np.argmax(act))
        rel = np.nonzero(~act[first:])[0]
        stop = first + int(rel[0]) if rel.size else len(t)
        phase = np.zeros(len(t), dtype=int)
        phase[first:stop] = 1
        phase[stop:] = 2

    on_idx = np.nonzero(phase == 1)[0]
    off_idx = np.nonzero(phase == 2)[0]
    if on_idx.size == 0:
        return {"path": path, "file": fname, "status": "no-powered-segment", "meta": meta}
    i_on = int(on_idx[0])
    i_off = int(off_idx[0]) if off_idx.size else len(t)
    if i_off <= i_on:
        return {"path": path, "file": fname, "status": "no-powered-segment", "meta": meta}

    t_on = float(t[i_on])
    t_p = t[i_on:i_off] - t_on
    v_p = np.abs(v[i_on:i_off])

    # ---- 编码器检查：速度恒 0 时尝试用位置差分重建 ----
    encoder_mode = "velocity"
    if left_max(v_p) < 1e-6:
        if pos is not None and pos.size > 2 and (np.nanmax(pos) - np.nanmin(pos)) > 0:
            deriv = np.gradient(pos.astype(float), t)
            if left_max(np.abs(deriv[i_on:i_off])) > 1e-6:
                v = deriv
                v_p = np.abs(v[i_on:i_off])
                encoder_mode = "derived_from_position"
        if left_max(v_p) < 1e-6:
            return {
                "path": path, "file": fname, "status": "no-encoder",
                "meta": meta,
                "reason": "速度与位置列均无变化：编码器无信号或电机未转动",
            }

    # ---- 稳态速度（满功率段末尾 steadyWindowSec 窗口） ----
    win = _meta_float(meta, "steadyWindowSec", 0.5)
    win = max(win, 0.05)
    win_mask = t_p >= (t_p[-1] - win)
    if not win_mask.any():
        win_mask[-max(1, min(5, len(t_p))):] = True
    v_steady = float(np.mean(v_p[win_mask]))
    steady_sd = float(np.std(v_p[win_mask]))
    v_max = float(np.max(v_p))

    tau63 = _first_crossing(t_p, v_p, 0.632 * v_steady) if v_steady > 0 else math.nan
    t90 = _first_crossing(t_p, v_p, 0.90 * v_steady) if v_steady > 0 else math.nan

    # ---- 制动段 ----
    t_b = np.array([], dtype=float)
    v_b = np.array([], dtype=float)
    t_brake = math.nan
    decel_fit = math.nan
    v_at_off = float(v_p[-1])
    stop_thr = max(stop_frac * v_steady, stop_abs)
    if off_idx.size:
        t_off = float(t[i_off])
        t_b = t[i_off:] - t_off
        v_b = np.abs(v[i_off:])
        idx = np.nonzero(v_b <= stop_thr)[0]
        if idx.size:
            j = int(idx[0])
            if j == 0:
                t_stop = 0.0
            else:
                v0, v1 = float(v_b[j - 1]), float(v_b[j])
                t0, t1 = float(t_b[j - 1]), float(t_b[j])
                if v0 - v1 <= 1e-12:
                    t_stop = t1
                else:
                    t_stop = t0 + (v0 - stop_thr) / (v0 - v1) * (t1 - t0)
            t_brake = float(t_stop)
        # 减速段线性拟合（取 [下限, 0.98*v_at_off] 之间、且不晚于停住时刻的点）
        lo = max(stop_thr, 0.08 * v_steady)
        hi = 0.98 * v_at_off
        m = (v_b >= lo) & (v_b <= hi)
        if math.isfinite(t_brake):
            m &= (t_b <= t_brake)
        if m.sum() >= 3:
            slope = float(np.polyfit(t_b[m], v_b[m], 1)[0])
            if slope < 0:
                decel_fit = -slope

    status = "ok"
    if not math.isfinite(t90):
        status = "no-plateau"  # 满功率段内没达到 90% 稳态（加速段可能太短）

    return {
        "path": path,
        "file": fname,
        "meta": meta,
        "status": status,
        "encoder": encoder_mode,
        "label": _label(meta, path, 0),
        "power": meta.get("power", ""),
        "useBrake": meta.get("useBrake", ""),
        "vSteady": v_steady,
        "vMax": v_max,
        "steadySd": steady_sd,
        "tau63": tau63,
        "t90": t90,
        "tBrake": t_brake,
        "decelFit": decel_fit,
        "vAtOff": v_at_off,
        "stopThr": stop_thr,
        "t_on": t_on,
        "curve": {
            "t_p": t_p, "v_p": v_p,
            "t_b": t_b, "v_b": v_b,
        },
    }


def left_max(a):
    a = np.asarray(a, dtype=float)
    a = a[np.isfinite(a)]
    return float(a.max()) if a.size else 0.0


def _meta_float(meta, key, default):
    try:
        val = float(meta[key])
        return val if math.isfinite(val) else default
    except (KeyError, TypeError, ValueError):
        return default


# ---------------------------------------------------------------------------
# 报告与对比
# ---------------------------------------------------------------------------

def _fmt(x, nd=2):
    if x is None:
        return "—"
    try:
        xf = float(x)
    except (TypeError, ValueError):
        return str(x)
    if not math.isfinite(xf):
        return "—"
    return f"{xf:.{nd}f}"


def _spread(values):
    vals = [v for v in values if v is not None and math.isfinite(v)]
    if len(vals) < 2:
        return None
    lo, hi = min(vals), max(vals)
    mean = sum(vals) / len(vals)
    rel = (hi - lo) / abs(mean) * 100.0 if abs(mean) > 1e-9 else math.nan
    return {"min": lo, "max": hi, "diff": hi - lo, "rel_pct": rel}


def build_report(results, stop_frac, stop_abs):
    lines = []
    lines.append("=" * 78)
    lines.append("电机曲线对比报告（Tune Motor Curve）")
    lines.append("=" * 78)
    lines.append(f"文件数：{len(results)}    制动判据：v <= max({stop_frac:.3f}*vSteady, {stop_abs:.3f} tick/s)")
    lines.append("")

    ok = [r for r in results if r.get("status") == "ok"]
    bad = [r for r in results if r.get("status") != "ok"]

    if bad:
        lines.append("---- 无效 / 需注意的文件 ----")
        for r in bad:
            reason = r.get("reason", "")
            lines.append(f"  [{r.get('status')}] {r.get('file')}  {reason}")
        lines.append("")

    if not ok:
        lines.append("没有可用的有效数据。请确认：编码器线已接到被测电机所在端口的编码器口、")
        lines.append("电机在测试期间确实转动、以及 CSV 来自 `Tune Motor Curve` OpMode。")
        return "\n".join(lines)

    # ---- 总表 ----
    lines.append("---- 指标总表 ----")
    header = (f"{'电机/条件':<24} {'vSteady':>10} {'稳态σ':>8} {'vMax':>9} "
              f"{'tau63':>8} {'t90':>8} {'tBrake':>8} {'decelFit':>10} {'编码器':>8}")
    lines.append(header)
    lines.append("-" * len(header))
    for r in ok:
        lines.append(
            f"{r['label']:<24} {_fmt(r['vSteady']):>10} {_fmt(r['steadySd']):>8} "
            f"{_fmt(r['vMax']):>9} {_fmt(r['tau63'], 4):>8} {_fmt(r['t90'], 4):>8} "
            f"{_fmt(r['tBrake'], 4):>8} {_fmt(r['decelFit'], 1):>10} {r['encoder']:>8}"
        )
    lines.append("单位：vSteady/vMax/稳态σ = tick/s；tau63/t90/tBrake = s；decelFit = tick/s^2")
    lines.append("")

    # ---- 离散程度 ----
    metrics = [
        ("稳态速度 vSteady", "vSteady", "tick/s", 1),
        ("起速 tau63", "tau63", "s", 3),
        ("起速 t90", "t90", "s", 3),
        ("制动时间 tBrake", "tBrake", "s", 3),
        ("制动减速度 decelFit", "decelFit", "tick/s^2", 1),
    ]
    lines.append("---- 多电机离散程度（相对平均值的带宽%） ----")
    lines.append(f"{'指标':<18} {'最小':>10} {'最大':>10} {'差值':>10} {'带宽%':>8}")
    lines.append("-" * 62)
    spreads = {}
    for name, key, unit, nd in metrics:
        sp = _spread([r.get(key) for r in ok])
        if sp is None:
            continue
        spreads[key] = sp
        lines.append(
            f"{name:<18} {sp['min']:>10.{nd}f} {sp['max']:>10.{nd}f} "
            f"{sp['diff']:>10.{nd}f} {sp['rel_pct']:>8.1f}"
        )
    lines.append("")

    # ---- 经验带提示 ----
    lines.append("---- 读数提示（经验带，非通过/不通过标准） ----")
    hints = []
    if spreads.get("vSteady", {}).get("rel_pct", 0) > STEADY_SPREAD_PCT:
        sp = spreads["vSteady"]
        hints.append(
            f"稳态速度相对差 {sp['rel_pct']:.1f}% > {STEADY_SPREAD_PCT:.0f}%：极速明显不一致。"
            f"先查个体电机的机械阻力（齿轮箱、轮轴）、供电接插件与电池线路径；"
            f"再交换电机与端口复测，区分「电机个体」还是「端口/供电」。"
        )
    if spreads.get("t90", {}).get("rel_pct", 0) > RISE_SPREAD_PCT:
        sp = spreads["t90"]
        hints.append(
            f"t90 相对差 {sp['rel_pct']:.1f}% > {RISE_SPREAD_PCT:.0f}%：起速时间明显不同。"
            f"常见于静摩擦 / 转动惯量 / 皮带轮与轴卡滞差异。"
        )
    if spreads.get("tBrake", {}).get("rel_pct", 0) > BRAKE_SPREAD_PCT:
        sp = spreads["tBrake"]
        hints.append(
            f"制动时间相对差 {sp['rel_pct']:.1f}% > {BRAKE_SPREAD_PCT:.0f}%：制动能力不一致，"
            f"与「停车瞬间微偏」直接相关。请再分别用 BRAKE 与 FLOAT 各测一遍作对照。"
        )
    if spreads.get("decelFit", {}).get("rel_pct", 0) > BRAKE_SPREAD_PCT:
        hints.append("制动减速度差异明显：与制动时间一致地指向电机反电动势 / 机械阻力 / 供电差异。")
    if not hints:
        hints.append("各电机在本次测试中的极速、起速、制动指标差异均在经验带内；"
                     "若仍观察到停车微偏，请带载（装车）复测并检查底盘机械对称性（轮径、螺丝、轴卡滞）。")
    lines.extend(("  - " + h) for h in hints)
    lines.append("")
    lines.append("说明：")
    lines.append("  * 每次测试只有一个电机加电；逐一测完 fL / bL / fR / bR 后放入同一目录再跑本脚本。")
    lines.append("  * 稳态窗口在满功率段末尾（由 CSV 注释 steadyWindowSec 决定）。")
    lines.append("  * 悬空（无负载）测的是电机+齿轮箱本身；装车后带载的差异可能更大，建议两种状态各测一次。")
    lines.append("  * 速度符号取绝对值做对比；转向差异不影响本报告的极速/时间指标。")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# 绘图
# ---------------------------------------------------------------------------

def make_plots(results, out_dir):
    ok = [r for r in results if r.get("status") == "ok"]
    if not ok:
        print("[跳过绘图] 没有有效数据")
        return []
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as e:  # matplotlib 缺失时不影响报告
        print(f"[跳过绘图] matplotlib 不可用：{e}")
        return []

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    colors = plt.get_cmap("tab10").colors
    made = []

    def save(fig, name):
        fp = os.path.join(out_dir, name)
        fig.savefig(fp, dpi=150, bbox_inches="tight")
        plt.close(fig)
        made.append(fp)
        print(f"[出图] {fp}")

    def color_of(i):
        return colors[i % len(colors)]

    # 1) 加速曲线叠图
    fig, ax = plt.subplots(figsize=(9, 4))
    for i, r in enumerate(ok):
        c = color_of(i)
        ax.plot(r["curve"]["t_p"], r["curve"]["v_p"], color=c, lw=1.6, label=r["label"])
        if math.isfinite(r["t90"]):
            ax.plot([r["t90"]], [0.9 * r["vSteady"]], "o", color=c, ms=5)
    ax.set_xlabel("加电后时间 (s)")
    ax.set_ylabel("转速 |v| (tick/s)")
    ax.set_title("加速曲线：静止 → 满功率（圆点 = 达到 90% 稳态速度）")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    save(fig, "motor_compare_velocity_accel.png")

    # 2) 制动曲线叠图
    fig, ax = plt.subplots(figsize=(9, 4))
    any_brake = False
    for i, r in enumerate(ok):
        tb = r["curve"]["t_b"]
        if tb.size == 0:
            continue
        any_brake = True
        c = color_of(i)
        ax.plot(tb, r["curve"]["v_b"], color=c, lw=1.6, label=r["label"])
        if math.isfinite(r["tBrake"]):
            ax.plot([r["tBrake"]], [r["stopThr"]], "s", color=c, ms=5)
    if any_brake:
        ax.set_xlabel("断电后时间 (s)")
        ax.set_ylabel("转速 |v| (tick/s)")
        ax.set_title("制动曲线：断电 → 停住（方块 = 降到阈值）")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    else:
        ax.text(0.5, 0.5, "无断电段数据", ha="center", va="center")
    save(fig, "motor_compare_velocity_brake.png")

    # 3) 稳态速度条形对比
    fig, ax = plt.subplots(figsize=(9, 4))
    xs = np.arange(len(ok))
    vals = [r["vSteady"] for r in ok]
    errs = [r["steadySd"] if math.isfinite(r["steadySd"]) else 0.0 for r in ok]
    bars = ax.bar(xs, vals, yerr=errs, capsize=4, color=[color_of(i) for i in range(len(ok))])
    for x, v in zip(xs, vals):
        ax.text(x, v, f"{v:.1f}", ha="center", va="bottom", fontsize=8)
    ax.set_xticks(xs)
    ax.set_xticklabels([r["label"] for r in ok], rotation=15, ha="right", fontsize=8)
    ax.set_ylabel("稳态速度 (tick/s)")
    ax.set_title("稳态速度对比（误差条 = 稳态窗口标准差）")
    ax.grid(axis="y", alpha=0.3)
    sp = _spread(vals)
    if sp:
        ax.text(0.01, 0.98, f"带宽 = {sp['rel_pct']:.1f}%", transform=ax.transAxes,
                va="top", fontsize=8)
    save(fig, "motor_compare_steady_speed.png")

    # 4) 起速时间分组条形
    fig, ax = plt.subplots(figsize=(9, 4))
    x = np.arange(len(ok))
    w = 0.38
    tau = [r["tau63"] if math.isfinite(r["tau63"]) else 0.0 for r in ok]
    t90 = [r["t90"] if math.isfinite(r["t90"]) else 0.0 for r in ok]
    b1 = ax.bar(x - w / 2, tau, w, label="tau63")
    b2 = ax.bar(x + w / 2, t90, w, label="t90")
    for bars, arr in ((b1, [r["tau63"] for r in ok]), (b2, [r["t90"] for r in ok])):
        for bar, v in zip(bars, arr):
            ax.text(bar.get_x() + bar.get_width() / 2, bar.get_height(), _fmt(v, 3),
                    ha="center", va="bottom", fontsize=7)
    ax.set_xticks(x)
    ax.set_xticklabels([r["label"] for r in ok], rotation=15, ha="right", fontsize=8)
    ax.set_ylabel("加电后时间 (s)")
    ax.set_title("起速时间对比（tau63 = 稳态的 63.2%，t90 = 稳态的 90%）")
    ax.grid(axis="y", alpha=0.3)
    ax.legend(fontsize=8)
    save(fig, "motor_compare_rise_time.png")

    # 5) 制动时间条形
    fig, ax = plt.subplots(figsize=(9, 4))
    tb = [r["tBrake"] if math.isfinite(r["tBrake"]) else 0.0 for r in ok]
    bars = ax.bar(x, tb, color=[color_of(i) for i in range(len(ok))])
    for bar, r in zip(bars, ok):
        txt = f"{bar.get_height():.3f}" if math.isfinite(r["tBrake"]) else "未停住/无数据"
        ax.text(bar.get_x() + bar.get_width() / 2, bar.get_height(), txt,
                ha="center", va="bottom", fontsize=7)
    ax.set_xticks(x)
    ax.set_xticklabels([r["label"] for r in ok], rotation=15, ha="right", fontsize=8)
    ax.set_ylabel("断电到停住时间 (s)")
    ax.set_title("制动时间对比（降到 max(5%·vSteady, 1 tick/s)）")
    ax.grid(axis="y", alpha=0.3)
    save(fig, "motor_compare_brake_time.png")

    # 6) 制动减速度条形
    fig, ax = plt.subplots(figsize=(9, 4))
    dd = [r["decelFit"] if math.isfinite(r["decelFit"]) else 0.0 for r in ok]
    bars = ax.bar(x, dd, color=[color_of(i) for i in range(len(ok))])
    for bar, v in zip(bars, dd):
        ax.text(bar.get_x() + bar.get_width() / 2, bar.get_height(), f"{v:.0f}",
                ha="center", va="bottom", fontsize=7)
    ax.set_xticks(x)
    ax.set_xticklabels([r["label"] for r in ok], rotation=15, ha="right", fontsize=8)
    ax.set_ylabel("减速度 (tick/s²)")
    ax.set_title("制动减速段线性拟合（decelFit，越大制动越狠）")
    ax.grid(axis="y", alpha=0.3)
    save(fig, "motor_compare_decel.png")

    # 7) 归一化加速曲线
    fig, ax = plt.subplots(figsize=(9, 4))
    for i, r in enumerate(ok):
        if r["vSteady"] <= 0:
            continue
        ax.plot(r["curve"]["t_p"], r["curve"]["v_p"] / r["vSteady"],
                color=color_of(i), lw=1.6, label=r["label"])
    ax.axhline(0.632, color="gray", ls=":", lw=1)
    ax.axhline(0.90, color="gray", ls="--", lw=1)
    ax.set_xlabel("加电后时间 (s)")
    ax.set_ylabel("v / vSteady")
    ax.set_title("归一化加速曲线（看起速形状，不受极速大小影响）")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    save(fig, "motor_compare_normalized_accel.png")

    # 8) 归一化制动曲线
    fig, ax = plt.subplots(figsize=(9, 4))
    drew = False
    for i, r in enumerate(ok):
        tb = r["curve"]["t_b"]
        if tb.size == 0 or not (r["vAtOff"] > 0):
            continue
        drew = True
        ax.plot(tb, r["curve"]["v_b"] / r["vAtOff"],
                color=color_of(i), lw=1.6, label=r["label"])
    if drew:
        ax.set_xlabel("断电后时间 (s)")
        ax.set_ylabel("v / vAtOff")
        ax.set_title("归一化制动曲线（看制动形状，不受断电瞬间速度大小影响）")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    else:
        ax.text(0.5, 0.5, "无断电段数据", ha="center", va="center")
    save(fig, "motor_compare_normalized_brake.png")

    return made


# ---------------------------------------------------------------------------
# 入口
# ---------------------------------------------------------------------------

def dedupe_labels(results):
    """同名（同一电机测了多次）时给图例/表格标签加序号，避免叠图时无法区分。"""
    seen = {}
    for r in results:
        base = r.get("label") or r.get("file", "?")
        seen[base] = seen.get(base, 0) + 1
        if seen[base] > 1:
            r["label"] = f"{base} #{seen[base]}"


def main(argv=None):
    ap = argparse.ArgumentParser(description="Analyze motor speed-curve CSV(s) from Tune Motor Curve.")
    ap.add_argument("inputs", nargs="+", help="CSV file(s) or directory(ies)")
    ap.add_argument("--out", default=None, help="output dir (default: first input's dir or '.')")
    ap.add_argument("--no-plot", action="store_true", help="report only, no PNGs")
    ap.add_argument("--stop-frac", type=float, default=0.05,
                    help="brake criterion: v <= stop_frac * vSteady (default 0.05)")
    ap.add_argument("--stop-abs", type=float, default=1.0,
                    help="absolute floor for brake criterion, tick/s (default 1.0)")
    args = ap.parse_args(argv)

    files = iter_inputs(args.inputs)
    if not files:
        print("没有找到 CSV 文件。")
        return 1

    results = []
    n_skipped = 0
    for f in files:
        data = read_motor_csv(f)
        if data is None:
            print(f"[跳过] 不是 Motor Curve CSV（需要 t 与 velocity 列）：{f}")
            n_skipped += 1
            continue
        r = analyze_one(data, stop_frac=args.stop_frac, stop_abs=args.stop_abs)
        results.append(r)

    if not results:
        print("输入里没有可分析的 Motor Curve CSV。")
        return 1

    dedupe_labels(results)

    out_dir = args.out
    if out_dir is None:
        first = args.inputs[0]
        out_dir = first if os.path.isdir(first) else os.path.dirname(os.path.abspath(first))
    out_dir = out_dir or "."
    os.makedirs(out_dir, exist_ok=True)

    report = build_report(results, args.stop_frac, args.stop_abs)
    print(report)
    report_path = os.path.join(out_dir, "motor_compare_report.txt")
    with open(report_path, "w", encoding="utf-8") as fh:
        fh.write(report + "\n")
    print(f"[报告] {report_path}")

    if not args.no_plot:
        make_plots(results, out_dir)

    print(f"完成：{len(results)} 个文件，跳过 {n_skipped} 个非 Motor Curve CSV。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
