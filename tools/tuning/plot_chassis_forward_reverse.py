#!/usr/bin/env python3
"""底盘四电机正/反转对比与 trim 标定绘图。

输入：若干份 ChassisMotorTester Dashboard Logging CSV（含 +duty 与 -duty 测试）。
输出：
  * 每台电机一张正/反转对比图：<motor>_forward_reverse.png
  * 一张四电机正/反转对比 + trim 标定图：compare_4motors_forward_reverse.png
  * bL 有两组测试数据时另出一张：bL_two_tests_compare.png
  * 终端打印各方向统计、trim 表（控制台不依赖中文编码）

方向约定（与生产 MecanumDrive 的 setDirection 对齐）：
  测试器不调用 setDirection，生产驱动 fL/bR/fR = REVERSE、bL = FORWARD，
  所以“轮子沿车体前进方向滚动（正转 / 轮速指令 > 0）”对应的测试器占空比：
      fL = -1, fR = -1, bL = +1, bR = -1
  反转（轮速指令 < 0）对应相反占空比。

trim 基准取全部 8 组中的最慢者（正反向同一基准），保证：
  * 同方向四轮一致；
  * 平移时部分轮正转、部分轮反转，正/反转绝对速度也一致。

用法：
    python tools/tuning/plot_chassis_forward_reverse.py --outdir doc/chassis_motor \
        <fL.csv> <bL_1.csv> <bL_2.csv> <bR.csv> <fR.csv>
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
from dataclasses import dataclass, field

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MOTOR_ORDER = ["fL", "fR", "bL", "bR"]
MOTOR_COLORS = {
    "fL": "#d62728",
    "fR": "#1f77b4",
    "bL": "#2ca02c",
    "bR": "#9467bd",
}
DIR_COLORS = {"forward": "#f58518", "reverse": "#4c78a8"}
DIR_NAMES = {
    "forward": "正转（车体前进滚向）",
    "reverse": "反转（车体后退滚向）",
}
# 测试器 duty 符号 -> 轮子沿车体前进方向滚动（见文件头方向约定）
FORWARD_TEST_DUTY = {"fL": -1.0, "fR": -1.0, "bL": 1.0, "bR": -1.0}

KEY = {
    "run": "chassisMotor run",
    "phase": "chassisMotor phase",
    "motor": "chassisMotor motor",
    "t": "chassisMotor t",
    "duty": "chassisMotor duty",
    "velocity": "chassisMotor velocity",
    "current": "chassisMotor current",
    "maxV": "chassisMotor maxV",
    "tRise": "chassisMotor tRise",
    "tStop": "chassisMotor tStop",
    "cutT": "chassisMotor cutT",
}


def _num(row: dict, name: str):
    s = (row.get(name) or "").strip()
    if s == "":
        return None
    try:
        return float(s)
    except ValueError:
        return None


@dataclass
class Run:
    source: str
    motor: str
    run_id: str
    duty: float = float("nan")
    t: list = field(default_factory=list)
    phase: list = field(default_factory=list)
    velocity: list = field(default_factory=list)
    current: list = field(default_factory=list)
    summary: dict = field(default_factory=dict)
    direction: str = ""

    @property
    def max_abs_v(self) -> float:
        return max((abs(v) for v in self.velocity), default=0.0)

    @property
    def cut_t(self) -> float:
        c = self.summary.get("cutT")
        if c is not None and not math.isnan(c):
            return c
        spin = [t for t, p in zip(self.t, self.phase) if p == 1]
        return spin[-1] if spin else float("nan")


def derive_summary(r: Run, rise_frac: float = 0.90, stop_vel: float = 20.0) -> dict:
    spin = [(t, abs(v)) for t, p, v in zip(r.t, r.phase, r.velocity) if p == 1]
    coast = [(t, abs(v)) for t, p, v in zip(r.t, r.phase, r.velocity) if p == 2]
    out = {"maxV": float("nan"), "tRise": float("nan"), "tStop": float("nan"), "cutT": float("nan")}
    if not spin:
        return out
    maxv = max(v for _, v in spin)
    out["maxV"] = maxv
    target = maxv * rise_frac
    t_prev, v_prev = spin[0][0], spin[0][1]
    if target > 0 and v_prev >= target:
        out["tRise"] = t_prev
    else:
        for t, v in spin[1:]:
            if v >= target:
                dv = v - v_prev
                out["tRise"] = t if dv <= 1e-9 else t_prev + (target - v_prev) / dv * (t - t_prev)
                break
            t_prev, v_prev = t, v
    if coast:
        cut_t = spin[-1][0]
        out["cutT"] = cut_t
        for t, v in coast:
            if v <= stop_vel:
                out["tStop"] = t - cut_t
                break
    return out


def parse_file(path: str) -> list:
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    runs = {}
    for row in rows:
        motor = (row.get(KEY["motor"]) or "").strip()
        if not motor:
            continue
        run_id = (row.get(KEY["run"]) or "").strip()
        key = (run_id, motor)
        r = runs.get(key)
        if r is None:
            duty = _num(row, KEY["duty"])
            r = Run(source=os.path.basename(path), motor=motor, run_id=run_id,
                    duty=float("nan") if duty is None else duty)
            runs[key] = r
        t = _num(row, KEY["t"])
        if t is None:
            continue
        r.t.append(t)
        r.phase.append(int(_num(row, KEY["phase"]) or 0))
        r.velocity.append(_num(row, KEY["velocity"]) or 0.0)
        cur = _num(row, KEY["current"])
        r.current.append(float("nan") if cur is None else cur)
        if math.isnan(r.duty):
            d = _num(row, KEY["duty"])
            if d is not None:
                r.duty = d
        for k in ("maxV", "tRise", "tStop", "cutT"):
            v = _num(row, KEY[k])
            if v is not None:
                r.summary[k] = v

    out = []
    for r in runs.values():
        order = np.argsort(r.t)
        r.t = list(np.asarray(r.t, dtype=float)[order])
        r.phase = list(np.asarray(r.phase)[order])
        r.velocity = list(np.asarray(r.velocity, dtype=float)[order])
        r.current = list(np.asarray(r.current, dtype=float)[order])
        if not r.summary or r.summary.get("maxV") is None:
            r.summary = derive_summary(r)
        if r.motor in FORWARD_TEST_DUTY and not math.isnan(r.duty) and abs(r.duty) > 0.5:
            is_fwd = math.copysign(1.0, r.duty) == math.copysign(1.0, FORWARD_TEST_DUTY[r.motor])
            r.direction = "forward" if is_fwd else "reverse"
        out.append(r)
    return out


def stats(values) -> dict:
    a = np.asarray([v for v in values
                    if v is not None and not (isinstance(v, float) and math.isnan(v))], dtype=float)
    if a.size == 0:
        return {"n": 0, "mean": float("nan"), "sd": float("nan"), "min": float("nan"), "max": float("nan")}
    return {"n": int(a.size), "mean": float(a.mean()),
            "sd": float(a.std(ddof=1)) if a.size > 1 else 0.0,
            "min": float(a.min()), "max": float(a.max())}


def steady_current(r: Run) -> float:
    cut = r.cut_t
    hi = (cut - 0.1) if not math.isnan(cut) else (r.t[-1] if r.t else 0.0)
    vals = [c for t, c in zip(r.t, r.current) if 0.5 <= t <= hi and not math.isnan(c)]
    return float(np.mean(vals)) if vals else float("nan")


def welch_p(a, b) -> float:
    """Welch t 检验双侧 p 值（无 scipy）。"""
    def mean(x):
        return sum(x) / len(x)

    def var(x):
        m = mean(x)
        return sum((v - m) ** 2 for v in x) / (len(x) - 1)

    def betacf(aa, bb, x):
        maxit, eps, fpmin = 200, 3e-12, 1e-300
        qab, qap, qam = aa + bb, aa + 1.0, aa - 1.0
        c, d = 1.0, 1.0 - qab * x / qap
        if abs(d) < fpmin:
            d = fpmin
        d = 1.0 / d
        h = d
        for m in range(1, maxit + 1):
            m2 = 2 * m
            aa2 = m * (bb - m) * x / ((qam + m2) * (aa + m2))
            d = 1.0 + aa2 * d
            if abs(d) < fpmin:
                d = fpmin
            c = 1.0 + aa2 / c
            if abs(c) < fpmin:
                c = fpmin
            d = 1.0 / d
            h *= d * c
            aa2 = -(aa + m) * (qab + m) * x / ((aa + m2) * (qap + m2))
            d = 1.0 + aa2 * d
            if abs(d) < fpmin:
                d = fpmin
            c = 1.0 + aa2 / c
            if abs(c) < fpmin:
                c = fpmin
            d = 1.0 / d
            de = d * c
            h *= de
            if abs(de - 1.0) < eps:
                break
        return h

    def betai(aa, bb, x):
        if x <= 0:
            return 0.0
        if x >= 1:
            return 1.0
        bt = math.exp(math.lgamma(aa + bb) - math.lgamma(aa) - math.lgamma(bb)
                      + aa * math.log(x) + bb * math.log(1 - x))
        if x < (aa + 1) / (aa + bb + 2):
            return bt * betacf(aa, bb, x) / aa
        return 1.0 - bt * betacf(bb, aa, 1 - x) / bb

    va, vb = var(a), var(b)
    se = math.sqrt(va / len(a) + vb / len(b))
    if se == 0:
        return 1.0
    t = (mean(a) - mean(b)) / se
    df = (va / len(a) + vb / len(b)) ** 2 / (
        (va / len(a)) ** 2 / (len(a) - 1) + (vb / len(b)) ** 2 / (len(b) - 1))
    x = df / (df + t * t)
    return float(betai(df / 2.0, 0.5, x))


def setup_cn_font():
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Arial Unicode MS", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def style_axes(ax, xlabel=None, ylabel=None, title=None):
    ax.grid(True, color="#e0e0e0", linewidth=0.8, zorder=0)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    if xlabel:
        ax.set_xlabel(xlabel)
    if ylabel:
        ax.set_ylabel(ylabel)
    if title:
        ax.set_title(title, fontsize=12, fontweight="bold")


def value_curves(runs, grid, prop):
    ys = []
    for r in runs:
        vals = np.abs(np.asarray(r.velocity, dtype=float)) if prop == "velocity" else np.asarray(r.current, dtype=float)
        vals = np.nan_to_num(vals, nan=0.0)
        ys.append(np.interp(grid, r.t, vals))
    return np.asarray(ys)


def mean_band(runs, grid, prop):
    arr = value_curves(runs, grid, prop)
    return arr.mean(axis=0), arr.min(axis=0), arr.max(axis=0)


def _grid_for(runs, points=500):
    t_end = min(r.t[-1] for r in runs if r.t)
    return np.linspace(0.0, t_end, points)


def plot_single_motor(motor: str, runs: list, outdir: str, trims: dict):
    fwd = [r for r in runs if r.direction == "forward"]
    rev = [r for r in runs if r.direction == "reverse"]
    if not fwd or not rev:
        return None

    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.3), dpi=130)
    fig.patch.set_facecolor("white")
    ax_v, ax_i = axes[0][0], axes[0][1]
    ax_max, ax_time = axes[1][0], axes[1][1]
    grid = _grid_for(fwd + rev)
    cut = float(np.median([r.cut_t for r in fwd + rev if not math.isnan(r.cut_t)]))

    for direction, rs in (("forward", fwd), ("reverse", rev)):
        color = DIR_COLORS[direction]
        mean_v, lo_v, hi_v = mean_band(rs, grid, "velocity")
        mean_i, lo_i, hi_i = mean_band(rs, grid, "current")
        mv = stats([r.summary.get("maxV") for r in rs])
        label_v = f"{DIR_NAMES[direction]}  n={len(rs)}  maxV={mv['mean']:.0f}±{mv['sd']:.0f}"
        ax_v.fill_between(grid, lo_v, hi_v, color=color, alpha=0.13, linewidth=0)
        ax_v.plot(grid, mean_v, color=color, linewidth=2.0, label=label_v)
        ax_i.fill_between(grid, lo_i, hi_i, color=color, alpha=0.13, linewidth=0)
        ax_i.plot(grid, mean_i, color=color, linewidth=2.0, label=f"{DIR_NAMES[direction]}  n={len(rs)}")

    for ax in (ax_v, ax_i):
        ax.axvline(cut, color="#444444", linestyle="--", linewidth=1.1, alpha=0.8)
        ax.set_xlim(left=0)
    ax_v.text(cut + 0.02, 0.97, f"撤电≈{cut:.2f}s", transform=ax_v.get_xaxis_transform(),
              fontsize=9, color="#333333", va="top")
    style_axes(ax_v, "时间 t (s)", "|速度| (tick/s)", f"(a) {motor} 速度：正转 vs 反转")
    style_axes(ax_i, "时间 t (s)", "电流 (A)", f"(b) {motor} 电流：正转 vs 反转")
    ax_v.legend(fontsize=8.6, loc="lower left", framealpha=0.92)
    ax_i.legend(fontsize=8.6, loc="upper right", framealpha=0.92)

    # (c) maxV bars
    xs = [0, 1]
    means = [stats([r.summary.get("maxV") for r in rs])["mean"] for rs in (fwd, rev)]
    sds = [stats([r.summary.get("maxV") for r in rs])["sd"] for rs in (fwd, rev)]
    bars = ax_max.bar(xs, means, yerr=sds, capsize=5, width=0.55,
                      color=[DIR_COLORS["forward"], DIR_COLORS["reverse"]], alpha=0.9, zorder=3,
                      error_kw={"ecolor": "#333333", "elinewidth": 1.2})
    for i, (rs, c) in enumerate(((fwd, DIR_COLORS["forward"]), (rev, DIR_COLORS["reverse"]))):
        vals = [r.summary.get("maxV") for r in rs]
        jit = np.linspace(-0.10, 0.10, len(vals)) if len(vals) > 1 else np.zeros(1)
        ax_max.scatter(np.full(len(vals), xs[i]) + jit, vals, s=20, color="#222222", zorder=4)
    for i, m in enumerate(means):
        ax_max.text(xs[i], m + sds[i] + 35, f"{m:.0f}±{sds[i]:.0f}", ha="center", va="bottom", fontsize=9.2)
    ax_max.set_xticks(xs)
    ax_max.set_xticklabels(["正转", "反转"])
    ax_max.set_ylim(0, 3300)
    style_axes(ax_max, "方向", "最大 |速度| (tick/s)",
               f"(c) {motor} 最大速度（正转 trim={trims['forward'][motor]:.4f}，反转 trim={trims['reverse'][motor]:.4f}）")

    # (d) tRise / tStop grouped bars
    x = np.array([0.0, 1.0])
    w = 0.36
    tr = [stats([r.summary.get("tRise") for r in rs]) for rs in (fwd, rev)]
    ts = [stats([r.summary.get("tStop") for r in rs]) for rs in (fwd, rev)]
    ax_time.bar(x - w / 2, [s["mean"] for s in tr], yerr=[s["sd"] for s in tr], capsize=3, width=w,
                color="#4c78a8", alpha=0.9, label="起速时间 tRise (90% maxV)", zorder=3,
                error_kw={"ecolor": "#333333", "elinewidth": 1.1})
    ax_time.bar(x + w / 2, [s["mean"] for s in ts], yerr=[s["sd"] for s in ts], capsize=3, width=w,
                color="#f58518", alpha=0.9, label="停止时间 tStop（撤电→≤20 tick/s）", zorder=3,
                error_kw={"ecolor": "#333333", "elinewidth": 1.1})
    for i in range(2):
        ax_time.text(x[i] - w / 2, tr[i]["mean"] + tr[i]["sd"] + 0.004, f"{tr[i]['mean']:.3f}",
                     ha="center", va="bottom", fontsize=8.6)
        ax_time.text(x[i] + w / 2, ts[i]["mean"] + ts[i]["sd"] + 0.004, f"{ts[i]['mean']:.3f}",
                     ha="center", va="bottom", fontsize=8.6)
    ax_time.set_xticks(x)
    ax_time.set_xticklabels(["正转", "反转"])
    ax_time.set_ylim(0, max(0.21, max(s["mean"] + s["sd"] for s in tr + ts) * 1.25))
    style_axes(ax_time, "方向", "时间 (s)", f"(d) {motor} 起速/停止时间")
    ax_time.legend(fontsize=8.5, loc="upper right", framealpha=0.9)

    duty_f = FORWARD_TEST_DUTY[motor]
    fig.suptitle(f"{motor} 电机 正转 vs 反转对比（正转=车体前进方向滚动）",
                 fontsize=14.5, fontweight="bold", y=0.985)
    fig.text(0.5, 0.935,
             f"BRAKE，duty=±1，满占空比 1.5s 后撤电，stop≤20 tick/s；正转 n={len(fwd)}，反转 n={len(rev)}；"
             f"阴影=最小–最大，曲线=均值",
             ha="center", fontsize=9.5, color="#444444")
    fig.text(0.012, 0.012,
             f"测试器占空比：{motor} 正转 duty={duty_f:+.0f}，反转 duty={-duty_f:+.0f}"
             f"（生产驱动方向 fL/BR/FR=REVERSE、bL=FORWARD）；图中速度取 |v|。原始采样约 22ms/帧。",
             fontsize=8.6, color="#555555", ha="left", va="bottom")
    fig.tight_layout(rect=(0, 0.04, 1, 0.92))
    path = os.path.join(outdir, f"{motor}_forward_reverse.png")
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def plot_compare(all_runs: dict, trims: dict, outdir: str):
    fig, axes = plt.subplots(2, 2, figsize=(15, 9.8), dpi=130)
    fig.patch.set_facecolor("white")
    ax_f, ax_r = axes[0][0], axes[0][1]
    ax_bar, ax_trim = axes[1][0], axes[1][1]

    motors = [m for m in MOTOR_ORDER if m in all_runs]
    all_list = [r for m in motors for r in all_runs[m]]
    grid = _grid_for(all_list, 550)
    cut = float(np.median([r.cut_t for r in all_list if not math.isnan(r.cut_t)]))

    for ax, direction, letter in ((ax_f, "forward", "a"), (ax_r, "reverse", "b")):
        for m in motors:
            rs = [r for r in all_runs[m] if r.direction == direction]
            if not rs:
                continue
            mean_v, lo_v, hi_v = mean_band(rs, grid, "velocity")
            mv = stats([r.summary.get("maxV") for r in rs])
            ax.fill_between(grid, lo_v, hi_v, color=MOTOR_COLORS[m], alpha=0.09, linewidth=0)
            ax.plot(grid, mean_v, color=MOTOR_COLORS[m], linewidth=2.0,
                    label=f"{m}  maxV={mv['mean']:.0f} (n={len(rs)})")
        ax.axvline(cut, color="#444444", linestyle="--", linewidth=1.1, alpha=0.8)
        ax.set_xlim(left=0)
        ax.set_ylim(0, 3350)
        style_axes(ax, "时间 t (s)", "|速度| (tick/s)",
                   f"({letter}) {DIR_NAMES[direction]}：四轮速度均值（阴影=最小–最大）")
        ax.legend(fontsize=8.6, loc="lower left", framealpha=0.92)
    ax_f.text(cut + 0.02, 0.97, f"撤电≈{cut:.2f}s", transform=ax_f.get_xaxis_transform(),
              fontsize=9, color="#333333", va="top")

    x = np.arange(len(motors))
    w = 0.36
    for offset, direction in ((-w / 2, "forward"), (w / 2, "reverse")):
        means, sds = [], []
        for m in motors:
            rs = [r for r in all_runs[m] if r.direction == direction]
            s = stats([r.summary.get("maxV") for r in rs])
            means.append(s["mean"])
            sds.append(s["sd"])
        bars = ax_bar.bar(x + offset, means, yerr=sds, capsize=3, width=w,
                          color=DIR_COLORS[direction], alpha=0.88, zorder=3,
                          label="正转" if direction == "forward" else "反转",
                          error_kw={"ecolor": "#333333", "elinewidth": 1.1})
        for i, m in enumerate(motors):
            rs = [r for r in all_runs[m] if r.direction == direction]
            vals = [r.summary.get("maxV") for r in rs]
            jit = np.linspace(-0.10, 0.10, len(vals)) if len(vals) > 1 else np.zeros(1)
            ax_bar.scatter(np.full(len(vals), x[i] + offset) + jit, vals, s=14, color="#222222", zorder=4)
            ax_bar.text(x[i] + offset, means[i] + sds[i] + 35, f"{means[i]:.0f}",
                        ha="center", va="bottom", fontsize=8.4)
    ax_bar.set_xticks(x)
    ax_bar.set_xticklabels(motors)
    ax_bar.set_ylim(0, 3400)
    style_axes(ax_bar, "电机", "最大 |速度| (tick/s)",
               "(c) 四轮正/反转最大速度（柱=均值，误差棒=±SD，点=单次）")
    ax_bar.legend(fontsize=8.8, loc="upper right", framealpha=0.9)

    fw = [trims["forward"][m] for m in motors]
    rw = [trims["reverse"][m] for m in motors]
    ax_trim.bar(x - w / 2, fw, width=w, color=DIR_COLORS["forward"], alpha=0.9, label="正向 trim", zorder=3)
    ax_trim.bar(x + w / 2, rw, width=w, color=DIR_COLORS["reverse"], alpha=0.9, label="反向 trim", zorder=3)
    for i, m in enumerate(motors):
        ax_trim.text(x[i] - w / 2, fw[i] + 0.0025, f"{fw[i]:.4f}", ha="center", va="bottom", fontsize=8.4)
        ax_trim.text(x[i] + w / 2, rw[i] + 0.0025, f"{rw[i]:.4f}", ha="center", va="bottom", fontsize=8.4)
    ax_trim.axhline(1.0, color="#555555", linestyle=":", linewidth=1.1)
    lo = min(min(fw), min(rw))
    ax_trim.set_ylim(max(0.0, lo - 0.04), 1.035)
    ax_trim.set_xticks(x)
    ax_trim.set_xticklabels(motors)
    style_axes(ax_trim, "电机", "trim 系数", "(d) 标定 trim（基准=8 组最慢 fL 正转 2770 tick/s）")
    ax_trim.legend(fontsize=8.8, loc="lower right", framealpha=0.9)

    fig.suptitle("19725 底盘四电机 正转 vs 反转对比与 trim 标定（BRAKE，duty=±1，满占空比 1.5s）",
                 fontsize=14.5, fontweight="bold", y=0.985)
    fig.text(0.012, 0.012,
             "正转 = 轮速指令为正（车体前进方向滚动）：测试器占空比 fL −1、fR −1、bL +1、bR −1；反转相反。"
             "速度取 |v|。fL/fR/bR 各 4 次/方向，bL 两组共 9 次/方向（已合并）。trim 基准 2770 tick/s。",
             fontsize=8.5, color="#555555", ha="left", va="bottom")
    fig.tight_layout(rect=(0, 0.04, 1, 0.955))
    path = os.path.join(outdir, "compare_4motors_forward_reverse.png")
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def plot_compare_times(all_runs: dict, outdir: str):
    """四电机 tRise / tStop 对比（正转、反转各两个面板）。"""
    motors = [m for m in MOTOR_ORDER if m in all_runs]
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.0), dpi=130)
    fig.patch.set_facecolor("white")
    panels = [
        ("forward", "tRise", "起速时间 tRise（90% maxV）", "(a) 正转 起速时间"),
        ("forward", "tStop", "停止时间 tStop（撤电→≤20 tick/s）", "(b) 正转 停止时间"),
        ("reverse", "tRise", "起速时间 tRise（90% maxV）", "(c) 反转 起速时间"),
        ("reverse", "tStop", "停止时间 tStop（撤电→≤20 tick/s）", "(d) 反转 停止时间"),
    ]
    x = np.arange(len(motors))
    for ax, (direction, key, ylabel, title) in zip(axes.flat, panels):
        means, sds = [], []
        for i, m in enumerate(motors):
            rs = [r for r in all_runs[m] if r.direction == direction]
            s = stats([r.summary.get(key) for r in rs])
            means.append(s["mean"])
            sds.append(s["sd"])
            vals = [r.summary.get(key) for r in rs]
            jit = np.linspace(-0.10, 0.10, len(vals)) if len(vals) > 1 else np.zeros(1)
            ax.scatter(np.full(len(vals), x[i]) + jit, vals, s=18, color="#222222", zorder=4)
        ax.bar(x, means, yerr=sds, capsize=4, width=0.58,
               color=[MOTOR_COLORS[m] for m in motors], alpha=0.88, zorder=3,
               error_kw={"ecolor": "#333333", "elinewidth": 1.2})
        for i, (mean_v, sd_v) in enumerate(zip(means, sds)):
            ax.text(x[i], mean_v + sd_v + 0.004, f"{mean_v:.3f}", ha="center", va="bottom", fontsize=9)
        ax.set_xticks(x)
        ax.set_xticklabels(motors)
        ax.set_ylim(0, 0.21)
        style_axes(ax, "电机", ylabel, title)

    fig.suptitle("19725 底盘四电机 起速时间与停转时间对比（BRAKE，duty=±1，满占空比 1.5s）",
                 fontsize=14.5, fontweight="bold", y=0.985)
    fig.text(0.012, 0.012,
             "柱=均值，误差棒=±SD，点=单次；bL 合并两组共 9 次/方向，fL/fR/bR 各 4 次/方向；"
             "正/反转方向定义同前（测试器占空比 fL/FR/BR 正转 −1、bL 正转 +1）。",
             fontsize=8.5, color="#555555", ha="left", va="bottom")
    fig.tight_layout(rect=(0, 0.04, 1, 0.955))
    path = os.path.join(outdir, "compare_4motors_rise_stop.png")
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def plot_bL_two_tests(bL_runs: list, outdir: str):
    sources = []
    for r in bL_runs:
        if r.source not in sources:
            sources.append(r.source)
    if len(sources) < 2:
        return None
    # 用文件名中的时间部分作短标签
    labels = []
    for s in sources:
        stem = os.path.splitext(s)[0]
        labels.append(stem.split(" ")[-1] if " " in stem else stem)
    metrics = [
        ("maxV", "最大速度 maxV (tick/s)", "maxV", 1.0, "maxV (tick/s)"),
        ("tRise", "起速时间 tRise (s)", "tRise", 1.0, "tRise (s)"),
        ("tStop", "停止时间 tStop (s)", "tStop", 1.0, "tStop (s)"),
        ("steady", "稳态电流 (A)", None, 1.0, "电流 (A)"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.2), dpi=130)
    fig.patch.set_facecolor("white")
    for ax, (key, title, skey, scale, ylabel) in zip(axes.flat, metrics):
        x = np.arange(len(sources))
        w = 0.36
        for offset, direction in ((-w / 2, "forward"), (w / 2, "reverse")):
            means, sds = [], []
            for src in sources:
                rs = [r for r in bL_runs if r.source == src and r.direction == direction]
                if key == "steady":
                    vals = [steady_current(r) for r in rs]
                else:
                    vals = [r.summary.get(key) for r in rs]
                s = stats(vals)
                means.append(s["mean"])
                sds.append(s["sd"])
                jit = np.linspace(-0.08, 0.08, len(vals)) if len(vals) > 1 else np.zeros(1)
                ax.scatter(np.full(len(vals), x[sources.index(src)] + offset) + jit, vals,
                           s=16, color="#222222", zorder=4)
            ax.bar(x + offset, means, yerr=sds, capsize=3, width=w,
                   color=DIR_COLORS[direction], alpha=0.88, zorder=3,
                   label="正转" if direction == "forward" else "反转",
                   error_kw={"ecolor": "#333333", "elinewidth": 1.1})
            for i, (m, sd) in enumerate(zip(means, sds)):
                fmt = ".0f" if key == "maxV" else ".3f" if key in ("tRise", "tStop") else ".2f"
                ax.text(x[i] + offset, m + sd * scale + (max(0.002, 0.01 * max(means))), format(m, fmt),
                        ha="center", va="bottom", fontsize=8.2)
        ax.set_xticks(x)
        ax.set_xticklabels(labels)
        style_axes(ax, "测试文件时间", ylabel, title)
        ax.legend(fontsize=8.5, loc="upper right", framealpha=0.9)
        ymax = ax.get_ylim()[1]
        ax.set_ylim(0, ymax * 1.12)

    fig.suptitle("bL 两次测试数据对比（每次：正转 4–5 次、反转 4–5 次）",
                 fontsize=14.5, fontweight="bold", y=0.985)
    fig.text(0.012, 0.012,
             "速度差异不显著（maxV：正转 p≈0.06，反转 p≈0.19），trim 计算合并两次全部 9 次/方向；"
             "tRise 反转存在约 8.5ms 差异（不影响 trim）。柱=均值，误差棒=±SD，点=单次。",
             fontsize=8.5, color="#555555", ha="left", va="bottom")
    fig.tight_layout(rect=(0, 0.04, 1, 0.955))
    path = os.path.join(outdir, "bL_two_tests_compare.png")
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+", help="ChassisMotorTester Dashboard Logging CSV 文件")
    ap.add_argument("--outdir", default="doc/chassis_motor", help="输出目录")
    args = ap.parse_args(argv)
    setup_cn_font()
    os.makedirs(args.outdir, exist_ok=True)

    all_runs = {}
    for path in args.csv:
        for r in parse_file(path):
            if r.direction == "" or r.max_abs_v <= 100 or len(r.t) < 3:
                print(f"skip invalid run: {os.path.basename(path)} run#{r.run_id} {r.motor} "
                      f"duty={r.duty} max|v|={r.max_abs_v:.0f}")
                continue
            all_runs.setdefault(r.motor, []).append(r)

    missing = [m for m in MOTOR_ORDER if m not in all_runs]
    if missing:
        print("缺少有效 run:", ", ".join(missing), file=sys.stderr)
        return 1

    for m in MOTOR_ORDER:
        for direction in ("forward", "reverse"):
            rs = [r for r in all_runs[m] if r.direction == direction]
            s = stats([r.summary.get("maxV") for r in rs])
            tr = stats([r.summary.get("tRise") for r in rs])
            ts = stats([r.summary.get("tStop") for r in rs])
            print(f"{m:2s} {direction:7s} n={s['n']:2d}  maxV={s['mean']:7.1f}±{s['sd']:4.1f}  "
                  f"tRise={tr['mean']:.4f}±{tr['sd']:.4f}  tStop={ts['mean']:.4f}±{ts['sd']:.4f}  "
                  f"runs={[int(round(r.summary['maxV'])) for r in rs]}")

    # trim：全部 8 组（4 轮 × 正/反）同一基准 = 最慢者
    means = {}
    for m in MOTOR_ORDER:
        means[m] = {}
        for direction in ("forward", "reverse"):
            rs = [r for r in all_runs[m] if r.direction == direction]
            means[m][direction] = stats([r.summary.get("maxV") for r in rs])["mean"]
    ref = min(means[m][d] for m in MOTOR_ORDER for d in ("forward", "reverse"))
    trims = {"forward": {}, "reverse": {}}
    for m in MOTOR_ORDER:
        for direction in ("forward", "reverse"):
            trims[direction][m] = ref / means[m][direction]
    print(f"\nreference (slowest of 8) = {ref:.1f} tick/s")
    print("trim table (4 decimals):")
    for direction in ("forward", "reverse"):
        print("  " + direction + ": " +
              "  ".join(f"{m}={trims[direction][m]:.4f}" for m in MOTOR_ORDER))
    print("ChassisCompensation fields:")
    print(f"  trimFLForward = {trims['forward']['fL']:.4f};  trimFLReverse = {trims['reverse']['fL']:.4f};")
    print(f"  trimFRForward = {trims['forward']['fR']:.4f};  trimFRReverse = {trims['reverse']['fR']:.4f};")
    print(f"  trimBLForward = {trims['forward']['bL']:.4f};  trimBLReverse = {trims['reverse']['bL']:.4f};")
    print(f"  trimBRForward = {trims['forward']['bR']:.4f};  trimBRReverse = {trims['reverse']['bR']:.4f};")

    # bL 两组数据区别
    bL_runs = all_runs["bL"]
    sources = []
    for r in bL_runs:
        if r.source not in sources:
            sources.append(r.source)
    if len(sources) >= 2:
        print("\nbL dataset comparison:")
        for direction in ("forward", "reverse"):
            print(f"  {direction}:")
            per_src = {}
            for src in sources:
                rs = [r for r in bL_runs if r.source == src and r.direction == direction]
                vals = [r.summary.get("maxV") for r in rs]
                s = stats(vals)
                per_src[src] = vals
                print(f"    {src}: n={s['n']} maxV={s['mean']:.1f}±{s['sd']:.1f}")
            if len(sources) == 2:
                a, b = per_src[sources[0]], per_src[sources[1]]
                print(f"    Welch p(maxV) = {welch_p(a, b):.3f}")
                print(f"    combined n={len(a)+len(b)} maxV={stats(a+b)['mean']:.1f}")

    built = []
    for m in MOTOR_ORDER:
        p = plot_single_motor(m, all_runs[m], args.outdir, trims)
        if p:
            built.append(p)
    built.append(plot_compare(all_runs, trims, args.outdir))
    built.append(plot_compare_times(all_runs, args.outdir))
    p = plot_bL_two_tests(bL_runs, args.outdir)
    if p:
        built.append(p)
    for p in built:
        print("saved:", p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
