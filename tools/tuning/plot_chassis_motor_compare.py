#!/usr/bin/env python3
"""底盘四电机机械状态对比图（ChassisMotorTester 的 Dashboard Logging CSV）。

用法：
    python tools/tuning/plot_chassis_motor_compare.py --out doc/chassis_motor_compare.png \
        a.csv b.csv c.csv d.csv

自动从输入的 CSV 中按电机挑出一条有效 run：
  * 优先使用带回 `chassisMotor maxV/tRise/tStop/cutT` 汇总行的 run；
  * 没有汇总行时（如 08_19_32 的 bR 汇总被旧版 clear() 清掉），从数据行估算。
每个 CSV 可能包含多次 run；无效 run（|v|max <= 100 tick/s，例如编码器未接的 fL）会被跳过。
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
from dataclasses import dataclass, field

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

MOTOR_ORDER = ["fL", "fR", "bL", "bR"]
COLORS = {
    "fL": "#d62728",
    "fR": "#1f77b4",
    "bL": "#2ca02c",
    "bR": "#9467bd",
}

KEYS = {
    "run": "chassisMotor run",
    "phase": "chassisMotor phase",
    "motor": "chassisMotor motor",
    "t": "chassisMotor t",
    "duty": "chassisMotor duty",
    "velocity": "chassisMotor velocity",
    "position": "chassisMotor position",
    "current": "chassisMotor current",
    "voltage": "chassisMotor voltage",
    "maxV": "chassisMotor maxV",
    "tRise": "chassisMotor tRise",
    "tStop": "chassisMotor tStop",
    "cutT": "chassisMotor cutT",
}


def _num(row: dict, key: str):
    s = (row.get(key) or "").strip()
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
    t: list = field(default_factory=list)
    phase: list = field(default_factory=list)
    duty: list = field(default_factory=list)
    velocity: list = field(default_factory=list)
    current: list = field(default_factory=list)
    position: list = field(default_factory=list)
    voltage: list = field(default_factory=list)
    summary: dict = field(default_factory=dict)
    derived: bool = False

    @property
    def max_abs_v(self) -> float:
        return max((abs(v) for v in self.velocity), default=0.0)

    @property
    def has_summary(self) -> bool:
        return self.summary.get("maxV") is not None and not math.isnan(self.summary.get("maxV", float("nan")))


def parse_csv(path: str) -> dict:
    """返回 {(run_id, motor): Run}，同一 (run_id, motor) 的多行按 t 排序。"""
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    runs: dict = {}
    for row in rows:
        motor = (row.get(KEYS["motor"]) or "").strip()
        if not motor:
            continue
        run_id = (row.get(KEYS["run"]) or "").strip()
        key = (run_id, motor)
        r = runs.get(key)
        if r is None:
            r = Run(source=os.path.basename(path), motor=motor, run_id=run_id)
            runs[key] = r
        t = _num(row, KEYS["t"])
        if t is None:
            continue
        r.t.append(t)
        r.phase.append(int(_num(row, KEYS["phase"]) or 0))
        r.duty.append(_num(row, KEYS["duty"]) or 0.0)
        r.velocity.append(_num(row, KEYS["velocity"]) or 0.0)
        r.current.append(_num(row, KEYS["current"]))
        r.position.append(_num(row, KEYS["position"]) or 0.0)
        r.voltage.append(_num(row, KEYS["voltage"]))
        for k in ("maxV", "tRise", "tStop", "cutT"):
            v = _num(row, KEYS[k])
            if v is not None:
                r.summary[k] = v
    for r in runs.values():
        order = np.argsort(r.t)
        r.t = list(np.asarray(r.t)[order])
        r.phase = list(np.asarray(r.phase)[order])
        r.duty = list(np.asarray(r.duty)[order])
        r.velocity = list(np.asarray(r.velocity)[order])
        r.current = list(np.asarray(r.current, dtype=float)[order])
        r.position = list(np.asarray(r.position)[order])
        r.voltage = list(np.asarray(r.voltage, dtype=float)[order])
    return runs


def derive_summary(r: Run, rise_frac: float = 0.90, stop_vel: float = 20.0) -> dict:
    """从数据行估算汇总（当 CSV 中没有汇总行时）。"""
    spin = [(t, abs(v)) for t, p, v in zip(r.t, r.phase, r.velocity) if p == 1]
    coast = [(t, abs(v)) for t, p, v in zip(r.t, r.phase, r.velocity) if p == 2]
    out = {"maxV": float("nan"), "tRise": float("nan"), "tStop": float("nan"), "cutT": float("nan")}
    if not spin:
        return out
    maxv = max(v for _, v in spin)
    out["maxV"] = maxv
    target = maxv * rise_frac
    t_prev, v_prev = spin[0][0], spin[0][1]
    if v_prev >= target and target > 0:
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


def select_runs(all_runs: list) -> dict:
    candidates: dict = {m: [] for m in MOTOR_ORDER}
    for runs in all_runs:
        for (run_id, motor), r in runs.items():
            if motor in candidates and r.max_abs_v > 100 and len(r.t) >= 3:
                candidates[motor].append(r)
    selected = {}
    for motor in MOTOR_ORDER:
        cands = candidates[motor]
        if not cands:
            continue
        # 有汇总行优先，其次按最大转速
        cands.sort(key=lambda r: (r.has_summary, r.max_abs_v), reverse=True)
        r = cands[0]
        if not r.has_summary:
            r.summary = derive_summary(r)
            r.derived = True
        selected[motor] = r
    return selected


def style_axes(ax, xlabel=None, ylabel=None, title=None):
    ax.grid(True, which="major", color="#dddddd", linewidth=0.8, zorder=0)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    if xlabel:
        ax.set_xlabel(xlabel)
    if ylabel:
        ax.set_ylabel(ylabel)
    if title:
        ax.set_title(title, fontsize=12, fontweight="bold")


def make_figure(selected: dict, out_path: str):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Arial Unicode MS", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, axes = plt.subplots(2, 2, figsize=(14, 9), dpi=130)
    fig.patch.set_facecolor("white")
    fig.suptitle("19725 底盘四电机机械状态对比（BRAKE，duty=1.0，满占空比 3s 后撤电，stop≤20 tick/s）",
                 fontsize=14, fontweight="bold", y=0.985)

    ax_v, ax_i = axes[0][0], axes[0][1]
    ax_max, ax_time = axes[1][0], axes[1][1]

    # ---- 速度 ----
    for motor in MOTOR_ORDER:
        r = selected.get(motor)
        if r is None:
            continue
        t = np.asarray(r.t)
        v = np.abs(np.asarray(r.velocity))
        label = motor + ("（反向，取|v|）" if motor == "fL" else "")
        ax_v.plot(t, v, color=COLORS[motor], linewidth=1.8, marker="o", markersize=3.5,
                  alpha=0.9, label=label)
        cut = r.summary.get("cutT", float("nan"))
        if not math.isnan(cut):
            ax_v.axvline(cut, color=COLORS[motor], linestyle=":", linewidth=1.0, alpha=0.55)
    ax_v.axvline(3.0, color="#555555", linestyle="--", linewidth=1.2, alpha=0.8)
    ax_v.text(3.02, 0.97, "撤电 3.0s", transform=ax_v.get_xaxis_transform(), fontsize=9,
              color="#333333", va="top")
    style_axes(ax_v, "时间 t (s，本次测试内)", "|速度| (tick/s)", "(a) 起速与撤电后转速（散点为实际采样点）")
    ax_v.legend(fontsize=9, loc="lower right", framealpha=0.9)
    ax_v.set_xlim(left=0)

    # ---- 电流 ----
    for motor in MOTOR_ORDER:
        r = selected.get(motor)
        if r is None:
            continue
        ax_i.plot(r.t, r.current, color=COLORS[motor], linewidth=1.8, marker="o", markersize=3.5,
                  alpha=0.9, label=motor)
    ax_i.axvline(3.0, color="#555555", linestyle="--", linewidth=1.2, alpha=0.8)
    style_axes(ax_i, "时间 t (s，本次测试内)", "电流 (A)", "(b) 电机电流")
    ax_i.legend(fontsize=9, loc="upper right", ncol=2, framealpha=0.9)
    ax_i.set_xlim(left=0)

    # ---- 最大转速 ----
    motors = [m for m in MOTOR_ORDER if m in selected]
    maxv = [selected[m].summary.get("maxV", float("nan")) for m in motors]
    bars = ax_max.bar(motors, [m if not math.isnan(m) else 0 for m in maxv],
                      color=[COLORS[m] for m in motors], width=0.6, alpha=0.9, zorder=3)
    for b, m in zip(bars, motors):
        val = selected[m].summary.get("maxV", float("nan"))
        txt = "N/A" if math.isnan(val) else f"{val:.0f}"
        ax_max.text(b.get_x() + b.get_width() / 2, (0 if math.isnan(val) else val) + 30,
                    txt, ha="center", va="bottom", fontsize=10)
    ax_max.set_ylim(0, 3100)
    style_axes(ax_max, "电机", "起速段最大 |速度| (tick/s)", "(c) 最大转速")

    # ---- 起速时间 / 停止时间 ----
    x = np.arange(len(motors))
    w = 0.36
    tr = [selected[m].summary.get("tRise", float("nan")) for m in motors]
    ts = [selected[m].summary.get("tStop", float("nan")) for m in motors]
    tr_plot = [v if not math.isnan(v) else 0 for v in tr]
    ts_plot = [v if not math.isnan(v) else 0 for v in ts]
    b1 = ax_time.bar(x - w / 2, tr_plot, width=w, color="#4c78a8", label="起速时间 tRise (90% maxV)", zorder=3)
    b2 = ax_time.bar(x + w / 2, ts_plot, width=w, color="#f58518", label="停止时间 tStop（撤电→≤20 tick/s）", zorder=3)
    for i, m in enumerate(motors):
        for val, bx, dy in ((tr[i], b1[i], 0.006), (ts[i], b2[i], 0.006)):
            if math.isnan(val):
                ax_time.text(bx.get_x() + bx.get_width() / 2, 0.01, "N/A", ha="center", va="bottom",
                             fontsize=8.5, color="#b00020", rotation=0)
            else:
                ax_time.text(bx.get_x() + bx.get_width() / 2, val + dy, f"{val:.3f}", ha="center",
                             va="bottom", fontsize=8.5)
    ax_time.set_xticks(x)
    ax_time.set_xticklabels(motors)
    ax_time.set_ylim(0, 0.22)
    style_axes(ax_time, "电机", "时间 (s)", "(d) 起速时间与撤电停止时间")
    ax_time.legend(fontsize=8.5, loc="upper right", framealpha=0.9)

    # 图注
    notes = []
    for m in motors:
        r = selected[m]
        if r.derived:
            notes.append(f"{m}: CSV 缺汇总行（旧版 telemetry.clear() 清掉了待发帧），maxV/tRise 由 ~10Hz 数据行估算，tStop 无法恢复")
    notes.append("原始采样约 10Hz（旧版 telemetry.clear() 清空 Dashboard 待发队列所致），已修复；fL 转速为负方向，图中取绝对值。")
    fig.text(0.012, 0.010, "\n".join(notes), fontsize=8.3, color="#555555", ha="left", va="bottom", linespacing=1.45)

    fig.tight_layout(rect=(0, 0.070 if len(notes) > 1 else 0.045, 1, 0.955))
    out_dir = os.path.dirname(os.path.abspath(out_path))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    fig.savefig(out_path, dpi=130)
    plt.close(fig)
    return out_path


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+", help="ChassisMotorTester Dashboard Logging CSV 文件")
    ap.add_argument("--out", default="doc/chassis_motor_compare.png", help="输出 PNG 路径")
    args = ap.parse_args(argv)

    all_runs = [parse_csv(p) for p in args.csv]
    selected = select_runs(all_runs)
    if not selected:
        print("没有找到有效的电机 run", file=sys.stderr)
        return 1

    print(f"{'motor':<5}{'source':<45}{'run':>4}  {'maxV':>8} {'tRise':>8} {'tStop':>8} {'cutT':>8}")
    for m in MOTOR_ORDER:
        r = selected.get(m)
        if r is None:
            print(f"{m:<5}(missing)")
            continue
        s = r.summary
        def fmt(k):
            v = s.get(k, float("nan"))
            return "N/A" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.4f}"
        print(f"{m:<5}{r.source:<45}{r.run_id:>4}  {fmt('maxV'):>8} {fmt('tRise'):>8} {fmt('tStop'):>8} {fmt('cutT'):>8}")

    out = make_figure(selected, args.out)
    print("saved:", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
