#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘手动补偿评分系统（ChassisCompTuner 的 FTC Dashboard Logging CSV）。

输入：在 FTC Dashboard → Logging 面板记录 ChassisCompTuner 的测试（纯平移直线、
松杆停车的重复），导出 CSV。脚本自动把日志切成：
  * 纯平移直线段（`Comp cmd fwd / strafe / omega` 非零平移且几乎无转向）
  * 松杆保持段（`Comp release hold` / `Comp release pos` 为 true；若日志没有这些列，
    则在每个直线段结束后自动限定窗口）
然后对每段计算误差并按 0~100 打分：

  A. 直线航向   35 分：航向误差 RMS(20) + 最大(15)
  B. 直线横向   35 分：横向偏移 RMS(20) + 最大(15)
  C. 松杆航向   15 分：松杆后航向误差 RMS
  D. 松杆位置   15 分：松杆后位置漂移 RMS

（实际权重表见 WEIGHTS；每项 <=full 满分、>=zero 零分，中间线性。）
等级：A >= 85，B >= 70，C >= 55，其余 D。没有出现的类别（例如日志没做松杆测试）
不参与总分，按剩余权重折算，并在报告里标 N/A。

判读要点：
  * 横向误差是相对“指令方向”的垂直偏差；指令方向由直线段起始的 `Comp cmd`
    与 `Heading (deg)` 换算到场地坐标系，因此 no-head 模式也可用。
  * 航向目标是直线段起始航向（纯平移不期望转向）。
  * 时间轴沿用本项目约定：Dashboard 导出 CSV 的 time 列毫秒不可靠，按行序重建
    均匀时间轴 dt = span/(n-1)。
  * 若日志没有补偿指令列，会退回用 `Kx/Ky/Komega` 分段，并在报告中提示。

用法：
  python tools/tuning/score_chassis_compensation.py <log1.csv> [log2.csv ...]
  python tools/tuning/score_chassis_compensation.py --self-test
  python tools/tuning/score_chassis_compensation.py <log.csv> --json score.json
常用参数：--start-mag 0.2 --max-turn-cmd 0.05 --min-straight-sec 0.4
          --settle-sec 0.2 --min-move-in 2.0
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import tempfile
from dataclasses import dataclass, field

import numpy as np

# ---------------------------------------------------------------------------
# 遥测列名（先精确匹配 ChassisCompensationTuner + Chassis.telemetry 的键）
# ---------------------------------------------------------------------------
KEY_CANDIDATES = {
    "x": ["Pose x (in)", "X"],
    "y": ["Pose y (in)", "Y"],
    "heading": ["Heading (deg)", "Heading"],
    "fwd": ["Comp cmd fwd"],
    "strafe": ["Comp cmd strafe"],
    "omega": ["Comp cmd omega"],
    "stick_x": ["Kx"],
    "stick_y": ["Ky"],
    "stick_omega": ["Komega"],
    "release_hold": ["Comp release hold"],
    "release_pos": ["Comp release pos"],
    "trans_active": ["Comp trans active"],
}

# metric -> (满分阈值, 零分阈值)，单位见键名
TARGETS = {
    "heading_rms_deg": (1.0, 8.0),
    "heading_max_deg": (3.0, 15.0),
    "cte_rms_in": (1.0, 8.0),
    "cte_max_in": (3.0, 12.0),
    "release_heading_rms_deg": (1.0, 8.0),
    "release_drift_rms_in": (1.0, 6.0),
}

# 权重合计 100
WEIGHTS = {
    "heading_rms_deg": 20.0,
    "heading_max_deg": 15.0,
    "cte_rms_in": 20.0,
    "cte_max_in": 15.0,
    "release_heading_rms_deg": 15.0,
    "release_drift_rms_in": 15.0,
}

METRIC_LABELS = {
    "heading_rms_deg": "直线航向 RMS (deg)",
    "heading_max_deg": "直线航向 最大 (deg)",
    "cte_rms_in": "直线横向 RMS (in)",
    "cte_max_in": "直线横向 最大 (in)",
    "release_heading_rms_deg": "松杆航向 RMS (deg)",
    "release_drift_rms_in": "松杆位置漂移 RMS (in)",
}

CATEGORIES = [
    ("直线航向", ["heading_rms_deg", "heading_max_deg"]),
    ("直线横向", ["cte_rms_in", "cte_max_in"]),
    ("松杆航向", ["release_heading_rms_deg"]),
    ("松杆位置", ["release_drift_rms_in"]),
]


@dataclass
class Settings:
    start_mag: float = 0.20      # 平移指令幅值超过该值视为在平移（归一化占空比量纲）
    max_turn: float = 0.05       # |omega 指令| 不超过该值视为未转向
    min_straight_sec: float = 0.4
    settle_sec: float = 0.2      # 直线段开头忽略的过渡时间
    min_move_in: float = 2.0     # 实际位移不足的“直线段”不评分（视为没动起来）
    max_gap: int = 2             # 合并直线段时允许的短缺口帧数
    release_max_sec: float = 1.5  # 无松杆列时，松杆窗口最多取这么久


@dataclass
class Log:
    path: str
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    heading: np.ndarray
    fwd: np.ndarray
    strafe: np.ndarray
    omega: np.ndarray
    release_hold: np.ndarray | None = None
    release_pos: np.ndarray | None = None
    trans_active: np.ndarray | None = None
    warnings: list = field(default_factory=list)
    dt: float = 0.02


# ---------------------------------------------------------------------------
# 基础工具
# ---------------------------------------------------------------------------
def parse_time(s):
    try:
        h, m, rest = str(s).split(":")
        return int(h) * 3600 + int(m) * 60 + float(rest)
    except Exception:
        return None


def rebuild_time(labels):
    """按行序重建均匀时间轴；返回 (t, dt, n_backwards, n_bad)。"""
    n = len(labels)
    good = [x for x in labels if x is not None]
    n_bad = n - len(good)
    backwards = 0
    for a, b in zip(good, good[1:]):
        if b < a and (a - b) < 0.9:
            backwards += 1
    if len(good) >= 2 and good[-1] > good[0]:
        dt = (good[-1] - good[0]) / (n - 1)
    else:
        dt = 0.02
    return np.arange(n) * dt, dt, backwards, n_bad


def _to_float(v):
    if v is None:
        return None
    s = str(v).strip()
    if s == "":
        return None
    low = s.lower()
    if low == "true":
        return 1.0
    if low == "false":
        return 0.0
    try:
        return float(s)
    except ValueError:
        return None


def _to_bool(v):
    if v is None:
        return False
    s = str(v).strip().lower()
    if s in ("true", "1", "1.0", "yes", "on"):
        return True
    try:
        return float(s) != 0.0
    except ValueError:
        return False


def pick_header(header, candidates):
    normalized = {}
    for h in header:
        if h is None:
            continue
        normalized.setdefault(str(h).strip(), h)
    for c in candidates:
        if c in normalized:
            return normalized[c]
    return None


def _col_array(rows, col, boolean=False):
    out = np.full(len(rows), np.nan, dtype=float)
    for i, r in enumerate(rows):
        v = r.get(col)
        if boolean:
            out[i] = 1.0 if _to_bool(v) else 0.0
        else:
            f = _to_float(v)
            if f is not None:
                out[i] = f
    return out


def _rms(a):
    a = np.asarray(a, dtype=float)
    a = a[np.isfinite(a)]
    if a.size == 0:
        return None
    return float(np.sqrt(np.mean(a * a)))


def wrap_deg(d):
    return (np.asarray(d, dtype=float) + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------------------
# 读取
# ---------------------------------------------------------------------------
def load_log(path):
    with open(path, newline="", encoding="utf-8-sig", errors="replace") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        raise SystemExit(f"空文件: {path}")
    header = [h for h in rows[0].keys() if h is not None and h != ""]
    warnings = []

    cols = {k: pick_header(header, KEY_CANDIDATES[k]) for k in ("x", "y", "heading")}
    missing = [k for k in ("x", "y", "heading") if cols[k] is None]
    if missing:
        raise SystemExit(
            f"无法从 {os.path.basename(path)} 识别位姿列 {missing}；"
            f"表头: {header}\n请确认是 ChassisCompTuner 的 Dashboard Logging 导出。"
        )

    time_col = pick_header(header, ["time"])
    labels = [parse_time(r.get(time_col, "")) if time_col else None for r in rows]
    t, dt, backwards, n_bad = rebuild_time(labels)
    if backwards:
        warnings.append(f"time 列出现 {backwards} 次毫秒回退，已按行序重建均匀时间轴 (dt={dt:.4f}s)")
    if n_bad:
        warnings.append(f"time 列有 {n_bad} 行无法解析，已忽略")

    # 指令：优先 Comp cmd 三列；否则退回 Kx/Ky/Komega
    cmd_cols = {k: pick_header(header, KEY_CANDIDATES[k]) for k in ("fwd", "strafe", "omega")}
    if all(v is not None for v in cmd_cols.values()):
        fwd = _col_array(rows, cmd_cols["fwd"])
        strafe = _col_array(rows, cmd_cols["strafe"])
        omega = _col_array(rows, cmd_cols["omega"])
    else:
        stick_cols = {k: pick_header(header, KEY_CANDIDATES[k]) for k in ("stick_x", "stick_y", "stick_omega")}
        if not all(v is not None for v in stick_cols.values()):
            raise SystemExit(
                f"未找到补偿指令列 Comp cmd fwd/strafe/omega，也未找到退回列 Kx/Ky/Komega；"
                f"表头: {header}\n请确认日志来自 ChassisCompTuner 且已打开 Logging。"
            )
        # 注意：Kx/Ky/Komega 是手柄原始量，仅用来分段；幅值阈值仍可用
        fwd = -_col_array(rows, stick_cols["stick_y"])
        strafe = -_col_array(rows, stick_cols["stick_x"])
        omega = -_col_array(rows, stick_cols["stick_omega"])
        warnings.append("未找到 Comp cmd fwd/strafe/omega，已退回 Kx/Ky/Komega 作为分段依据（仅幅值有效）")

    def optional_bool(key):
        c = pick_header(header, KEY_CANDIDATES[key])
        return None if c is None else _col_array(rows, c, boolean=True)

    log = Log(
        path=path,
        t=t,
        x=_col_array(rows, cols["x"]),
        y=_col_array(rows, cols["y"]),
        heading=_col_array(rows, cols["heading"]),
        fwd=fwd,
        strafe=strafe,
        omega=omega,
        release_hold=optional_bool("release_hold"),
        release_pos=optional_bool("release_pos"),
        trans_active=optional_bool("trans_active"),
        warnings=warnings,
    )
    log.dt = float(dt) if len(t) >= 2 else 0.02
    if not np.any(np.isfinite(log.x) & np.isfinite(log.y) & np.isfinite(log.heading)):
        raise SystemExit(f"{os.path.basename(path)} 中没有有效的位姿数据（Pose/Heading 全为空）")
    return log


# ---------------------------------------------------------------------------
# 分段
# ---------------------------------------------------------------------------
def _boolean_runs(mask):
    runs = []
    start = None
    for i, v in enumerate(mask):
        if v and start is None:
            start = i
        elif not v and start is not None:
            runs.append((start, i - 1))
            start = None
    if start is not None:
        runs.append((start, len(mask) - 1))
    return runs


def _merge_runs(runs, max_gap):
    out = []
    for s, e in runs:
        if out and s - out[-1][1] - 1 <= max_gap:
            out[-1] = (out[-1][0], e)
        else:
            out.append((s, e))
    return out


def pure_translation_mask(log, settings):
    mag = np.hypot(log.fwd, log.strafe)
    pure = (
        np.isfinite(mag)
        & np.isfinite(log.omega)
        & (mag > settings.start_mag)
        & (np.abs(log.omega) <= settings.max_turn)
        & np.isfinite(log.x)
        & np.isfinite(log.y)
        & np.isfinite(log.heading)
    )
    return pure


def find_straight_segments(log, settings):
    pure = pure_translation_mask(log, settings)
    runs = _merge_runs(_boolean_runs(pure), max(0, int(settings.max_gap)))
    segs = []
    for s, e in runs:
        if log.t[e] - log.t[s] >= settings.min_straight_sec:
            segs.append((s, e))
    return segs


def straight_segment_stats(log, s, e, settings):
    """返回一个直线段的统计量；不足/没动起来的段返回 None。"""
    if not (np.isfinite(log.x[s]) and np.isfinite(log.y[s]) and np.isfinite(log.heading[s])):
        return None
    if not (np.isfinite(log.fwd[s]) and np.isfinite(log.strafe[s])):
        return None

    a = s
    while a < e and (log.t[a] - log.t[s]) < settings.settle_sec:
        a += 1
    if e - a < 2:
        a = s  # 段太短，就不丢过渡帧了

    idx = np.arange(a, e + 1)
    valid = np.isfinite(log.x[idx]) & np.isfinite(log.y[idx]) & np.isfinite(log.heading[idx])
    idx = idx[valid]
    if idx.size < 2:
        return None

    theta0 = math.radians(float(log.heading[s]))
    f0 = float(log.fwd[s])
    s0 = float(log.strafe[s])
    # 体坐标指令 → 场地坐标方向（与 Chassis 的 x 前 / y 左一致）
    dx = f0 * math.cos(theta0) - s0 * math.sin(theta0)
    dy = f0 * math.sin(theta0) + s0 * math.cos(theta0)
    norm = math.hypot(dx, dy)
    if norm < 1e-9:
        return None
    dx /= norm
    dy /= norm

    px = log.x[idx] - log.x[s]
    py = log.y[idx] - log.y[s]
    along = px * dx + py * dy
    cross = -px * dy + py * dx  # 相对指令方向向左为正
    travel = float(along[-1] - along[0])
    if travel < settings.min_move_in:
        return {"skipped": True, "reason": f"位移仅 {travel:.2f} in (< {settings.min_move_in} in)", "s": s, "e": e}

    herr = wrap_deg(log.heading[idx] - log.heading[s])
    return {
        "skipped": False,
        "s": int(s),
        "e": int(e),
        "t0": float(log.t[s]),
        "dur": float(log.t[e] - log.t[s]),
        "travel_in": travel,
        "cmd_fwd": f0,
        "cmd_strafe": s0,
        "heading_rms_deg": _rms(herr),
        "heading_max_deg": float(np.max(np.abs(herr))),
        "cte_rms_in": _rms(cross),
        "cte_max_in": float(np.max(np.abs(cross))),
        "heading_end_deg": float(herr[-1]),
        "cte_end_in": float(cross[-1]),
        "herr": herr,
        "cte": cross,
    }


def find_release_episodes(log, straight_segments, settings):
    """返回 (heading_episodes, position_episodes)。

    heading_episodes: 评估松杆后航向；
    position_episodes: 评估松杆后位置漂移。
    有 release_hold 列时按标签取；没有时按“直线段结束后、无平移无转向”的窗口推断。
    """
    if log.release_hold is not None:
        hold_eps = [
            (s, e)
            for s, e in _merge_runs(_boolean_runs(log.release_hold > 0.5), 1)
            if log.t[e] - log.t[s] >= 0.05
        ]
    else:
        hold_eps = []
        n = len(log.t)
        mag = np.hypot(log.fwd, log.strafe)
        for _s, e in straight_segments:
            i = e + 1
            if i >= n:
                continue
            j = i
            while j < n and (log.t[j] - log.t[e]) <= settings.release_max_sec:
                cmd_zero = (not np.isfinite(mag[j])) or mag[j] <= settings.start_mag
                no_turn = (not np.isfinite(log.omega[j])) or abs(log.omega[j]) <= settings.max_turn
                if not (cmd_zero and no_turn):
                    break
                j += 1
            if j - 1 > i and log.t[j - 1] - log.t[i] >= 0.05:
                hold_eps.append((i, j - 1))

    if log.release_pos is not None:
        pos_eps = [
            (s, e)
            for s, e in _merge_runs(_boolean_runs(log.release_pos > 0.5), 1)
            if log.t[e] - log.t[s] >= 0.05
        ]
    else:
        pos_eps = list(hold_eps)
    return hold_eps, pos_eps


def _episode_heading_stats(log, episodes):
    errs = []
    for s, e in episodes:
        idx = np.arange(s, e + 1)
        idx = idx[np.isfinite(log.heading[idx])]
        if idx.size < 2:
            continue
        errs.append(wrap_deg(log.heading[idx] - log.heading[idx[0]]))
    if not errs:
        return {}
    allerr = np.concatenate(errs)
    return {
        "release_heading_rms_deg": _rms(allerr),
        "release_heading_max_deg": float(np.max(np.abs(allerr))),
        "n_release_heading": len(errs),
    }


def _episode_position_stats(log, episodes):
    drifts = []
    for s, e in episodes:
        idx = np.arange(s, e + 1)
        ok = np.isfinite(log.x[idx]) & np.isfinite(log.y[idx]) & np.isfinite(log.x[s]) & np.isfinite(log.y[s])
        idx = idx[ok]
        if idx.size < 2:
            continue
        drifts.append(np.hypot(log.x[idx] - log.x[s], log.y[idx] - log.y[s]))
    if not drifts:
        return {}
    alld = np.concatenate(drifts)
    return {
        "release_drift_rms_in": _rms(alld),
        "release_drift_max_in": float(np.max(alld)),
        "n_release_pos": len(drifts),
    }


# ---------------------------------------------------------------------------
# 评分
# ---------------------------------------------------------------------------
def linear_score(value, full, zero):
    if value is None:
        return None
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v):
        return None
    if v <= full:
        return 100.0
    if v >= zero:
        return 0.0
    return 100.0 * (zero - v) / (zero - full)


def grade_of(score):
    if score is None:
        return "N/A"
    if score >= 85.0:
        return "A"
    if score >= 70.0:
        return "B"
    if score >= 55.0:
        return "C"
    return "D"


def compute_score(metrics):
    parts = {}
    for key, weight in WEIGHTS.items():
        val = metrics.get(key)
        sc = linear_score(val, *TARGETS[key])
        if sc is None:
            continue
        parts[key] = {"value": float(val), "weight": weight, "score": sc}

    total_weight = sum(p["weight"] for p in parts.values())
    if total_weight > 0:
        total = sum(p["weight"] * p["score"] for p in parts.values()) / total_weight
    else:
        total = None

    categories = []
    for name, keys in CATEGORIES:
        ks = [k for k in keys if k in parts]
        if not ks:
            categories.append({"name": name, "score": None, "weight": sum(WEIGHTS[k] for k in keys)})
            continue
        w = sum(parts[k]["weight"] for k in ks)
        sc = sum(parts[k]["weight"] * parts[k]["score"] for k in ks) / w
        categories.append({"name": name, "score": sc, "weight": w})

    return {
        "parts": parts,
        "categories": categories,
        "total": total,
        "grade": grade_of(total),
    }


def analyze_log(log, settings):
    straight_raw = find_straight_segments(log, settings)
    segments = []
    skipped = []
    for s, e in straight_raw:
        st = straight_segment_stats(log, s, e, settings)
        if st is None:
            skipped.append({"s": s, "e": e, "reason": "位姿或指令无效"})
        elif st.get("skipped"):
            skipped.append({"s": st["s"], "e": st["e"], "reason": st["reason"]})
        else:
            segments.append(st)

    metrics = {}
    if segments:
        herr = np.concatenate([s["herr"] for s in segments])
        cte = np.concatenate([s["cte"] for s in segments])
        metrics.update({
            "heading_rms_deg": _rms(herr),
            "heading_max_deg": float(np.max(np.abs(herr))),
            "cte_rms_in": _rms(cte),
            "cte_max_in": float(np.max(np.abs(cte))),
        })

    hold_eps, pos_eps = find_release_episodes(log, straight_raw, settings)
    rel_h = _episode_heading_stats(log, hold_eps)
    rel_p = _episode_position_stats(log, pos_eps)
    metrics.update({k: v for k, v in rel_h.items() if k in TARGETS})
    metrics.update({k: v for k, v in rel_p.items() if k in TARGETS})

    score = compute_score(metrics)
    return {
        "path": log.path,
        "n_rows": int(len(log.t)),
        "dt": float(log.dt),
        "duration_sec": float(log.t[-1] - log.t[0]) if len(log.t) > 1 else 0.0,
        "warnings": list(log.warnings),
        "n_straight_segments": len(segments),
        "n_skipped_segments": len(skipped),
        "n_release_heading_episodes": int(rel_h.get("n_release_heading", 0)),
        "n_release_position_episodes": int(rel_p.get("n_release_pos", 0)),
        "segments": [
            {k: v for k, v in s.items() if k not in ("herr", "cte")} for s in segments
        ],
        "skipped": skipped,
        "metrics": {k: float(v) for k, v in metrics.items() if v is not None},
        "score": score,
    }


# ---------------------------------------------------------------------------
# 输出
# ---------------------------------------------------------------------------
def rubric_lines():
    lines = []
    lines.append("评分表（每项 <=full 得 100，>=zero 得 0，中间线性；权重合计 100）：")
    for key, weight in WEIGHTS.items():
        full, zero = TARGETS[key]
        lines.append(f"  {METRIC_LABELS[key]:<24} full<={full:g}  zero>={zero:g}  weight={weight:g}")
    lines.append("等级：A>=85  B>=70  C>=55  D<55；未测到的类别标 N/A，总分按剩余权重折算。")
    return lines


def format_report(res):
    lines = []
    lines.append("=" * 78)
    lines.append(f"底盘补偿评分: {os.path.basename(res['path'])}")
    lines.append(f"样本 {res['n_rows']} 行, 时长 {res['duration_sec']:.2f} s, dt {res['dt']:.4f} s")
    for w in res["warnings"]:
        lines.append(f"[提示] {w}")

    lines.append(f"直线段: {res['n_straight_segments']} 有效, {res['n_skipped_segments']} 跳过；"
                 f"松杆航向段: {res['n_release_heading_episodes']}, 松杆位置段: {res['n_release_position_episodes']}")
    for seg in res["segments"]:
        lines.append(
            f"  段 t0={seg['t0']:.2f}s dur={seg['dur']:.2f}s move={seg['travel_in']:.2f}in "
            f"cmd=({seg['cmd_fwd']:.2f},{seg['cmd_strafe']:.2f}) "
            f"hdgRMS={seg['heading_rms_deg']:.2f}° hdgMax={seg['heading_max_deg']:.2f}° "
            f"cteRMS={seg['cte_rms_in']:.2f}in cteMax={seg['cte_max_in']:.2f}in"
        )
    for sk in res["skipped"]:
        lines.append(f"  [跳过] 段 t={sk['s']}..{sk['e']}: {sk['reason']}")

    sc = res["score"]
    lines.append("评分：")
    for cat in sc["categories"]:
        if cat["score"] is None:
            lines.append(f"  {cat['name']:<6} N/A (该类别无有效数据)")
        else:
            lines.append(f"  {cat['name']:<6} {cat['score']:5.1f} / 100   (权重 {cat['weight']:.0f})")
    for key, p in sc["parts"].items():
        lines.append(f"    - {METRIC_LABELS[key]}: {p['value']:.3f} -> {p['score']:.1f} 分 (权重 {p['weight']:.0f})")
    if sc["total"] is None:
        lines.append("  TOTAL: N/A（没有可评分的有效测试段）")
    else:
        lines.append(f"  TOTAL: {sc['total']:.1f} / 100   等级: {sc['grade']}")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# 自检
# ---------------------------------------------------------------------------
def _make_test_rows(kind, dt=0.02, duration=4.0):
    t = np.arange(0.0, duration + 1e-9, dt)
    rows = []
    for ti in t:
        if ti < 2.0 - 1e-9:
            fwd, strafe, omega = 1.0, 0.0, 0.0
            rh, rp = 0.0, 0.0
            if kind == "ideal":
                x, y, hdg = 10.0 * ti, 0.0, 0.0
            else:
                x, y, hdg = 10.0 * ti, 1.5 * ti, 4.0 * ti
        else:
            fwd = strafe = omega = 0.0
            rh, rp = 1.0, 1.0
            if kind == "ideal":
                x, y, hdg = 20.0, 0.0, 0.0
            else:
                x, y, hdg = 20.0, 3.0 + 2.0 * (ti - 2.0), 8.0 + 25.0 * (ti - 2.0)
        total_ms = int(round(float(ti) * 1000.0))
        hh = total_ms // 3600000
        mm = (total_ms % 3600000) // 60000
        ss = (total_ms % 60000) // 1000
        ms = total_ms % 1000
        rows.append({
            "time": f"{hh:02d}:{mm:02d}:{ss:02d}.{ms:03d}",
            "Pose x (in)": f"{x:.4f}",
            "Pose y (in)": f"{y:.4f}",
            "Heading (deg)": f"{hdg:.4f}",
            "Comp cmd fwd": f"{fwd:.4f}",
            "Comp cmd strafe": f"{strafe:.4f}",
            "Comp cmd omega": f"{omega:.4f}",
            "Comp release hold": "true" if rh else "false",
            "Comp release pos": "true" if rp else "false",
        })
    return rows


def _write_rows(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def self_test():
    settings = Settings()
    with tempfile.TemporaryDirectory(prefix="chassis_score_") as td:
        p_ideal = os.path.join(td, "ideal.csv")
        p_bad = os.path.join(td, "bad.csv")
        p_sparse = os.path.join(td, "sparse.csv")
        _write_rows(p_ideal, _make_test_rows("ideal"))
        _write_rows(p_bad, _make_test_rows("bad"))
        # 模拟 Dashboard 导出的两路遥测交替为空（实测 ChassisCompTuner 日志即如此）：
        # 松杆段内每隔一行是空值行，松杆航向统计不能因空值行整段丢弃。
        sparse_rows = []
        for r in _make_test_rows("ideal"):
            sparse_rows.append(r)
            sparse_rows.append({"time": r["time"]})
        _write_rows(p_sparse, sparse_rows)
        r_ideal = analyze_log(load_log(p_ideal), settings)
        r_bad = analyze_log(load_log(p_bad), settings)
        r_sparse = analyze_log(load_log(p_sparse), settings)
    ok = True
    ok &= r_ideal["score"]["total"] is not None and r_ideal["score"]["total"] >= 99.9
    ok &= r_bad["score"]["total"] is not None and r_bad["score"]["total"] < r_ideal["score"]["total"] - 20.0
    ok &= r_ideal["score"]["grade"] == "A"
    ok &= r_bad["score"]["grade"] != "A"
    ok &= r_ideal["n_straight_segments"] == 1 and r_bad["n_straight_segments"] == 1
    ok &= r_sparse["n_release_heading_episodes"] > 0
    ok &= r_sparse["score"]["total"] is not None and r_sparse["score"]["total"] >= 99.9
    print("self-test:", "PASS" if ok else "FAIL",
          f"ideal={r_ideal['score']['total']:.1f} ({r_ideal['score']['grade']})",
          f"degraded={r_bad['score']['total']:.1f} ({r_bad['score']['grade']})",
          f"sparse_ideal={r_sparse['score']['total']:.1f}")
    return 0 if ok else 1


# ---------------------------------------------------------------------------
# 主程序
# ---------------------------------------------------------------------------
def main(argv=None):
    parser = argparse.ArgumentParser(
        description="ChassisCompTuner Dashboard Logging CSV 补偿评分（0~100 + A-D）")
    parser.add_argument("logs", nargs="*", help="Dashboard Logging 导出的 CSV 文件（可多个）")
    parser.add_argument("--json", dest="json_path", help="把详细结果写入 JSON")
    parser.add_argument("--self-test", action="store_true", help="用内置合成数据自检评分方向")
    parser.add_argument("--start-mag", type=float, default=Settings.start_mag,
                        help="平移指令幅值阈值（默认 0.2）")
    parser.add_argument("--max-turn-cmd", type=float, default=Settings.max_turn,
                        help="转向指令阈值 |omega|（默认 0.05）")
    parser.add_argument("--min-straight-sec", type=float, default=Settings.min_straight_sec,
                        help="直线段最短时长 s（默认 0.4）")
    parser.add_argument("--settle-sec", type=float, default=Settings.settle_sec,
                        help="直线段开头忽略的过渡时间 s（默认 0.2）")
    parser.add_argument("--min-move-in", type=float, default=Settings.min_move_in,
                        help="直线段最小实际位移 in（默认 2.0）")
    parser.add_argument("--max-gap", type=int, default=Settings.max_gap,
                        help="合并直线段时允许的缺口帧数（默认 2）")
    parser.add_argument("--release-max-sec", type=float, default=Settings.release_max_sec,
                        help="日志无松杆列时，松杆窗口最长时间 s（默认 1.5）")
    args = parser.parse_args(argv)

    if args.self_test:
        return self_test()
    if not args.logs:
        parser.error("需要至少一个日志 CSV（或使用 --self-test）")

    settings = Settings(
        start_mag=args.start_mag,
        max_turn=args.max_turn_cmd,
        min_straight_sec=args.min_straight_sec,
        settle_sec=args.settle_sec,
        min_move_in=args.min_move_in,
        max_gap=args.max_gap,
        release_max_sec=args.release_max_sec,
    )

    results = []
    for path in args.logs:
        res = analyze_log(load_log(path), settings)
        results.append(res)
        print(format_report(res))
    print("-" * 78)
    print("\n".join(rubric_lines()))

    if args.json_path:
        with open(args.json_path, "w", encoding="utf-8") as fh:
            json.dump(results, fh, ensure_ascii=False, indent=2, default=float)
        print(f"JSON 已写入: {args.json_path}")

    if len(results) > 1:
        totals = [r["score"]["total"] for r in results if r["score"]["total"] is not None]
        if totals:
            print(f"多个日志平均分: {sum(totals) / len(totals):.1f} / 100  (n={len(totals)})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
