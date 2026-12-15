/**
 * 路径段（segment）与稠密采样。
 *
 * 这一层对应 Road Runner 的 `PosePath`：
 * - `line`   = `strafeTo` / `lineTo*`，位置走直线、heading 线性插值；
 * - `spline` = `splineTo`，位置走三次 Hermite（端点切向默认取该端 heading 方向，
 *   幅值取弦长），heading 沿参数线性插值 —— 这是 RR `splineTo` 的语义简化版，
 *   用于「离线预演画轨迹」，不参与控制。
 *
 * 所有采样都是「位置 + heading」，按累计弧长参数化，供时间参数化与 SVG 绘制使用。
 */

import type { Pose2d, Vec2d } from './pose2d';
import { clamp, headingVec, lerpAngle, normalizeVec } from './pose2d';

/** heading 插值方式（对齐 Road Runner 的 `*ConstantHeading / *LinearHeading / *SplineHeading`） */
export type HeadingMode = 'constant' | 'linear' | 'spline';

/** 直线段：位置线性，heading 按 `headingMode` 插值到 `to.heading` */
export interface LineSegment {
  readonly kind: 'line';
  readonly from: Pose2d;
  readonly to: Pose2d;
  /** 缺省 `linear` */
  readonly headingMode?: HeadingMode;
}

/** 样条段：三次 Hermite 位置 + 按 `headingMode` 插值的 heading */
export interface SplineSegment {
  readonly kind: 'spline';
  readonly from: Pose2d;
  readonly to: Pose2d;
  /** 起点切向（度）；缺省 = `from.heading` */
  readonly tangent0Deg?: number;
  /** 终点切向（度）；缺省 = `to.heading` */
  readonly tangent1Deg?: number;
  /** 缺省 `spline`（航向三次平滑，对应 `splineToSplineHeading`） */
  readonly headingMode?: HeadingMode;
}

export type Segment = LineSegment | SplineSegment;

/** Hermite 基函数 */
function h00(u: number): number {
  return 2 * u ** 3 - 3 * u ** 2 + 1;
}
function h10(u: number): number {
  return u ** 3 - 2 * u ** 2 + u;
}
function h01(u: number): number {
  return -2 * u ** 3 + 3 * u ** 2;
}
function h11(u: number): number {
  return u ** 3 - u ** 2;
}

/** 段长（几何弦长，样条也用它当切向幅值的尺度） */
export function chordLength(seg: Segment): number {
  return Math.hypot(seg.to.x - seg.from.x, seg.to.y - seg.from.y);
}

/** 按插值方式求 u 处的 heading */
function headingAt(seg: Segment, u: number): number {
  const mode = seg.headingMode ?? (seg.kind === 'spline' ? 'spline' : 'linear');
  if (mode === 'constant') return seg.from.heading;
  if (mode === 'linear') return lerpAngle(seg.from.heading, seg.to.heading, u);
  // 'spline'：三次 Hermite、两端斜率为 0 ⇒ smoothstep，起停角速度连续
  const s = u * u * (3 - 2 * u);
  return lerpAngle(seg.from.heading, seg.to.heading, s);
}

/** 段参数 u∈[0,1] → 位姿 */
export function segmentPose(seg: Segment, u: number): Pose2d {
  const t = clamp(u, 0, 1);
  const heading = headingAt(seg, t);

  if (seg.kind === 'line') {
    return {
      x: seg.from.x + (seg.to.x - seg.from.x) * t,
      y: seg.from.y + (seg.to.y - seg.from.y) * t,
      heading,
    };
  }

  const len = chordLength(seg);
  const tan0 = normalizeVec(headingVec(((seg.tangent0Deg ?? (seg.from.heading * 180) / Math.PI) * Math.PI) / 180));
  const tan1 = normalizeVec(headingVec(((seg.tangent1Deg ?? (seg.to.heading * 180) / Math.PI) * Math.PI) / 180));
  const m0: Vec2d = { x: tan0.x * len, y: tan0.y * len };
  const m1: Vec2d = { x: tan1.x * len, y: tan1.y * len };

  return {
    x: h00(t) * seg.from.x + h10(t) * m0.x + h01(t) * seg.to.x + h11(t) * m1.x,
    y: h00(t) * seg.from.y + h10(t) * m0.y + h01(t) * seg.to.y + h11(t) * m1.y,
    heading,
  };
}

/** 一个段需要多少个采样点（按弦长自适应） */
export function segmentSamples(seg: Segment): number {
  const len = Math.max(chordLength(seg), Math.abs(seg.to.heading - seg.from.heading) * 6);
  return clamp(Math.ceil(len * 3), 8, 240);
}

/** 稠密路径：按累计弧长建表，支持 `poseAtDistance` */
export interface DensePath {
  /** 采样点（含首尾） */
  readonly samples: readonly Pose2d[];
  /** 与 `samples` 等长的累计弧长（英寸） */
  readonly cum: readonly number[];
  /** 总长（英寸） */
  readonly length: number;
  /** 每段的采样区间 `[startIndex, endIndex]`（含端点） */
  readonly segRanges: readonly { readonly startIndex: number; readonly endIndex: number }[];
}

/**
 * 把若干段拼成一条稠密路径。
 *
 * 段与段之间重复的那个点会被去掉（保留后一段的 heading），保证 `cum` 单调递增。
 */
export function buildDensePath(segments: readonly Segment[]): DensePath {
  const samples: Pose2d[] = [];
  const cum: number[] = [];
  const segRanges: { startIndex: number; endIndex: number }[] = [];
  let total = 0;

  for (const seg of segments) {
    const count = segmentSamples(seg);
    const first = samples.length === 0 ? 0 : 1; // 去掉与前一段重复的起点
    const startIndex = samples.length === 0 ? 0 : samples.length - 1;

    for (let i = first; i <= count; i += 1) {
      const p = segmentPose(seg, i / count);
      if (samples.length > 0) {
        const prev = samples[samples.length - 1];
        total += Math.hypot(p.x - prev.x, p.y - prev.y);
      }
      samples.push(p);
      cum.push(total);
    }
    segRanges.push({ startIndex, endIndex: samples.length - 1 });
  }

  return { samples, cum, length: total, segRanges };
}

/** 空路径（长度 0，只有一个点） */
export function emptyDensePath(at: Pose2d): DensePath {
  return { samples: [at], cum: [0], length: 0, segRanges: [] };
}

/** 累计弧长 `d` → 所在采样下标（二分，返回左端点） */
export function indexAtDistance(path: DensePath, d: number): number {
  const { cum } = path;
  if (cum.length === 0) return 0;
  if (d <= 0) return 0;
  if (d >= cum[cum.length - 1]) return cum.length - 1;

  let lo = 0;
  let hi = cum.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (cum[mid] <= d) lo = mid;
    else hi = mid;
  }
  return lo;
}

/** 累计弧长 `d` → 位姿（线性插值，heading 走最短弧） */
export function poseAtDistance(path: DensePath, d: number): Pose2d {
  const { samples, cum } = path;
  if (samples.length === 0) return { x: 0, y: 0, heading: 0 };
  if (samples.length === 1 || path.length < 1e-9) return samples[0];

  const clamped = clamp(d, 0, path.length);
  const i = indexAtDistance(path, clamped);
  if (i >= samples.length - 1) return samples[samples.length - 1];

  const d0 = cum[i];
  const d1 = cum[i + 1];
  const span = d1 - d0;
  const t = span < 1e-9 ? 0 : (clamped - d0) / span;
  const a = samples[i];
  const b = samples[i + 1];
  return {
    x: a.x + (b.x - a.x) * t,
    y: a.y + (b.y - a.y) * t,
    heading: lerpAngle(a.heading, b.heading, t),
  };
}

/**
 * 采样点处的「行进方向」曲率（1/in）。
 *
 * 用相邻两段弦的方向角差 / 平均弦长估计；过弯处曲率大 → 限速低。
 * 注意：这是**运动方向**的曲率，与车头朝向无关（麦克纳姆可以横着走）。
 */
export function sampleCurvatures(path: DensePath): number[] {
  const { samples } = path;
  const n = samples.length;
  const out = new Array<number>(n).fill(0);
  if (n < 3) return out;

  const dirs: number[] = [];
  const lens: number[] = [];
  for (let i = 0; i < n - 1; i += 1) {
    const dx = samples[i + 1].x - samples[i].x;
    const dy = samples[i + 1].y - samples[i].y;
    lens.push(Math.hypot(dx, dy));
    dirs.push(Math.atan2(dy, dx));
  }

  for (let i = 0; i < n; i += 1) {
    const a = dirs[Math.max(0, i - 1)];
    const b = dirs[Math.min(dirs.length - 1, i)];
    const l = (lens[Math.max(0, i - 1)] + lens[Math.min(lens.length - 1, i)]) / 2;
    if (l < 1e-6) {
      out[i] = i === 0 ? out[1] ?? 0 : out[i - 1] ?? 0;
      continue;
    }
    let dTheta = b - a;
    while (dTheta > Math.PI) dTheta -= Math.PI * 2;
    while (dTheta <= -Math.PI) dTheta += Math.PI * 2;
    out[i] = Math.abs(dTheta) / l;
  }
  return out;
}
