/**
 * 位姿 / 向量基础运算。
 *
 * 约定与 `model/fieldGeometry.ts`、Road Runner 的 `Pose2d` 完全一致：
 * - 单位：英寸（in）、弧度（rad）；
 * - 场地质心为原点，x 向右、y 向上；
 * - heading 逆时针为正，0 = 指向 +x。
 *
 * 这里只放「纯函数 + 不可变数据」，不 import 任何 React / DOM，方便 node 侧脚本直接跑。
 */

/** 二维位姿（不可变） */
export interface Pose2d {
  readonly x: number;
  readonly y: number;
  readonly heading: number;
}

/** 二维向量（不可变，用作切向 / 偏移） */
export interface Vec2d {
  readonly x: number;
  readonly y: number;
}

export const TWO_PI = Math.PI * 2;

/** 把角度规范到 `(-π, π]` */
export function normalizeAngle(angle: number): number {
  let a = angle % TWO_PI;
  if (a > Math.PI) a -= TWO_PI;
  if (a <= -Math.PI) a += TWO_PI;
  return a;
}

/** 从 `from` 转到 `to` 的最短角差（带符号，范围 `(-π, π]`） */
export function angleDiff(from: number, to: number): number {
  return normalizeAngle(to - from);
}

/** 沿最短弧插值角度（t=0 → from，t=1 → to） */
export function lerpAngle(from: number, to: number, t: number): number {
  return normalizeAngle(from + angleDiff(from, to) * t);
}

export function pose(x: number, y: number, heading: number): Pose2d {
  return { x, y, heading: normalizeAngle(heading) };
}

export function vecLength(v: Vec2d): number {
  return Math.hypot(v.x, v.y);
}

/** 单位化；零向量返回 (1, 0) */
export function normalizeVec(v: Vec2d): Vec2d {
  const len = Math.hypot(v.x, v.y);
  if (len < 1e-9) return { x: 1, y: 0 };
  return { x: v.x / len, y: v.y / len };
}

/** heading 对应的单位方向向量 */
export function headingVec(heading: number): Vec2d {
  return { x: Math.cos(heading), y: Math.sin(heading) };
}

/** 两点距离 */
export function distance(a: Pose2d, b: Pose2d): number {
  return Math.hypot(b.x - a.x, b.y - a.y);
}

/** 位置的两点距离（忽略 heading） */
export function distanceXY(ax: number, ay: number, bx: number, by: number): number {
  return Math.hypot(bx - ax, by - ay);
}

/** 位姿插值：位置线性、heading 走最短弧 */
export function lerpPose(a: Pose2d, b: Pose2d, t: number): Pose2d {
  const k = Math.min(1, Math.max(0, t));
  return {
    x: a.x + (b.x - a.x) * k,
    y: a.y + (b.y - a.y) * k,
    heading: lerpAngle(a.heading, b.heading, k),
  };
}

export function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

export function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

/** 三点构成的转角（度），用于路径平滑度自检 */
export function turnDegrees(prev: Pose2d, cur: Pose2d, next: Pose2d): number {
  const ax = cur.x - prev.x;
  const ay = cur.y - prev.y;
  const bx = next.x - cur.x;
  const by = next.y - cur.y;
  const a = Math.hypot(ax, ay);
  const b = Math.hypot(bx, by);
  if (a < 1e-9 || b < 1e-9) return 0;
  const dot = clamp((ax * bx + ay * by) / (a * b), -1, 1);
  return (Math.acos(dot) * 180) / Math.PI;
}
