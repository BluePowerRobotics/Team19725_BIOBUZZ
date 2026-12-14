/**
 * Mock 数据集 —— 没有机器人时整个 UI 也能跑起来（CONTRACT §6 硬要求）。
 *
 * 三份数据：
 * - `MOCK_REGISTRY` 注册表已拆到 `./mockRegistry.ts`（17 个 action，与 Java 端 `AutoActionRegistry` 逐条对应），此处仅转出
 * - `MOCK_PROGRAM` / `MOCK_ALLY_ZONES` 已上移到 `../presets/index.ts`（编号复刻 AutoRed 的状态机），此处仅转出
 * - `MOCK_TRACE`    200 个采样点的平滑回放轨迹（0 → 30000ms），形状「去取球 → 回来射 → 再去 → 停车」
 *
 * 全部是**纯数据 + 纯函数**，不依赖 DOM，可被单测直接引用。
 */

import { AUTONOMOUS_DURATION_MS } from '../model/ir';
import type { TraceSample } from './types';

// ============================================================ 注册表

/**
 * 注册表已拆到 ./mockRegistry.ts：17 个 action 与 Java 端 AutoActionRegistry 逐条对应。
 * 这里只做转出，保证 import { MOCK_REGISTRY } from './mockData' 的老引用仍然有效。
 */
export { MOCK_REGISTRY } from './mockRegistry';

// ============================================================ 盟友区与示例程序（定义在 ../presets）

/**
 * 盟友禁区配方与示例程序都定义在 `../presets/index.ts`：
 * 那里是「把队伍已手写的自动程序翻译成 IR」的唯一入口，mock 数据只是它的消费者。
 * 这里转出，保证 `import { MOCK_PROGRAM, MOCK_ALLY_ZONES } from './mockData'` 的老引用仍有效。
 */
export { MOCK_ALLY_ZONES, MOCK_PROGRAM } from '../presets';


// ============================================================ 回放轨迹

/** 轨迹控制点：起点 → 取球点 → 后撤 → 射门区 → 二次取球 → 停车 */
const TRACE_WAYPOINTS: { x: number; y: number }[] = [
  { x: 63.18, y: -12 }, // 红队起始位姿
  { x: 58, y: -22 },
  { x: 50, y: -37 },
  { x: 41, y: -52 },
  { x: 33, y: -64 },
  { x: 24, y: -71 }, // 取球点（远端）
  { x: 20, y: -64 },
  { x: 26, y: -52 },
  { x: 33, y: -38 },
  { x: 37, y: -24 }, // 射门区
  { x: 36, y: -14 },
  { x: 33, y: -22 },
  { x: 30, y: -38 },
  { x: 27, y: -55 },
  { x: 25, y: -66 }, // 二次取球
  { x: 29, y: -54 },
  { x: 34, y: -40 },
  { x: 38, y: -30 },
  { x: 41, y: -36 },
  { x: 44, y: -40 }, // 停车区
];

/** Catmull-Rom（均匀参数），t ∈ [0,1] */
function catmullRom(
  p0: { x: number; y: number },
  p1: { x: number; y: number },
  p2: { x: number; y: number },
  p3: { x: number; y: number },
  t: number,
): { x: number; y: number } {
  const t2 = t * t;
  const t3 = t2 * t;
  const f = (a: number, b: number, c: number, d: number): number =>
    0.5 * (2 * b + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t2 + (-a + 3 * b - 3 * c + d) * t3);
  return { x: f(p0.x, p1.x, p2.x, p3.x), y: f(p0.y, p1.y, p2.y, p3.y) };
}

/**
 * 生成 200 个采样点（ms 0 → 30000，均匀 150.75ms 步长）。
 * 手动代码采样平滑路径，不依赖真实数据（任务要求）。
 */
export function buildMockTrace(sampleCount = 200, totalMs = AUTONOMOUS_DURATION_MS): TraceSample[] {
  const pts = TRACE_WAYPOINTS;
  const segments = pts.length - 1;
  const wrapped = (i: number): { x: number; y: number } => {
    const n = pts.length;
    return pts[Math.min(n - 1, Math.max(0, i))];
  };

  const out: TraceSample[] = [];
  let lastHeading = Math.PI;

  for (let i = 0; i < sampleCount; i += 1) {
    const u = i / (sampleCount - 1); // 0..1
    const scaled = u * segments;
    const seg = Math.min(segments - 1, Math.floor(scaled));
    const t = scaled - seg;
    const p = catmullRom(wrapped(seg - 1), wrapped(seg), wrapped(seg + 1), wrapped(seg + 2), t);
    out.push({ ms: Math.round(u * totalMs), x: p.x, y: p.y, heading: lastHeading });
  }

  // 第二遍：用相邻点差分算 heading（首点沿用上一值，尾点沿用前一值）
  for (let i = 0; i < out.length; i += 1) {
    const a = out[Math.max(0, i - 1)];
    const b = out[Math.min(out.length - 1, i + 1)];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    if (Math.abs(dx) > 1e-6 || Math.abs(dy) > 1e-6) {
      lastHeading = Math.atan2(dy, dx);
    }
    out[i].heading = lastHeading;
  }

  return out;
}

/** 内置轨迹（200 点 / 30s） */
export const MOCK_TRACE: TraceSample[] = buildMockTrace();

// ============================================================ 几何小工具

/** 射线法判点在多边形内 */
export function pointInPoly(poly: [number, number][], x: number, y: number): boolean {
  if (poly.length < 3) return false;
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i, i += 1) {
    const [xi, yi] = poly[i];
    const [xj, yj] = poly[j];
    const intersects = yi > y !== yj > y && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi;
    if (intersects) inside = !inside;
  }
  return inside;
}

/**
 * 在 trace 里按 ms 取值（线性插值）。
 *
 * **越界钳制**：`ms` 小于首点取其位姿但 `ms` 回写为 `first.ms`，
 * 大于末点同理——保证返回的 `ms` 一定是 trace 真实覆盖过的时刻，
 * UI 用 `sample.ms` 画游标时不会画到轴外。
 */
export function sampleTrace(trace: TraceSample[], ms: number): TraceSample {
  if (trace.length === 0) return { ms, x: 0, y: 0, heading: 0 };
  const first = trace[0];
  const last = trace[trace.length - 1];
  if (ms <= first.ms) return { ...first };
  if (ms >= last.ms) return { ...last };

  let lo = 0;
  let hi = trace.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (trace[mid].ms <= ms) lo = mid;
    else hi = mid;
  }
  const a = trace[lo];
  const b = trace[hi];
  const span = b.ms - a.ms;
  const k = span <= 0 ? 0 : (ms - a.ms) / span;

  // heading 线性插值（轨迹转角都 < π，直接线性够用）
  let dh = b.heading - a.heading;
  while (dh > Math.PI) dh -= 2 * Math.PI;
  while (dh < -Math.PI) dh += 2 * Math.PI;

  return {
    ms,
    x: a.x + (b.x - a.x) * k,
    y: a.y + (b.y - a.y) * k,
    heading: a.heading + dh * k,
  };
}
