/**
 * 时间参数化（min-time profiling）。
 *
 * Road Runner 的做法：给定路径几何（弧长参数化）+ 驱动限制，求「前向尽量快、后向能刹住」
 * 的速度曲线，即梯形/三角形的速度轮廓。这里实现的是同一套前后向两遍扫描：
 *
 * ```
 * 正向： v[i+1] = min(vLimit[i+1], sqrt(v[i]² + 2·a·ds))
 * 反向： v[i]   = min(v[i],       sqrt(v[i+1]² + 2·d·ds))
 * 时间： dt = 2·ds / (v[i] + v[i+1])
 * ```
 *
 * 这与 `RoadRunner/.../MecanumDrive.java` 里 `maxWheelVel=60, maxProfileAccel=60` 的
 * 「时间最优曲线」是同一个模型，用来在编辑器里**离线估算用时**并画速度/进度，不参与控制。
 */

import type { DensePath } from './segs';
import { sampleCurvatures } from './segs';
import type { Pose2d } from './pose2d';
import { angleDiff, clamp } from './pose2d';

/** 驱动限制（默认值对齐 `TeamCode/.../RoadRunner/MecanumDrive.java` 的 `Params`） */
export interface DriveLimits {
  /** 最大平移速度（in/s） */
  readonly maxVel: number;
  /** 最大加速度（in/s²） */
  readonly maxAccel: number;
  /** 最大减速度（in/s²，正数） */
  readonly maxDecel: number;
  /** 最大角速度（rad/s） */
  readonly maxAngVel: number;
  /** 最大角加速度（rad/s²） */
  readonly maxAngAccel: number;
  /** 最大向心加速度（in/s²），限制过弯速度 */
  readonly maxLateralAccel: number;
}

/** 与 `MecanumDrive.Params` 一致的默认限制 */
export const DEFAULT_DRIVE_LIMITS: DriveLimits = {
  maxVel: 60,
  maxAccel: 60,
  maxDecel: 60,
  maxAngVel: Math.PI,
  maxAngAccel: Math.PI,
  maxLateralAccel: 48,
};

/** 一段路径上的速度/时间表（与 `DensePath.samples` 等长） */
export interface SpeedProfile {
  /** 每个采样点的速度（in/s） */
  readonly speeds: readonly number[];
  /** 每个采样点的累计用时（s） */
  readonly times: readonly number[];
  /** 总用时（s） */
  readonly duration: number;
  /** 峰值速度（in/s） */
  readonly maxSpeed: number;
  /** 是否有段触及曲率/角速度限制（用于 UI 提示「被弯道限速」） */
  readonly curvatureLimited: boolean;
}

/** 采样点速度的下限（in/s）：避免曲率尖峰把预演卡死成「原地不动」 */
const MIN_SAMPLE_SPEED = 1;

/**
 * 对稠密路径做最小时间参数化。
 *
 * 限制速度取三者最小值：
 * 1. `maxVel`（以及节点自带的 `speed` 系数）；
 * 2. 向心加速度：`sqrt(maxLateralAccel / κ)`（κ 为行进方向曲率）；
 * 3. 角速度：`maxAngVel / |dθ/ds|`（转向跟不上时，平移就得慢下来）。
 *
 * `speedCaps` / `accelCaps` / `decelCaps` 都是**逐采样点**的绝对上限，用来表达
 * 「这一段用 0.6 倍速跑」：速度、加速度、减速度同时按同一比例缩放，
 * 于是整段的用时按 `1/speed` 放大（与真机上把整段动作调慢的手感一致）。
 */
export function minTimeProfile(
  path: DensePath,
  limits: DriveLimits = DEFAULT_DRIVE_LIMITS,
  speedCaps?: readonly number[],
  accelCaps?: readonly number[],
  decelCaps?: readonly number[],
): SpeedProfile {
  const n = path.samples.length;
  if (n === 0) {
    return { speeds: [], times: [], duration: 0, maxSpeed: 0, curvatureLimited: false };
  }
  if (n === 1 || path.length < 1e-9) {
    return { speeds: [0], times: [0], duration: 0, maxSpeed: 0, curvatureLimited: false };
  }

  const curvatures = sampleCurvatures(path);
  const speeds = new Array<number>(n).fill(limits.maxVel);
  let curvatureLimited = false;

  for (let i = 0; i < n; i += 1) {
    let limit = limits.maxVel;

    // 节点自带的限速系数（`speed` 参数，0.1~1）
    const cap = speedCaps?.[i];
    if (cap !== undefined && cap > 0) limit = Math.min(limit, cap);

    const k = curvatures[i];
    if (k > 1e-6) {
      const vCurve = Math.sqrt(limits.maxLateralAccel / k);
      if (vCurve < limit) {
        limit = vCurve;
        curvatureLimited = true;
      }
    }

    // heading 变化率：相邻采样点的朝向差 / 距离
    if (i > 0) {
      const prev = path.samples[i - 1];
      const cur = path.samples[i];
      const ds = path.cum[i] - path.cum[i - 1];
      if (ds > 1e-6) {
        const dTheta = Math.abs(angleDiff(prev.heading, cur.heading));
        const vHeading = (limits.maxAngVel * ds) / Math.max(dTheta, 1e-9);
        if (vHeading < limit) {
          limit = vHeading;
          curvatureLimited = true;
        }
      }
    }

    speeds[i] = Math.max(0, Math.min(limit, limits.maxVel));
    if (i > 0 && i < n - 1) speeds[i] = Math.max(speeds[i], MIN_SAMPLE_SPEED);
  }

  speeds[0] = 0;
  speeds[n - 1] = 0;

  // 正向：加速能力
  for (let i = 0; i < n - 1; i += 1) {
    const ds = path.cum[i + 1] - path.cum[i];
    const accel = accelCaps?.[i] ?? limits.maxAccel;
    const reachable = Math.sqrt(speeds[i] ** 2 + 2 * Math.max(accel, 0) * Math.max(ds, 0));
    speeds[i + 1] = Math.min(speeds[i + 1], reachable);
  }

  // 反向：刹车能力
  for (let i = n - 1; i > 0; i -= 1) {
    const ds = path.cum[i] - path.cum[i - 1];
    const decel = decelCaps?.[i] ?? limits.maxDecel;
    const reachable = Math.sqrt(speeds[i] ** 2 + 2 * Math.max(decel, 0) * Math.max(ds, 0));
    speeds[i - 1] = Math.min(speeds[i - 1], reachable);
  }

  const times = new Array<number>(n).fill(0);
  let t = 0;
  for (let i = 1; i < n; i += 1) {
    const ds = Math.max(path.cum[i] - path.cum[i - 1], 0);
    const vAvg = (speeds[i - 1] + speeds[i]) / 2;
    const a = Math.max(accelCaps?.[i] ?? limits.maxAccel, 1e-6);
    const dt = vAvg > 1e-6 ? ds / vAvg : Math.sqrt((2 * ds) / a);
    t += dt;
    times[i] = t;
  }

  return {
    speeds,
    times,
    duration: t,
    maxSpeed: speeds.reduce((m, v) => Math.max(m, v), 0),
    curvatureLimited,
  };
}

/**
 * 纯转向（原地）用时：梯形角速度轮廓。
 *
 * `Δθ ≤ ω²/α` 时是三角形（加速到一半就减速），否则是梯形。
 */
export function turnDuration(from: number, to: number, limits: DriveLimits = DEFAULT_DRIVE_LIMITS): number {
  const delta = Math.abs(angleDiff(from, to));
  if (delta < 1e-6) return 0;

  const v = Math.max(limits.maxAngVel, 1e-6);
  const a = Math.max(limits.maxAngAccel, 1e-6);
  if (delta <= (v * v) / a) {
    return 2 * Math.sqrt(delta / a);
  }
  return delta / v + v / a;
}

/** 匀速段（`wait`）用时 */
export function waitDuration(ms: number): number {
  return Math.max(0, ms) / 1000;
}

/** 在速度表里按时间反查：时刻 t（s）→ 累计弧长 d（in） */
export function distanceAtTime(path: DensePath, profile: SpeedProfile, seconds: number): number {
  const t = clamp(seconds, 0, profile.duration);
  const times = profile.times;
  if (times.length < 2 || t <= 0) return 0;
  if (t >= profile.duration) return path.length;

  let lo = 0;
  let hi = times.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid;
  }
  const span = times[hi] - times[lo];
  const k = span < 1e-9 ? 0 : (t - times[lo]) / span;
  return path.cum[lo] + (path.cum[hi] - path.cum[lo]) * k;
}

/** 在速度表里按累计弧长反查：d（in）→ 时刻 t（s） */
export function timeAtDistance(path: DensePath, profile: SpeedProfile, d: number): number {
  const n = path.samples.length;
  if (n === 0) return 0;
  if (d <= 0) return 0;
  if (d >= path.length) return profile.duration;

  let lo = 0;
  let hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (path.cum[mid] <= d) lo = mid;
    else hi = mid;
  }
  const span = path.cum[hi] - path.cum[lo];
  const k = span < 1e-9 ? 0 : (d - path.cum[lo]) / span;
  return profile.times[lo] + (profile.times[hi] - profile.times[lo]) * k;
}

/** 位姿 → 该位姿在路径上的「朝向变化」摘要（调试用） */
export function headingSpan(from: Pose2d, to: Pose2d): number {
  return Math.abs(angleDiff(from.heading, to.heading));
}
