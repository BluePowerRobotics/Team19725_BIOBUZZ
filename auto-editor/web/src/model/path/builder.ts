/**
 * 路径构造器 —— 对齐 Road Runner 的 `TrajectoryActionBuilder` / `PathBuilder` 语义。
 *
 * 用法（和 RR 里写自动几乎一一对应）：
 * ```ts
 * const plan = new PathBuilder(start)
 *   .turnTo(0)                       // 原地转向（= turnTo）
 *   .strafeTo(-32, -36)              // 位置直线，heading 不变（= strafeTo / lineToConstantHeading）
 *   .lineToLinearHeading({...})      // 位置直线 + heading 线性插值
 *   .splineTo({...}, 90)             // 三次 Hermite（= splineTo(pose, tangent)）
 *   .build();
 * ```
 *
 * `build()` 的输出是**可画的**：稠密采样 + 每步用时 + 每个 IR 节点对应的弧长/时间区间。
 * 它只做预演，不参与机器人控制。
 */

import type { DensePath, HeadingMode, Segment } from './segs';
import { buildDensePath, emptyDensePath, poseAtDistance } from './segs';
import type { DriveLimits, SpeedProfile } from './profile';
import {
  DEFAULT_DRIVE_LIMITS,
  distanceAtTime,
  minTimeProfile,
  timeAtDistance,
  turnDuration,
} from './profile';
import type { Pose2d } from './pose2d';
import { angleDiff, clamp } from './pose2d';

/** 一步的类型 */
export type StepKind = 'move' | 'turn' | 'wait';

/** 计划里的「一步」：一条移动段、一次原地转向、或一段等待 */
export interface PlanStep {
  readonly kind: StepKind;
  /** 来自哪个 IR 节点（手工构造路径时为 null） */
  readonly nodeId: string | null;
  readonly label: string;
  readonly from: Pose2d;
  readonly to: Pose2d;
  /** 起点弧长（in） */
  readonly startD: number;
  /** 终点弧长（in） */
  readonly endD: number;
  /** 起始时刻（s，相对计划开始） */
  readonly startT: number;
  /** 结束时刻（s） */
  readonly endT: number;
  /** 位移（in）；turn/wait 为 0 */
  readonly moveIn: number;
}

/** 路径上的一个「路点」（用于画刻度、方向箭头、幽灵车） */
export interface PathWaypoint {
  readonly pose: Pose2d;
  /** 弧长（in） */
  readonly d: number;
  /** 时刻（s） */
  readonly t: number;
  readonly kind: StepKind | 'start';
  readonly nodeId: string | null;
}

/** 计划中的一个采样点（画线 + 进度用） */
export interface PlanSample {
  readonly pose: Pose2d;
  /** 弧长（in） */
  readonly d: number;
  /** 时刻（s） */
  readonly t: number;
  /** 速度（in/s） */
  readonly v: number;
}

/** 构造器输出：一条完整、可画、可估时的自动路径 */
export interface PlannedPath {
  readonly start: Pose2d;
  readonly steps: readonly PlanStep[];
  readonly waypoints: readonly PathWaypoint[];
  readonly samples: readonly PlanSample[];
  /** 稠密路径（弧长查询用） */
  readonly path: DensePath;
  readonly profile: SpeedProfile;
  /** 总位移（in） */
  readonly distanceIn: number;
  /** 总用时（s） */
  readonly duration: number;
  readonly maxSpeed: number;
  readonly limits: DriveLimits;
  /** 节点 id → 弧长/时间区间（时间轴联动用） */
  readonly nodeRanges: Readonly<Record<string, { readonly startD: number; readonly endD: number; readonly startT: number; readonly endT: number }>>;
  readonly warnings: readonly string[];
}

interface PendingSeg {
  readonly type: 'seg';
  readonly seg: Segment;
  readonly nodeId: string | null;
  readonly label: string;
  /** 该段的速度上限系数（0.05~1，乘到 `limits.maxVel` 上） */
  readonly speed: number;
}

interface PendingTurn {
  readonly type: 'turn';
  readonly from: Pose2d;
  readonly to: Pose2d;
  readonly nodeId: string | null;
  readonly label: string;
}

interface PendingWait {
  readonly type: 'wait';
  readonly from: Pose2d;
  readonly ms: number;
  readonly nodeId: string | null;
  readonly label: string;
}

type Pending = PendingSeg | PendingTurn | PendingWait;

/** 路径构造器：链式 API，末尾 `build()` */
export class PathBuilder {
  private cursor: Pose2d;
  private readonly startPose: Pose2d;
  private readonly pending: Pending[] = [];
  private readonly limits: DriveLimits;
  private nodeId: string | null = null;
  private label = '';
  private speedScale = 1;
  private readonly warnings: string[] = [];
  private readonly nodeRanges: Record<string, { startD: number; endD: number; startT: number; endT: number }> = {};

  constructor(start: Pose2d, limits: DriveLimits = DEFAULT_DRIVE_LIMITS) {
    this.cursor = start;
    this.startPose = start;
    this.limits = limits;
  }

  /** 给接下来追加的步骤打上 IR 节点标号（缺失则归到 null） */
  withNode(nodeId: string | null, label = ''): this {
    this.nodeId = nodeId;
    this.label = label;
    return this;
  }

  /**
   * 给接下来追加的移动段设速度系数（对应 IR 的 `speed` 参数，0.1~1）。
   *
   * 只影响**预演限速**：乘到 `maxWheelVel` 上参与时间参数化，与真机上
   * `*Action` 里把 `maxVel` 按系数缩小的做法一致。
   */
  speed(factor: number): this {
    this.speedScale = clamp(factor, 0.05, 1);
    return this;
  }

  /** 当前光标位姿 */
  get pose(): Pose2d {
    return this.cursor;
  }

  /** 位置直线、heading 不变（= `strafeTo` / `lineToConstantHeading`） */
  strafeTo(x: number, y: number): this {
    return this.pushLine({ x, y, heading: this.cursor.heading });
  }

  /** RR 的 `strafeToConstantHeading`：位置直线、heading 锁死 */
  strafeToConstantHeading(x: number, y: number): this {
    return this.strafeTo(x, y);
  }

  /** 位置直线，heading 线性插值到目标（= `lineToLinearHeading`） */
  lineToLinearHeading(target: Pose2d): this {
    return this.pushLine(target);
  }

  /** 到目标点后保持朝向（别名，语义同 `strafeTo`） */
  lineToConstantHeading(x: number, y: number): this {
    return this.strafeTo(x, y);
  }

  /** 三次 Hermite 样条到目标（= `splineTo`）；切向缺省取端点 heading 方向 */
  splineTo(target: Pose2d, tangentDeg?: number): this {
    const seg: Segment =
      tangentDeg === undefined
        ? { kind: 'spline', from: this.cursor, to: { ...target, heading: target.heading } }
        : {
            kind: 'spline',
            from: this.cursor,
            to: { ...target, heading: target.heading },
            tangent1Deg: tangentDeg,
          };
    this.pending.push({ type: 'seg', seg, nodeId: this.nodeId, label: this.label, speed: this.speedScale });
    this.cursor = seg.to;
    return this;
  }

  /** 原地转向（= `turnTo`），不产生位移 */
  turnTo(heading: number): this {
    const from = this.cursor;
    const to: Pose2d = { ...from, heading };
    this.pending.push({ type: 'turn', from, to, nodeId: this.nodeId, label: this.label });
    this.cursor = to;
    return this;
  }

  /** 相对转向（= `turn(Δ)`），负值右转 */
  turn(angleRad: number): this {
    return this.turnTo(this.cursor.heading + angleRad);
  }

  // ---------------------------------------------------------------- RR 兼容糖

  /** 通用直线：位置直线，`headingMode` 决定朝向怎么插值 */
  lineTo(target: Pose2d, headingMode: HeadingMode): this {
    const to: Pose2d = { ...target };
    this.pending.push({
      type: 'seg',
      seg: { kind: 'line', from: this.cursor, to, headingMode },
      nodeId: this.nodeId,
      speed: this.speedScale,
      label: this.label,
    });
    this.cursor = to;
    return this;
  }

  /** 通用样条：位置三次 Hermite，`headingMode` 决定朝向怎么插值 */
  splineToHeading(target: Pose2d, headingMode: HeadingMode, tangentDeg?: number): this {
    const to: Pose2d = { ...target };
    const seg: Segment =
      tangentDeg === undefined
        ? { kind: 'spline', from: this.cursor, to, headingMode }
        : { kind: 'spline', from: this.cursor, to, headingMode, tangent1Deg: tangentDeg };
    this.pending.push({ type: 'seg', seg, nodeId: this.nodeId, label: this.label, speed: this.speedScale });
    this.cursor = to;
    return this;
  }

  /** `lineToX` 的四种变体（`tangent` = 航向跟随行进方向） */
  lineToX(x: number, mode: 'tangent' | HeadingMode, headingRad = 0): this {
    const heading =
      mode === 'tangent' ? (x >= this.cursor.x ? 0 : Math.PI) : mode === 'constant' ? this.cursor.heading : headingRad;
    return this.lineTo({ x, y: this.cursor.y, heading }, mode === 'tangent' ? 'constant' : mode);
  }

  /** `lineToY` 的四种变体 */
  lineToY(y: number, mode: 'tangent' | HeadingMode, headingRad = 0): this {
    const heading =
      mode === 'tangent'
        ? y >= this.cursor.y
          ? Math.PI / 2
          : -Math.PI / 2
        : mode === 'constant'
          ? this.cursor.heading
          : headingRad;
    return this.lineTo({ x: this.cursor.x, y, heading }, mode === 'tangent' ? 'constant' : mode);
  }

  /** `strafeToLinearHeading` */
  strafeToLinearHeading(x: number, y: number, heading: number): this {
    return this.lineTo({ x, y, heading }, 'linear');
  }

  /** `strafeToSplineHeading` */
  strafeToSplineHeading(x: number, y: number, heading: number): this {
    return this.lineTo({ x, y, heading }, 'spline');
  }

  /** `splineToConstantHeading` */
  splineToConstantHeading(x: number, y: number, tangentDeg?: number): this {
    return this.splineToHeading({ x, y, heading: this.cursor.heading }, 'constant', tangentDeg);
  }

  /** `splineToLinearHeading` */
  splineToLinearHeading(target: Pose2d, tangentDeg?: number): this {
    return this.splineToHeading(target, 'linear', tangentDeg);
  }

  /** `splineToSplineHeading` */
  splineToSplineHeading(target: Pose2d, tangentDeg?: number): this {
    return this.splineToHeading(target, 'spline', tangentDeg);
  }

  /** 原地等一会儿（= `waitSeconds`） */
  wait(ms: number): this {
    this.pending.push({ type: 'wait', from: this.cursor, ms, nodeId: this.nodeId, label: this.label });
    return this;
  }

  private pushLine(target: Pose2d): this {
    const to: Pose2d = { ...target };
    this.pending.push({
      type: 'seg',
      seg: { kind: 'line', from: this.cursor, to },
      nodeId: this.nodeId,
      speed: this.speedScale,
      label: this.label,
    });
    this.cursor = to;
    return this;
  }

  /** 组装：稠密采样 → 速度轮廓 → 逐步计时 */
  build(): PlannedPath {
    const segs: Segment[] = [];
    const segSpeeds: number[] = [];
    for (const item of this.pending) {
      if (item.type === 'seg') {
        segs.push(item.seg);
        segSpeeds.push(item.speed);
      }
    }

    const path = segs.length > 0 ? buildDensePath(segs) : emptyDensePath(this.startPose);

    // 每个采样点的限速：段的 `speed` 系数 × 最大平移速度
    // 加速度/减速度同步按同一系数缩放 → 整段用时按 1/speed 拉伸（与真机调慢的手感一致）
    const caps = new Array<number>(path.samples.length).fill(this.limits.maxVel);
    const accCaps = new Array<number>(path.samples.length).fill(this.limits.maxAccel);
    const decCaps = new Array<number>(path.samples.length).fill(this.limits.maxDecel);
    path.segRanges.forEach((range, idx) => {
      const speed = segSpeeds[idx] ?? 1;
      for (let i = range.startIndex; i <= range.endIndex; i += 1) {
        caps[i] = this.limits.maxVel * speed;
        accCaps[i] = this.limits.maxAccel * speed;
        decCaps[i] = this.limits.maxDecel * speed;
      }
    });

    const profile = minTimeProfile(path, this.limits, caps, accCaps, decCaps);

    // 采样点 → 所在段（用于把转向/等待的额外时间摊到后面）
    const segIndexBySample = new Array<number>(path.samples.length).fill(-1);
    for (let s = 0; s < path.segRanges.length; s += 1) {
      const { startIndex, endIndex } = path.segRanges[s];
      for (let i = startIndex; i <= endIndex; i += 1) segIndexBySample[i] = s;
    }

    // 逐步计算时间：转向/等待是「零位移的时间块」，加在后续段的起点上
    const extraBySeg = new Array<number>(segs.length).fill(0);
    const steps: PlanStep[] = [];
    const waypoints: PathWaypoint[] = [
      { pose: this.startPose, d: 0, t: 0, kind: 'start', nodeId: null },
    ];

    let segCursor = 0;
    let extra = 0;

    for (const item of this.pending) {
      if (item.type === 'seg') {
        const range = path.segRanges[segCursor];
        const startD = range === undefined ? 0 : path.cum[range.startIndex];
        const endD = range === undefined ? 0 : path.cum[range.endIndex];
        extraBySeg[segCursor] = extra;

        const startT = extra + timeAtDistance(path, profile, startD);
        const endT = extra + timeAtDistance(path, profile, endD);
        steps.push({
          kind: 'move',
          nodeId: item.nodeId,
          label: item.label,
          from: item.seg.from,
          to: item.seg.to,
          startD,
          endD,
          startT,
          endT,
          moveIn: Math.max(0, endD - startD),
        });
        waypoints.push({ pose: item.seg.to, d: endD, t: endT, kind: 'move', nodeId: item.nodeId });
        segCursor += 1;
        continue;
      }

      if (item.type === 'turn') {
        const dur = turnDuration(item.from.heading, item.to.heading, this.limits);
        const d = path.segRanges.length > 0 && segCursor > 0 ? path.cum[path.segRanges[segCursor - 1].endIndex] : 0;
        steps.push({
          kind: 'turn',
          nodeId: item.nodeId,
          label: item.label,
          from: item.from,
          to: item.to,
          startD: d,
          endD: d,
          startT: extra,
          endT: extra + dur,
          moveIn: 0,
        });
        waypoints.push({ pose: item.to, d, t: extra + dur, kind: 'turn', nodeId: item.nodeId });
        extra += dur;
        continue;
      }

      const dur = Math.max(0, item.ms) / 1000;
      const d = path.segRanges.length > 0 && segCursor > 0 ? path.cum[path.segRanges[segCursor - 1].endIndex] : 0;
      steps.push({
        kind: 'wait',
        nodeId: item.nodeId,
        label: item.label,
        from: item.from,
        to: item.from,
        startD: d,
        endD: d,
        startT: extra,
        endT: extra + dur,
        moveIn: 0,
      });
      extra += dur;
    }

    const samples: PlanSample[] = path.samples.map((pose, i) => ({
      pose,
      d: path.cum[i],
      t: (extraBySeg[Math.max(0, segIndexBySample[i])] ?? 0) + (profile.times[i] ?? 0),
      v: profile.speeds[i] ?? 0,
    }));

    // 节点区间汇总
    for (const step of steps) {
      if (step.nodeId === null) continue;
      const prev = this.nodeRanges[step.nodeId];
      this.nodeRanges[step.nodeId] = {
        startD: prev === undefined ? step.startD : Math.min(prev.startD, step.startD),
        endD: prev === undefined ? step.endD : Math.max(prev.endD, step.endD),
        startT: prev === undefined ? step.startT : Math.min(prev.startT, step.startT),
        endT: prev === undefined ? step.endT : Math.max(prev.endT, step.endT),
      };
    }

    const duration = extra + profile.duration;

    // 自检：出场地 / 超时
    for (const s of samples) {
      if (Math.abs(s.pose.x) > 72 || Math.abs(s.pose.y) > 72) {
        this.warnings.push(`路径点 (${s.pose.x.toFixed(1)}, ${s.pose.y.toFixed(1)}) 超出场地边界`);
        break;
      }
    }
    if (duration > 30) this.warnings.push(`计划用时 ${duration.toFixed(1)} s，超出自动阶段 30 s 限制`);
    if (profile.curvatureLimited) this.warnings.push('部分路段被曲率/角速度限制降速（速度轮廓非纯梯形）');

    return {
      start: this.startPose,
      steps,
      waypoints,
      samples,
      path,
      profile,
      distanceIn: path.length,
      duration,
      maxSpeed: profile.maxSpeed,
      limits: this.limits,
      nodeRanges: this.nodeRanges,
      warnings: this.warnings,
    };
  }
}

/** 计划在时刻 `t`（s）的位姿 */
export function poseAtTime(plan: PlannedPath, t: number): Pose2d {
  const d = distanceAtTime(plan.path, plan.profile, t);
  return poseAtDistance(plan.path, d);
}

/** 计划在时刻 `t` 的进度（0..1） */
export function progressAtTime(plan: PlannedPath, t: number): number {
  if (plan.duration < 1e-9) return 1;
  return Math.min(1, Math.max(0, t / plan.duration));
}

/** 一条直线「够不够一格」之类的粗查：返回计划经过的位姿序列（路点） */
export function waypointPoses(plan: PlannedPath): Pose2d[] {
  return plan.waypoints.map((w) => w.pose);
}

/** 计划里某个节点的位移（in） */
export function nodeDistance(plan: PlannedPath, nodeId: string): number {
  const r = plan.nodeRanges[nodeId];
  return r === undefined ? 0 : Math.max(0, r.endD - r.startD);
}

/** 距离原始起点（沿弧长）多远：用于「下一个路点」提示 */
export function nextWaypoint(plan: PlannedPath, d: number): PathWaypoint | null {
  for (const w of plan.waypoints) {
    if (w.d > d + 0.5) return w;
  }
  return null;
}

/** 计划末位姿（= 最后一步的目标） */
export function finalPose(plan: PlannedPath): Pose2d {
  const last = plan.waypoints[plan.waypoints.length - 1];
  return last === undefined ? plan.start : last.pose;
}

/** 从当前位姿到某位姿的「直线一步」用时估算（不含路径构造，给参数摘要用） */
export function straightMoveTime(from: Pose2d, to: Pose2d, limits: DriveLimits = DEFAULT_DRIVE_LIMITS): number {
  const builder = new PathBuilder(from, limits);
  builder.lineToLinearHeading(to);
  return builder.build().duration;
}

/** 朝向差（弧度，带符号） —— 供 UI 显示 */
export function headingDelta(from: Pose2d, to: Pose2d): number {
  return angleDiff(from.heading, to.heading);
}
