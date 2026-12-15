/**
 * `AutoProgram` → 一条连续可画轨迹（把时间轴上的 motion 节点翻译成 Road Runner 语义的路径）。
 *
 * 这是「MeepMeep 的路径算法」搬进编辑器的入口：
 * - 每个 `robot` 泳道的 motion 节点按 `t.start` 顺序展开；
 * - `motion.followPath` 的 `path`（意图路径点）= 一串 `splineTo`；
 * - `motion.gotoPose` 的 `waypoints` + `target` = 一串 `lineTo`（折线）；
 * - `motion.goToEatPoint` / `goToNearestEatPoint` / `goToShootArea` /
 *   `goToNearestShootAreaAvoidHive` / `goToShootAreaNearestVertices` / `shootAreaApproach` /
 *   `goToStopPose` / `routineMove` / `system.park` 没有显式坐标（或只有语义参数），
 *   用 `fieldGeometry` 里的真值几何（EatPoint / ShootArea / ParkZone / StopPose）现算目标点并夹到场地内；
 * - 旧的 `motion.gotoEatPoint` / `gotoShootArea` / `parkInZone` 作为别名保留；
 * - 每段的 `speed` / `maxSpeed` 参数（0.1~1）作为该段的限速系数参与时间参数化。
 *
 * 产出 `PlannedPath` 后，`FieldView` 直接画线；`nodeRanges` 让 UI 知道每个节点占哪一段。
 */

import type { AutoProgram, ProgramNode } from '../ir';
import { START_POSE_BLUE, START_POSE_RED, nodesInLane } from '../ir';
import type { ParamValue, PoseValue } from '../spec';
import { asPose } from '../spec';
import {
  CHASSIS_HALF_LENGTH_IN,
  FIELD_HALF_SIZE_IN,
  fieldGeometry,
  polygonCentroid,
  rectCenter,
} from '../fieldGeometry';
import type { FieldGeometry, Vec2 } from '../fieldGeometry';
import type { DriveLimits } from './profile';
import { DEFAULT_DRIVE_LIMITS } from './profile';
import { PathBuilder } from './builder';
import type { PlannedPath } from './builder';
import type { Pose2d } from './pose2d';

/** 计划里每个 IR 节点的摘要 */
export interface ProgramPlanNode {
  readonly nodeId: string;
  readonly action: string;
  readonly title: string;
  readonly startT: number;
  readonly endT: number;
  readonly moveIn: number;
  readonly kind: 'move' | 'turn' | 'wait' | 'none';
  /** 目标点（若可解析） */
  readonly target: { readonly x: number; readonly y: number } | null;
}

/** `planProgram` 的完整产出 */
export interface ProgramPlan {
  /** 轨迹；程序里没有任何可解析的移动时是 `null` */
  readonly plan: PlannedPath | null;
  readonly nodes: readonly ProgramPlanNode[];
  /** 起点位姿（队色决定） */
  readonly start: Pose2d;
  readonly warnings: readonly string[];
}

// ============================================================ 参数取值

function numParam(node: ProgramNode, key: string, fallback: number): number {
  const raw = node.params[key];
  return typeof raw === 'number' && Number.isFinite(raw) ? raw : fallback;
}

function boolParam(node: ProgramNode, key: string, fallback: boolean): boolean {
  const raw = node.params[key];
  return typeof raw === 'boolean' ? raw : fallback;
}

function strParam(node: ProgramNode, key: string, fallback: string): string {
  const raw = node.params[key];
  return typeof raw === 'string' ? raw : fallback;
}

function poseParam(node: ProgramNode, key: string): PoseValue | null {
  const raw: ParamValue | undefined = node.params[key];
  return raw === undefined ? null : asPose(raw);
}

function poseListParam(node: ProgramNode, key: string): PoseValue[] {
  const raw = node.params[key];
  if (!Array.isArray(raw)) return [];
  const out: PoseValue[] = [];
  for (const item of raw) {
    const p = asPose(item);
    if (p !== null) out.push(p);
  }
  return out;
}

/** 夹到场地内（留半个机身长度，避免贴边压线） */
function clampToField(x: number, y: number, margin = CHASSIS_HALF_LENGTH_IN): Vec2 {
  const limit = FIELD_HALF_SIZE_IN - margin;
  return [Math.max(-limit, Math.min(limit, x)), Math.max(-limit, Math.min(limit, y))];
}

/** 朝向场地中心（去边界取球/射门时车头朝里，符合直觉） */
function headingTowardCenter(x: number, y: number): number {
  return Math.atan2(-y, -x);
}

// ============================================================ 语义目标解析

/** 取球点：按「最近」或「最远」策略选一个，再夹进场地；`visited` 里的点优先跳过 */
function resolveEatPoint(
  geo: FieldGeometry,
  from: Pose2d,
  which: string,
  visited: ReadonlySet<string> = new Set(),
): { target: Pose2d; name: string } | null {
  if (geo.eatPoints.length === 0) return null;
  const unvisited = geo.eatPoints.filter((p) => !visited.has(p.name));
  const pool = unvisited.length > 0 ? unvisited : geo.eatPoints;
  const scored = pool.map((p) => ({
    point: p,
    dist: Math.hypot(p.x - from.x, p.y - from.y),
  }));
  scored.sort((a, b) => (which === 'FARTHEST' ? b.dist - a.dist : a.dist - b.dist));
  const pick = scored[0];
  const [cx, cy] = clampToField(pick.point.x, pick.point.y);
  return {
    target: { x: cx, y: cy, heading: headingTowardCenter(cx, cy) },
    name: pick.point.name,
  };
}

/** 取球点：按 1 起编号直接取（`motion.goToEatPoint.pointIndex`） */
function resolveEatPointByIndex(
  geo: FieldGeometry,
  index: number,
): { target: Pose2d; name: string } | null {
  const point = geo.eatPoints[index - 1];
  if (point === undefined) return null;
  const [cx, cy] = clampToField(point.x, point.y);
  return {
    target: { x: cx, y: cy, heading: headingTowardCenter(cx, cy) },
    name: point.name,
  };
}

/**
 * 射门区：`areaIndex`（1 = FIRST，2 = SECOND）优先；缺省时沿用旧的 `area`
 * （偶数走第一射区、奇数走第二射区），`mode === 'NEAREST'` 时按中心取最近那块。
 */
function resolveShootArea(
  geo: FieldGeometry,
  from: Pose2d,
  area: number,
  mode: string,
  areaIndex?: number,
): { target: Pose2d; name: string } {
  const candidates = [
    { poly: geo.shootFirstArea, name: 'ShootFirstArea' },
    { poly: geo.shootSecondArea, name: 'ShootSecondArea' },
  ];
  let preferred = area % 2 === 0 ? candidates[0] : candidates[1];
  if (areaIndex !== undefined) preferred = areaIndex === 2 ? candidates[1] : candidates[0];
  let chosen = preferred;
  if (mode === 'NEAREST' && areaIndex === undefined) {
    const dist = (p: Vec2): number => Math.hypot(p[0] - from.x, p[1] - from.y);
    chosen = dist(polygonCentroid(candidates[0].poly.points)) <= dist(polygonCentroid(candidates[1].poly.points))
      ? candidates[0]
      : candidates[1];
  }
  const centroid = polygonCentroid(chosen.poly.points);
  const [cx, cy] = clampToField(centroid[0], centroid[1]);
  return { target: { x: cx, y: cy, heading: headingTowardCenter(cx, cy) }, name: chosen.name };
}

/** 发射区最近顶点（很直白的解法：比较两个 5 边形的全部顶点） */
function resolveShootAreaNearestVertex(
  geo: FieldGeometry,
  from: Pose2d,
): { target: Pose2d; name: string } {
  const candidates = [
    { poly: geo.shootFirstArea, name: 'ShootFirstArea' },
    { poly: geo.shootSecondArea, name: 'ShootSecondArea' },
  ];
  let best: { name: string; x: number; y: number; dist: number } | null = null;
  for (const c of candidates) {
    for (const v of c.poly.points) {
      const dist = Math.hypot(v[0] - from.x, v[1] - from.y);
      if (best === null || dist < best.dist) best = { name: c.name, x: v[0], y: v[1], dist };
    }
  }
  if (best === null) {
    return {
      target: { x: geo.stopPose.x, y: geo.stopPose.y, heading: geo.stopPose.heading },
      name: 'StopPose',
    };
  }
  const [cx, cy] = clampToField(best.x, best.y);
  return {
    target: { x: cx, y: cy, heading: headingTowardCenter(cx, cy) },
    name: `${best.name} 顶点`,
  };
}

/** 停车区：显式 parkPose 优先，否则取最近的 ParkZone 中心 */
function resolvePark(
  geo: FieldGeometry,
  from: Pose2d,
  node: ProgramNode,
): { target: Pose2d; name: string } {
  const explicit = poseParam(node, 'parkPose');
  if (explicit !== null) {
    const [cx, cy] = clampToField(explicit.x, explicit.y);
    return { target: { x: cx, y: cy, heading: explicit.heading }, name: 'parkPose' };
  }
  const zones = geo.parkZones;
  if (zones.length === 0) {
    return { target: { x: geo.stopPose.x, y: geo.stopPose.y, heading: geo.stopPose.heading }, name: 'StopPose' };
  }
  const scored = zones.map((z) => {
    const c = rectCenter(z.rect);
    return { name: z.id, dist: Math.hypot(c[0] - from.x, c[1] - from.y), center: c };
  });
  scored.sort((a, b) => a.dist - b.dist);
  const [cx, cy] = clampToField(scored[0].center[0], scored[0].center[1]);
  return { target: { x: cx, y: cy, heading: geo.stopPose.heading }, name: scored[0].name };
}

// ============================================================ 主流程

/** 机器人泳道里参与规划的节点（顺序 = 名义时刻顺序） */
export function plannedMotionNodes(program: AutoProgram): ProgramNode[] {
  return nodesInLane(program, 'robot')
    .filter((n) => n.disabled !== true)
    .slice()
    .sort((a, b) => a.t.start - b.t.start);
}

/** 起点位姿：优先用 `fieldGeometry` 的真值，退化时用 IR 常量 */
function startPoseOf(program: AutoProgram, geo: FieldGeometry): Pose2d {
  if (geo.startPose !== undefined) {
    return { x: geo.startPose.x, y: geo.startPose.y, heading: geo.startPose.heading };
  }
  const fallback = program.teamColor === 'RED' ? START_POSE_RED : START_POSE_BLUE;
  return { x: fallback.x, y: fallback.y, heading: fallback.heading };
}

/**
 * 把一个程序规划成一条轨迹。
 *
 * 没有任何可解析的移动时 `plan` 为 `null`（UI 照旧只画计划圈）。
 */
export function planProgram(
  program: AutoProgram,
  options: { readonly limits?: DriveLimits } = {},
): ProgramPlan {
  const limits = options.limits ?? DEFAULT_DRIVE_LIMITS;
  const geo = fieldGeometry(program.teamColor);
  const start = startPoseOf(program, geo);
  const builder = new PathBuilder(start, limits);
  const warnings: string[] = [];
  const summaries: ProgramPlanNode[] = [];
  /** 已经去过的取球点（`goToNearestEatPoint` 只挑没去过的） */
  const visitedEat = new Set<string>();

  for (const node of plannedMotionNodes(program)) {
    const title = node.title ?? node.action;
    builder.withNode(node.id, title);
    let kind: ProgramPlanNode['kind'] = 'none';
    let target: { x: number; y: number } | null = null;

    switch (node.action) {
      case 'motion.followPath': {
        const pts = poseListParam(node, 'path');
        if (pts.length === 0) {
          warnings.push(`${title}：\`path\` 为空，未生成轨迹`);
          break;
        }
        builder.speed(numParam(node, 'speed', 0.75));
        if (boolParam(node, 'reverse', false)) warnings.push(`${title}：倒车（reverse）只影响真机，预演按正向画`);
        for (const p of pts) {
          builder.splineTo({ x: p.x, y: p.y, heading: p.heading });
        }
        const last = pts[pts.length - 1];
        target = { x: last.x, y: last.y };
        kind = 'move';
        break;
      }

      case 'motion.gotoPose': {
        const targetPose = poseParam(node, 'target');
        const waypoints = poseListParam(node, 'waypoints');
        if (targetPose === null && waypoints.length === 0) {
          warnings.push(`${title}：没有 target/waypoints，未生成轨迹`);
          break;
        }
        builder.speed(numParam(node, 'speed', 0.7));
        const headingLock = boolParam(node, 'headingLock', false);
        for (const p of waypoints) {
          if (headingLock) builder.strafeTo(p.x, p.y);
          else builder.lineToLinearHeading({ x: p.x, y: p.y, heading: p.heading });
        }
        if (targetPose !== null) {
          if (headingLock) builder.strafeTo(targetPose.x, targetPose.y);
          else builder.lineToLinearHeading({ x: targetPose.x, y: targetPose.y, heading: targetPose.heading });
          target = { x: targetPose.x, y: targetPose.y };
        } else {
          const last = waypoints[waypoints.length - 1];
          target = { x: last.x, y: last.y };
        }
        kind = 'move';
        break;
      }

      case 'motion.goToEatPoint': {
        const index = Math.round(numParam(node, 'pointIndex', 1));
        const resolved = resolveEatPointByIndex(geo, index);
        if (resolved === null) {
          warnings.push(`${title}：集球点 ${index} 不存在，未生成轨迹`);
          break;
        }
        visitedEat.add(resolved.name);
        builder.speed(numParam(node, 'maxSpeed', 0.8));
        builder.lineToLinearHeading(resolved.target);
        target = { x: resolved.target.x, y: resolved.target.y };
        kind = 'move';
        break;
      }

      case 'motion.goToNearestEatPoint':
      case 'motion.gotoEatPoint': {
        const which = strParam(node, 'which', 'UNVISITED');
        const resolved = resolveEatPoint(
          geo,
          builder.pose,
          which === 'FARTHEST' ? 'FARTHEST' : 'NEAREST',
          visitedEat,
        );
        if (resolved === null) {
          warnings.push(`${title}：几何里没有取球点`);
          break;
        }
        visitedEat.add(resolved.name);
        builder.speed(numParam(node, 'maxSpeed', 0.8));
        builder.lineToLinearHeading(resolved.target);
        if (node.action === 'motion.goToNearestEatPoint' || boolParam(node, 'avoidHive', true)) {
          warnings.push(`${title}：绕蜂巢约束未参与几何规划（直线预演）→ ${resolved.name}`);
        }
        target = { x: resolved.target.x, y: resolved.target.y };
        kind = 'move';
        break;
      }

      case 'motion.goToShootArea':
      case 'motion.gotoShootArea':
      case 'motion.shootAreaApproach': {
        const areaIndexRaw = numParam(node, 'areaIndex', NaN);
        const areaIndex = Number.isFinite(areaIndexRaw) ? Math.round(areaIndexRaw) : undefined;
        const resolved = resolveShootArea(
          geo,
          builder.pose,
          numParam(node, 'area', 0),
          strParam(node, 'mode', 'AUTO'),
          areaIndex,
        );
        builder.speed(numParam(node, 'maxSpeed', 0.8));
        builder.lineToLinearHeading(resolved.target);
        if (boolParam(node, 'throughHive', false) || boolParam(node, 'viaHive', false)) {
          warnings.push(`${title}：绕蜂巢（throughHive/viaHive）未建模（直线预演）→ ${resolved.name}`);
        }
        target = { x: resolved.target.x, y: resolved.target.y };
        kind = 'move';
        break;
      }

      case 'motion.goToNearestShootAreaAvoidHive': {
        const resolved = resolveShootArea(geo, builder.pose, 0, 'NEAREST');
        builder.speed(numParam(node, 'maxSpeed', 0.8));
        builder.lineToLinearHeading(resolved.target);
        warnings.push(`${title}：绕蜂巢（avoidHive）未建模（直线预演）→ ${resolved.name}`);
        target = { x: resolved.target.x, y: resolved.target.y };
        kind = 'move';
        break;
      }

      case 'motion.goToShootAreaNearestVertices': {
        const resolved = resolveShootAreaNearestVertex(geo, builder.pose);
        builder.speed(numParam(node, 'maxSpeed', 0.8));
        builder.lineToLinearHeading(resolved.target);
        target = { x: resolved.target.x, y: resolved.target.y };
        kind = 'move';
        break;
      }

      case 'motion.goToStopPose': {
        const targetPose = poseParam(node, 'target') ?? geo.stopPose;
        builder.speed(numParam(node, 'maxSpeed', 0.8));
        builder.lineToLinearHeading({
          x: targetPose.x,
          y: targetPose.y,
          heading: targetPose.heading,
        });
        target = { x: targetPose.x, y: targetPose.y };
        kind = 'move';
        break;
      }

      case 'motion.routineMove': {
        const targetPose = poseParam(node, 'target');
        if (targetPose === null) {
          warnings.push(`${title}：没有 target 位姿，未生成轨迹`);
          break;
        }
        builder.speed(numParam(node, 'maxSpeed', 0.8));
        builder.lineToLinearHeading({ x: targetPose.x, y: targetPose.y, heading: targetPose.heading });
        target = { x: targetPose.x, y: targetPose.y };
        kind = 'move';
        break;
      }

      case 'motion.parkInZone':
      case 'system.park': {
        const resolved = resolvePark(geo, builder.pose, node);
        builder.speed(numParam(node, 'maxSpeed', 0.8));
        builder.lineToLinearHeading(resolved.target);
        target = { x: resolved.target.x, y: resolved.target.y };
        kind = 'move';
        break;
      }

      default:
        // 非移动 action：不产生轨迹；条件类 action 的耗时由真机决定
        break;
    }

    if (kind === 'move') {
      summaries.push({
        nodeId: node.id,
        action: node.action,
        title,
        startT: node.t.start / 1000,
        endT: (node.t.start + node.t.dur) / 1000,
        moveIn: 0, // build() 后回填
        kind,
        target,
      });
    }
  }

  if (summaries.length === 0) {
    return { plan: null, nodes: [], start, warnings };
  }

  const plan = builder.build();

  // 回填每个节点的位移（来自 nodeRanges）
  const nodes: ProgramPlanNode[] = summaries.map((s) => {
    const range = plan.nodeRanges[s.nodeId];
    return { ...s, moveIn: range === undefined ? 0 : Math.max(0, range.endD - range.startD) };
  });

  return { plan, nodes, start, warnings: [...warnings, ...plan.warnings] };
}

/** 取某个 IR 节点在计划中的时间区间（秒）；没有则 `null` */
export function planRangeOf(
  plan: PlannedPath,
  nodeId: string,
): { startT: number; endT: number; startD: number; endD: number } | null {
  const r = plan.nodeRanges[nodeId];
  return r === undefined ? null : { startT: r.startT, endT: r.endT, startD: r.startD, endD: r.endD };
}
