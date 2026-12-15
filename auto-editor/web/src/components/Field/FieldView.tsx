/**
 * 场地视图 —— 底图（`RoomMap`）+ 运行态叠加层。
 *
 * 叠加层内容：
 * 1. **计划路径**（`planProgram(program)` 算出的连续轨迹：样条/直线 + 方向箭头 + 路点航向 + 幽灵车体，
 *    已完成段实线、未执行段虚线；程序里没有可解析的移动时退回到「目标虚线圈」）；
 * 2. **我方机器人**（队色实心 `RobotIcon`）；
 * 3. **已走过轨迹**（`trail`，蓝色渐细折线）；
 * 4. **队友位姿**（橙色 + 「推定」前缀 —— CONTRACT §4.3：队友位姿不可得，只能推定）；
 * 5. **禁区高亮**（`allyZones` 里 `startMs <= now <= endMs` 的矩形，橙色半透明 + 斜纹）。
 *
 * 坐标系：英寸、y 向上。所有几何节点都放在 `RoomMap` 的 `scale(1,-1)` 组里；
 * 文字单独放在不翻转的组里（本组件自己 wrap，因为叠加层文字也要正着显示）。
 */

import { useId, useMemo } from 'react';
import type { ReactElement } from 'react';
import type { AllyZoneRecipe, AutoProgram, ProgramNode, TeamColor } from '../../model/ir';
import { nodeEnd } from '../../model/ir';
import { asPose } from '../../model/spec';
import type { PoseValue } from '../../model/spec';
import type { Vec2 } from '../../model/fieldGeometry';
import { fieldGeometry, polyToPointsAttr, toDegrees } from '../../model/fieldGeometry';
import { planProgram } from '../../model/path/programPlan';
import type { ProgramPlan } from '../../model/path/programPlan';
import { RoomMap } from './RoomMap';
import { RobotIcon } from './RobotIcon';
import { PlannedPathLayer } from './PlannedPath';
import './FieldView.css';

/** 一个「计划目标点」：从某个节点推出的目的地 */
export interface PlannedTarget {
  /** 来源节点 id */
  readonly nodeId: string;
  /** 节点标题（用于标签） */
  readonly label: string;
  /** 目标点（英寸） */
  readonly x: number;
  readonly y: number;
  /** 是否是停靠点 */
  readonly isPark: boolean;
}

export interface FieldViewProps {
  /** 我方当前位姿（英寸 + 弧度）；`null` 表示未知 */
  pose: { x: number; y: number; heading: number } | null;
  /** 已走过轨迹（英寸点列），按时间顺序 */
  trail?: readonly Vec2[];
  /** 我方队伍 */
  team: TeamColor;
  /** 队友推定位置（英寸 + 弧度）；`null` = 无推定 */
  allyPose?: { x: number; y: number; heading: number } | null;
  /** 队友推定是否处于激活状态（有活动 zone） */
  allyZoneActive?: boolean;
  /** 当前程序（用于推「计划路径」） */
  program?: AutoProgram | null;
  /** 当前时刻（ms），用于筛选激活的禁区与后续节点 */
  nowMs?: number;
  /** 禁区配方（`program.allyZones` 优先，这里可覆盖） */
  allyZones?: readonly AllyZoneRecipe[];
  /** 是否显示底图文字标注，默认 true */
  showLabels?: boolean;
  /** 是否显示计划路径，默认 true */
  showPlan?: boolean;
  /** 机器人标签，默认「我方」 */
  robotLabel?: string;
  /** 额外的 CSS 类名 */
  className?: string;
}

/** 从 pose 参数里取目标点（找不到返回 `null`） */
function poseTarget(node: ProgramNode): { x: number; y: number } | null {
  // 按优先级尝试几个常见的 pose 参数键
  for (const key of ['target', 'parkPose', 'pose', 'goal', 'point', 'start'] as const) {
    const raw = node.params[key];
    if (raw === undefined) continue;
    const p: PoseValue | null = asPose(raw);
    if (p !== null) return { x: p.x, y: p.y };
  }
  // `motion.followPoses` 的 `poses` 是 poseList：取最后一个点
  const listRaw = node.params['poses'];
  if (Array.isArray(listRaw) && listRaw.length > 0) {
    const last = asPose(listRaw[listRaw.length - 1]);
    if (last !== null) return { x: last.x, y: last.y };
  }
  return null;
}

/**
 * 由程序与当前时刻推出「剩余节点目标点」。
 *
 * 只取 `lane === 'robot'`、`nodeEnd(n) > nowMs`（还没走完）且能从参数里解析出坐标的节点。
 * 这**不是**轨迹预测，只是把「计划要去的点」圈出来。
 */
export function plannedTargets(program: AutoProgram, nowMs: number): PlannedTarget[] {
  const out: PlannedTarget[] = [];
  const nodes = program.nodes
    .filter((n) => n.lane === 'robot')
    .slice()
    .sort((a, b) => a.t.start - b.t.start);

  for (const node of nodes) {
    if (nodeEnd(node) <= nowMs) continue;
    const target = poseTarget(node);
    if (target === null) continue;
    out.push({
      nodeId: node.id,
      label: node.title ?? node.action,
      x: target.x,
      y: target.y,
      isPark: node.action.includes('park'),
    });
  }
  return out;
}

/**
 * 把轨迹切成若干段，越靠近「现在」越粗越亮 —— 形成渐变粗细。
 *
 * 点数可能到几百，直接逐点画会拖慢渲染；这里先按 `maxSegments` 抽稀。
 */
function trailSegments(
  trail: readonly Vec2[],
  maxSegments = 48,
): { points: string; width: number; opacity: number }[] {
  if (trail.length < 2) return [];

  const step = Math.max(1, Math.ceil((trail.length - 1) / maxSegments));
  const out: { points: string; width: number; opacity: number }[] = [];

  for (let i = 0; i < trail.length - 1; i += step) {
    const end = Math.min(trail.length - 1, i + step);
    const from = trail[i];
    const to = trail[end];
    out.push({
      points: `${from[0]},${from[1]} ${to[0]},${to[1]}`,
      width: 0.55 + (end / (trail.length - 1)) * 1.75,
      opacity: 0.22 + (end / (trail.length - 1)) * 0.62,
    });
  }
  return out;
}

/**
 * 场地视图。
 */
export function FieldView(props: FieldViewProps): ReactElement {
  const {
    pose,
    trail = [],
    team,
    allyPose = null,
    allyZoneActive = false,
    program = null,
    nowMs = 0,
    allyZones,
    showLabels = true,
    showPlan = true,
    robotLabel = '我方',
    className,
  } = props;

  const geo = fieldGeometry(team);
  const zones = useMemo<readonly AllyZoneRecipe[]>(
    () => allyZones ?? program?.allyZones ?? [],
    [allyZones, program],
  );

  /** 当前激活的禁区（`startMs <= now <= endMs`） */
  const activeZones = useMemo(
    () => zones.filter((z) => nowMs >= z.startMs && nowMs <= z.endMs),
    [zones, nowMs],
  );

  /** 计划目标点（仅在没有可解析轨迹时作为兜底显示） */
  const targets = useMemo<PlannedTarget[]>(
    () => (showPlan && program !== null ? plannedTargets(program, nowMs) : []),
    [showPlan, program, nowMs],
  );

  /** 计划轨迹（Road Runner 语义的时间参数化路径） */
  const planInfo = useMemo<ProgramPlan | null>(
    () => (showPlan && program !== null ? planProgram(program) : null),
    [showPlan, program],
  );
  const plan = planInfo?.plan ?? null;
  /** 程序时间轴上的「当前时刻」（秒）——与计划的时间基准对齐 */
  const planTimeSec = nowMs / 1000;

  /** 正在执行的节点（用于高亮） */
  const hotNodeId = useMemo<string | null>(() => {
    if (plan === null) return null;
    for (const node of planInfo?.nodes ?? []) {
      const range = plan.nodeRanges[node.nodeId];
      if (range === undefined) continue;
      if (planTimeSec >= range.startT && planTimeSec <= range.endT) return node.nodeId;
    }
    return null;
  }, [plan, planInfo, planTimeSec]);

  /** 计划里的节点目标（有轨迹时用它们画标签，替代旧的虚线圈） */
  const planLabels = useMemo<PlannedTarget[]>(() => {
    if (planInfo === null || planInfo.plan === null) return targets;
    const out: PlannedTarget[] = [];
    for (const node of planInfo.nodes) {
      if (node.target === null) continue;
      if (planTimeSec > node.endT) continue;
      out.push({
        nodeId: node.nodeId,
        label: node.title,
        x: node.target.x,
        y: node.target.y,
        isPark: node.action.includes('park'),
      });
    }
    return out;
  }, [planInfo, planTimeSec, targets]);

  const myColor = team === 'RED' ? '#ef4444' : '#3b82f6';
  /** 每条禁区一个唯一 id，避免同一张图里多个 `<pattern>` 互相覆盖 */
  const hatchPrefix = useId();

  return (
    <div className={`field-view${className === undefined ? '' : ` ${className}`}`}>
      <RoomMap team={team} showLabels={showLabels}>
        {/* ---------- 禁区斜纹图案（defs 必须在使用前定义） ---------- */}
        <defs>
          {activeZones.map((zone) => {
            const color = zone.color ?? '#f59e0b';
            return (
              <pattern
                key={`hatch-${zone.id}`}
                id={`${hatchPrefix}-zone-${zone.id}`}
                width={3}
                height={3}
                patternUnits="userSpaceOnUse"
                patternTransform="rotate(45)"
              >
                <rect width={3} height={3} fill="none" />
                <line x1={0} y1={0} x2={0} y2={3} stroke={color} strokeWidth={0.7} strokeOpacity={0.55} />
              </pattern>
            );
          })}
        </defs>

        {/* ---------- 禁区高亮（在 robots 之下） ---------- */}
        {activeZones.map((zone) => {
          const color = zone.color ?? '#f59e0b';
          const hatch = `${hatchPrefix}-zone-${zone.id}`;
          return (
            <g key={`zone-${zone.id}`}>
              {/* 底色 */}
              <polygon
                points={polyToPointsAttr(zone.poly)}
                fill={color}
                fillOpacity={0.16}
                stroke="none"
                className="fv-zone"
              />
              {/* 斜纹 */}
              <polygon points={polyToPointsAttr(zone.poly)} fill={`url(#${hatch})`} stroke="none" />
              {/* 边框 */}
              <polygon
                points={polyToPointsAttr(zone.poly)}
                fill="none"
                stroke={color}
                strokeWidth={0.45}
                strokeDasharray="1.8 1.2"
                vectorEffect="non-scaling-stroke"
              />
            </g>
          );
        })}

        {/* ---------- 计划轨迹（样条/直线 + 方向箭头 + 路点 + 幽灵车体） ---------- */}
        {plan !== null ? (
          <PlannedPathLayer
            plan={plan}
            color={myColor}
            timeSec={planTimeSec}
            hotNodeId={hotNodeId}
            showWaypoints
            showGhost={pose === null}
          />
        ) : null}

        {/* ---------- 已走过轨迹（越近越粗越亮） ---------- */}
        {trailSegments(trail).map((seg, i) => (
          <polyline
            key={`trail-${i}`}
            points={seg.points}
            className="fv-trail"
            fill="none"
            stroke={myColor}
            strokeWidth={seg.width}
            strokeOpacity={seg.opacity}
            strokeLinecap="round"
            strokeLinejoin="round"
            vectorEffect="non-scaling-stroke"
          />
        ))}

        {/* ---------- 计划目标（兜底：没有可解析轨迹时画虚线圈） ---------- */}
        {plan === null
          ? targets.map((t, i) => (
              <circle
                key={`plan-${t.nodeId}`}
                cx={t.x}
                cy={t.y}
                r={t.isPark ? 3.4 : 2.8}
                className={`fv-plan${t.isPark ? ' fv-plan--park' : ''}`}
                strokeDasharray="1.6 1.4"
                style={{ opacity: 0.35 + (i === 0 ? 0.45 : 0) }}
              />
            ))
          : null}

        {/* ---------- 队友（推定） ---------- */}
        {allyPose !== null ? (
          <RobotIcon pose={allyPose} color="#f59e0b" ghost scale={0.9} showArrow labelDy={-9} />
        ) : null}

        {/* ---------- 我方机器人 ---------- */}
        {pose !== null ? (
          <RobotIcon pose={pose} color={myColor} label={robotLabel} />
        ) : (
          <RobotIcon pose={geo.startPose} color={myColor} ghost label={`${robotLabel}（无位姿）`} />
        )}
      </RoomMap>

      {/* ---------- 叠加层文字（不翻转，y 取负） ---------- */}
      <svg
        className="fv-text-layer"
        viewBox="-72 -72 144 144"
        preserveAspectRatio="xMidYMid meet"
        aria-hidden="true"
      >
        {allyPose !== null ? (
          <text
            x={allyPose.x}
            y={-allyPose.y - 9}
            textAnchor="middle"
            className={`fv-ally-label${allyZoneActive ? ' fv-ally-label--active' : ''}`}
          >
            推定队友
          </text>
        ) : null}
        {planLabels.slice(0, 3).map((t) => (
          <text
            key={`plan-label-${t.nodeId}`}
            x={t.x}
            y={-t.y - 4.4}
            textAnchor="middle"
            className="fv-plan-label"
          >
            {t.label}
          </text>
        ))}
      </svg>

      {/* ---------- 图例 ---------- */}
      <div className="fv-legend" aria-hidden="true">
        <span className="fv-legend-item">
          <span className="fv-legend-swatch" style={{ background: myColor }} />
          {robotLabel}
        </span>
        <span className="fv-legend-item">
          <span className="fv-legend-swatch fv-legend-swatch--ghost" />
          推定队友
        </span>
        {activeZones.length > 0 ? (
          <span className="fv-legend-item">
            <span className="fv-legend-swatch fv-legend-swatch--zone" />
            禁区 ×{activeZones.length}
          </span>
        ) : null}
        {pose !== null ? (
          <span className="fv-legend-item fv-legend-item--mono">
            ({pose.x.toFixed(1)}, {pose.y.toFixed(1)}) {toDegrees(pose.heading).toFixed(0)}°
          </span>
        ) : null}
        {plan !== null ? (
          <span
            className="fv-legend-item fv-legend-item--mono"
            title="计划轨迹总里程 / 预估用时（Road Runner 时间参数化）"
          >
            计划 {plan.distanceIn.toFixed(0)} in · {plan.duration.toFixed(1)} s
          </span>
        ) : null}
      </div>

      {/* 禁区激活时的角标 */}
      {activeZones.length > 0 ? (
        <div className="fv-zone-badge">
          禁区激活：{activeZones.map((z) => z.name).join(' · ')}
        </div>
      ) : null}
    </div>
  );
}

export default FieldView;
