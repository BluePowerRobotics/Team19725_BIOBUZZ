/**
 * 计划路径渲染层 —— 把 `PlannedPath` 画在场地坐标里（y 向上，英寸）。
 *
 * 画法参考 MeepMeep 的轨迹叠加层，但按编辑器的用途做了取舍：
 * - 路径本体按采样点连成折线，**已完成**部分实线、**未执行**部分虚线（随时间推移推进）；
 * - 每隔一段画一个**方向箭头**（判断这一段是往哪走，倒车/横移一眼看出来）；
 * - 每个路点画一个点 + 一根**航向刻度**（车头朝哪）；
 * - 当前位置画一个**幽灵车体**（真实底盘尺寸，带车头箭头）；
 * - 被选中/正在执行的节点高亮。
 *
 * 所有 `<g>` 都要放在 `RoomMap` 的 `scale(1,-1)` 组里（与 `RobotIcon` 一致）。
 */

import { useMemo } from 'react';
import type { ReactElement } from 'react';
import { CHASSIS_HALF_LENGTH_IN, CHASSIS_HALF_WIDTH_IN } from '../../model/fieldGeometry';
import type { PlannedPath } from '../../model/path/builder';
import { distanceAtTime } from '../../model/path/profile';
import { poseAtDistance } from '../../model/path/segs';

export interface PlannedPathLayerProps {
  readonly plan: PlannedPath;
  /** 主色（队色） */
  readonly color: string;
  /** 当前时刻（秒）；`null` = 全部按「未执行」画 */
  readonly timeSec?: number | null;
  /** 正在执行的节点 id（高亮） */
  readonly hotNodeId?: string | null;
  /** 是否画路点与航向刻度，默认 true */
  readonly showWaypoints?: boolean;
  /** 是否画幽灵车体，默认 true */
  readonly showGhost?: boolean;
  /** 方向箭头的密度：每隔多少英寸一个，默认 18 */
  readonly arrowEveryIn?: number;
}

const HALF_L = CHASSIS_HALF_LENGTH_IN;
const HALF_W = CHASSIS_HALF_WIDTH_IN;

/** 把采样点转成 SVG `points` 属性（保留两位小数，够画 144 in 场地） */
function toPoints(samples: PlannedPath['samples'], from: number, to: number): string {
  const out: string[] = [];
  for (let i = from; i <= to && i < samples.length; i += 1) {
    out.push(`${samples[i].pose.x.toFixed(2)},${samples[i].pose.y.toFixed(2)}`);
  }
  return out.join(' ');
}

/** 累计弧长 → 采样下标 */
function indexAtDistance(plan: PlannedPath, d: number): number {
  const { samples } = plan;
  if (samples.length === 0) return 0;
  let lo = 0;
  let hi = samples.length - 1;
  if (d <= samples[0].d) return 0;
  if (d >= samples[hi].d) return hi;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (samples[mid].d <= d) lo = mid;
    else hi = mid;
  }
  return lo;
}

/**
 * 计划路径层。
 */
export function PlannedPathLayer(props: PlannedPathLayerProps): ReactElement {
  const {
    plan,
    color,
    timeSec = null,
    hotNodeId = null,
    showWaypoints = true,
    showGhost = true,
    arrowEveryIn = 18,
  } = props;

  const progressD = useMemo<number | null>(() => {
    if (timeSec === null) return null;
    if (!Number.isFinite(timeSec) || timeSec <= 0) return 0;
    return distanceAtTime(plan.path, plan.profile, timeSec);
  }, [plan, timeSec]);

  const splitIndex = useMemo<number | null>(() => {
    if (progressD === null) return null;
    return indexAtDistance(plan, progressD);
  }, [plan, progressD]);

  /** 已完成 / 未执行两段折线 */
  const polylines = useMemo(() => {
    const { samples } = plan;
    if (samples.length < 2) return [] as { points: string; done: boolean }[];
    if (splitIndex === null) {
      return [{ points: toPoints(samples, 0, samples.length - 1), done: false }];
    }
    const out: { points: string; done: boolean }[] = [];
    if (splitIndex > 0) out.push({ points: toPoints(samples, 0, splitIndex), done: true });
    if (splitIndex < samples.length - 1) out.push({ points: toPoints(samples, splitIndex, samples.length - 1), done: false });
    return out;
  }, [plan, splitIndex]);

  /** 方向箭头（按弧长等距取点，方向取「行进方向」而不是车头方向） */
  const arrows = useMemo(() => {
    const { path } = plan;
    if (path.length < 1e-6) return [] as { x: number; y: number; deg: number; hot: boolean }[];
    const out: { x: number; y: number; deg: number; hot: boolean }[] = [];
    const hotRange = hotNodeId === null ? null : plan.nodeRanges[hotNodeId];

    for (let d = arrowEveryIn * 0.5; d < path.length - 1; d += arrowEveryIn) {
      const pose = poseAtDistance(path, d);
      const ahead = poseAtDistance(path, Math.min(path.length, d + 1.5));
      const deg = (Math.atan2(ahead.y - pose.y, ahead.x - pose.x) * 180) / Math.PI;
      const hot = hotRange !== undefined && hotRange !== null && d >= hotRange.startD && d <= hotRange.endD;
      out.push({ x: pose.x, y: pose.y, deg, hot });
    }
    return out;
  }, [plan, arrowEveryIn, hotNodeId]);

  /** 幽灵车体位姿 */
  const ghostPose = useMemo(() => {
    if (!showGhost) return null;
    if (progressD === null) return plan.samples.length > 0 ? plan.samples[plan.samples.length - 1].pose : null;
    return poseAtDistance(plan.path, progressD);
  }, [plan, progressD, showGhost]);

  const headingDeg = ghostPose === null ? 0 : (ghostPose.heading * 180) / Math.PI;

  return (
    <g className="fv-plan-layer" pointerEvents="none">
      {/* ---------- 路径本体 ---------- */}
      {polylines.map((seg, i) => (
        <polyline
          key={`plan-path-${i}`}
          points={seg.points}
          fill="none"
          stroke={color}
          strokeWidth={seg.done ? 1.15 : 0.95}
          strokeOpacity={seg.done ? 0.95 : 0.6}
          strokeDasharray={seg.done ? undefined : '1.5 1.3'}
          strokeLinecap="round"
          strokeLinejoin="round"
          vectorEffect="non-scaling-stroke"
          className={seg.done ? 'fv-plan-path fv-plan-path--done' : 'fv-plan-path'}
        />
      ))}

      {/* ---------- 方向箭头 ---------- */}
      {arrows.map((a, i) => (
        <polygon
          key={`plan-arrow-${i}`}
          points="0,-1.35 2.4,0 0,1.35"
          transform={`translate(${a.x.toFixed(2)} ${a.y.toFixed(2)}) rotate(${a.deg.toFixed(1)})`}
          fill={color}
          fillOpacity={a.hot ? 0.95 : 0.5}
          className="fv-plan-arrow"
        />
      ))}

      {/* ---------- 路点 + 航向刻度 ---------- */}
      {showWaypoints
        ? plan.waypoints.map((w, i) => {
            const deg = (w.pose.heading * 180) / Math.PI;
            const hot = hotNodeId !== null && w.nodeId === hotNodeId;
            return (
              <g
                key={`plan-wp-${i}`}
                transform={`translate(${w.pose.x.toFixed(2)} ${w.pose.y.toFixed(2)})`}
                className={hot ? 'fv-plan-wp fv-plan-wp--hot' : 'fv-plan-wp'}
              >
                <circle r={hot ? 1.5 : 1.1} fill={color} fillOpacity={hot ? 0.95 : 0.75} stroke="#0b1220" strokeWidth={0.35} vectorEffect="non-scaling-stroke" />
                <line
                  x1={0}
                  y1={0}
                  x2={Math.cos(w.pose.heading) * 3.4}
                  y2={Math.sin(w.pose.heading) * 3.4}
                  stroke={color}
                  strokeWidth={0.8}
                  strokeOpacity={0.9}
                  vectorEffect="non-scaling-stroke"
                  transform={`rotate(${deg.toFixed(1)})`}
                />
              </g>
            );
          })
        : null}

      {/* ---------- 幽灵车体（当前进度） ---------- */}
      {ghostPose !== null ? (
        <g transform={`translate(${ghostPose.x.toFixed(2)} ${ghostPose.y.toFixed(2)}) rotate(${headingDeg.toFixed(1)})`} className="fv-plan-ghost">
          <rect
            x={-HALF_L}
            y={-HALF_W}
            width={HALF_L * 2}
            height={HALF_W * 2}
            rx={1.1}
            fill={color}
            fillOpacity={0.16}
            stroke={color}
            strokeWidth={0.55}
            strokeOpacity={0.85}
            strokeDasharray="1.4 1.1"
            vectorEffect="non-scaling-stroke"
          />
          <polygon
            points={`${HALF_L - 0.6},0 ${HALF_L - 3.4},${1.8} ${HALF_L - 3.4},${-1.8}`}
            fill={color}
            fillOpacity={0.8}
          />
        </g>
      ) : null}
    </g>
  );
}

export default PlannedPathLayer;
