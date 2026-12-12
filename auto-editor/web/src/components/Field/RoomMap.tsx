/**
 * 场地底图 —— **纯自绘 SVG**，不用 dashboard 的场地图片。
 *
 * 坐标系与 `fieldGeometry.ts` 完全一致：英寸、原点居中、`y` 向上。
 * SVG 的 `y` 向下，所以几何一律放在 `scale(1,-1)` 的组里；文字单独放在未翻转的组里、
 * 手动对 `y` 取负 —— 这样标签永远是正的、可读的。
 *
 * 所有几何都来自 `fieldGeometry(team)`（真值抄自 `HypParams.java`），本组件不含任何
 * 新的坐标常量，唯一例外是标注文字的**排版微调**（`LABEL_DY`）。
 */

import { useId } from 'react';
import type { ReactElement, ReactNode } from 'react';
import type { TeamColor } from '../../model/ir';
import type { FieldLabel, FieldLabelKind, FieldPoly, FieldRect } from '../../model/fieldGeometry';
import {
  FIELD_GRID_IN,
  FIELD_HALF_SIZE_IN,
  fieldGeometry,
  polyToPointsAttr,
} from '../../model/fieldGeometry';
import './RoomMap.css';

export interface RoomMapProps {
  /** 我方队伍（决定色带高亮与整张图的队视角） */
  team: TeamColor;
  /** 是否画文字标注，默认 true */
  showLabels?: boolean;
  /** 是否画网格，默认 true */
  showGrid?: boolean;
  /** 叠在底图之上的内容（在场地坐标系里，已被 `scale(1,-1)` 包好） */
  children?: ReactNode;
  /** 额外的 CSS 类名 */
  className?: string;
  /** 无障碍标签 */
  ariaLabel?: string;
}

/** 标注文字相对锚点的纵向偏移（英寸，屏幕上永远是「往上」） */
const LABEL_DY = -1.9;

/** 各类标注的颜色 */
const LABEL_COLOR: Record<FieldLabelKind, string> = {
  eat: '#22c55e',
  start: '#60a5fa',
  stop: '#f8fafc',
  reset: '#a855f7',
  shoot: '#ef4444',
  park: '#94a3b8',
  hive: '#f59e0b',
  sweep: '#38bdf8',
};

/** 矩形 → SVG `<rect>` 的属性（注意：调用点已在 `scale(1,-1)` 组内） */
export function rectAttrs(r: FieldRect): { x: number; y: number; width: number; height: number } {
  return { x: r.x0, y: r.y0, width: r.x1 - r.x0, height: r.y1 - r.y0 };
}

/** 多边形点串 */
export function polygonPoints(poly: FieldPoly): string {
  return polyToPointsAttr(poly.points);
}

/** 网格线坐标（每 12 英寸一条，含边界） */
function gridLines(): number[] {
  const out: number[] = [];
  for (let v = -FIELD_HALF_SIZE_IN; v <= FIELD_HALF_SIZE_IN; v += FIELD_GRID_IN) out.push(v);
  return out;
}

/**
 * 场地底图。几何画在翻转组里，标注画在正组里。
 */
export function RoomMap(props: RoomMapProps): ReactElement {
  const {
    team,
    showLabels = true,
    showGrid = true,
    children,
    className,
    ariaLabel = `场地俯视图（${team === 'RED' ? '红队' : '蓝队'}视角）`,
  } = props;

  const geo = fieldGeometry(team);
  const uid = useId().replace(/:/g, '');
  const redBandId = `rm-redband-${uid}`;
  const blueBandId = `rm-blueband-${uid}`;

  const lines = gridLines();
  const half = FIELD_HALF_SIZE_IN;

  return (
    <svg
      className={`room-map${className === undefined ? '' : ` ${className}`}`}
      viewBox={`${-half} ${-half} ${half * 2} ${half * 2}`}
      role="img"
      aria-label={ariaLabel}
      preserveAspectRatio="xMidYMid meet"
    >
      <defs>
        {/* 我方半场的细微色带 */}
        <linearGradient id={redBandId} x1="0" y1="1" x2="0" y2="0">
          <stop offset="0%" stopColor="rgba(239, 68, 68, 0.20)" />
          <stop offset="100%" stopColor="rgba(239, 68, 68, 0.02)" />
        </linearGradient>
        <linearGradient id={blueBandId} x1="0" y1="0" x2="0" y2="1">
          <stop offset="0%" stopColor="rgba(59, 130, 246, 0.20)" />
          <stop offset="100%" stopColor="rgba(59, 130, 246, 0.02)" />
        </linearGradient>
      </defs>

      {/* ---------- 几何层（y 向上） ---------- */}
      <g transform="scale(1,-1)">
        {/* 底色 */}
        <rect x={-half} y={-half} width={half * 2} height={half * 2} className="rm-turf" />

        {/* 本方半场高亮色带 */}
        {team === 'RED' ? (
          <rect x={-half} y={-half} width={half * 2} height={half} fill={`url(#${redBandId})`} />
        ) : (
          <rect x={-half} y={0} width={half * 2} height={half} fill={`url(#${blueBandId})`} />
        )}

        {/* 左右两侧色带：左红右蓝 */}
        <rect x={-half} y={-half} width={4.5} height={half * 2} className="rm-band rm-band--red" />
        <rect
          x={half - 4.5}
          y={-half}
          width={4.5}
          height={half * 2}
          className="rm-band rm-band--blue"
        />
        {/* 我方侧边线加亮 */}
        {team === 'RED' ? (
          <rect
            x={-half}
            y={-half}
            width={1.5}
            height={half * 2}
            className="rm-band rm-band--mine-red"
          />
        ) : (
          <rect
            x={half - 1.5}
            y={-half}
            width={1.5}
            height={half * 2}
            className="rm-band rm-band--mine-blue"
          />
        )}

        {/* 网格 */}
        {showGrid
          ? lines.map((v) => (
              <g key={`grid-${v}`}>
                <line
                  x1={v}
                  y1={-half}
                  x2={v}
                  y2={half}
                  className={v === 0 ? 'rm-grid rm-grid--center' : 'rm-grid'}
                />
                <line
                  x1={-half}
                  y1={v}
                  x2={half}
                  y2={v}
                  className={v === 0 ? 'rm-grid rm-grid--center' : 'rm-grid'}
                />
              </g>
            ))
          : null}

        {/* 场地边框 */}
        <rect x={-half} y={-half} width={half * 2} height={half * 2} className="rm-frame" />

        {/* 发射区（5 顶点，已 CCW 排序） */}
        <polygon points={polygonPoints(geo.shootFirstArea)} className="rm-shoot" />
        <polygon points={polygonPoints(geo.shootSecondArea)} className="rm-shoot" />

        {/* 停靠区 */}
        {geo.parkZones.map((zone) => (
          <rect key={zone.id} {...rectAttrs(zone.rect)} className="rm-park" />
        ))}

        {/* 蜂巢 */}
        <rect {...rectAttrs(geo.hiveRect)} className="rm-hive" />
        <line
          x1={geo.hiveForbiddenLine[0][0]}
          y1={geo.hiveForbiddenLine[0][1]}
          x2={geo.hiveForbiddenLine[1][0]}
          y2={geo.hiveForbiddenLine[1][1]}
          className="rm-hive-line"
        />

        {/* 扫球线 */}
        <line
          x1={geo.groundSweep.start[0]}
          y1={geo.groundSweep.start[1]}
          x2={geo.groundSweep.end[0]}
          y2={geo.groundSweep.end[1]}
          className="rm-sweep"
        />

        {/* 球门开口 */}
        {geo.audienceGoals.map((goal, i) => (
          <circle key={`goal-${i}`} cx={goal[0]} cy={goal[1]} r={1.6} className="rm-goal" />
        ))}

        {/* 关键点位：取球点 */}
        {geo.eatPoints.map((pt) => (
          <g key={pt.id}>
            <circle cx={pt.x} cy={pt.y} r={2.6} className="rm-eat" />
            <circle cx={pt.x} cy={pt.y} r={1.1} className="rm-eat-dot" />
          </g>
        ))}

        {/* 起点 / 停靠 / 重定位参考点 */}
        <circle cx={geo.startPose.x} cy={geo.startPose.y} r={1.7} className="rm-start" />
        <circle cx={geo.stopPose.x} cy={geo.stopPose.y} r={1.7} className="rm-stop" />
        <circle cx={geo.resetPose.x} cy={geo.resetPose.y} r={1.4} className="rm-reset" />

        {/* 调用方叠加层（机器人、轨迹、路径） */}
        {children}
      </g>

      {/* ---------- 标注层（不翻转，y 取负） ---------- */}
      {showLabels ? (
        <g className="rm-labels">
          {geo.labels.map((label: FieldLabel) => (
            <g key={`label-${label.id}`}>
              <text
                x={label.x}
                y={-label.y + LABEL_DY}
                textAnchor="middle"
                className="rm-label"
                fill={LABEL_COLOR[label.kind]}
              >
                {label.text}
              </text>
              {label.detail !== undefined ? (
                <text
                  x={label.x}
                  y={-label.y + LABEL_DY + 3.4}
                  textAnchor="middle"
                  className="rm-label rm-label--detail"
                  fill={LABEL_COLOR[label.kind]}
                >
                  {label.detail}
                </text>
              ) : null}
            </g>
          ))}
        </g>
      ) : null}
    </svg>
  );
}

export default RoomMap;
