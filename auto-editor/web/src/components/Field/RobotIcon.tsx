/**
 * FTC 机器人俯视轮廓 —— 纯代码绘制，不用图片。
 *
 * 尺寸取自 `HypParams`：底盘 `chassisHalfLengthIn = 8.81968504`（沿朝向）、
 * `chassisHalfWidthIn = 8.54330709`（横向），四轮为 FTC 标准 mecanum 布局。
 *
 * 绘制在**场地坐标**里（英寸，y 向上）：调用方负责包一层 `scale(1,-1)`，
 * 因此这里的 `rotate(headingDeg)` 就是数学意义上的逆时针旋转。
 */

import type { ReactElement } from 'react';
import { CHASSIS_HALF_LENGTH_IN, CHASSIS_HALF_WIDTH_IN } from '../../model/fieldGeometry';

export interface RobotIconProps {
  /** 位姿（英寸 + 弧度） */
  pose: { x: number; y: number; heading: number };
  /** 主色（CSS 颜色） */
  color?: string;
  /** 图标旁的文字标签 */
  label?: string;
  /** 幽灵样式：半透明 + 虚线（用于「推定」位姿） */
  ghost?: boolean;
  /** 轮廓缩放（默认 1） */
  scale?: number;
  /** 是否画朝向箭头（默认 true） */
  showArrow?: boolean;
  /** 标签相对机器人的偏移（英寸，默认在车体上方） */
  labelDy?: number;
}

/** 轮子厚度（英寸） */
const WHEEL_THICKNESS_IN = 1.6;
/** 轮子向外伸出的量（英寸） */
const WHEEL_OUTSET_IN = 0.7;

/** 机器人的一个轮子（场地坐标，车体本地系） */
interface WheelSpec {
  readonly x: number;
  readonly y: number;
  readonly w: number;
  readonly h: number;
}

const HALF_L = CHASSIS_HALF_LENGTH_IN;
const HALF_W = CHASSIS_HALF_WIDTH_IN;

const WHEELS: readonly WheelSpec[] = [
  // 前左 / 前右
  { x: HALF_L * 0.5, y: HALF_W + WHEEL_OUTSET_IN, w: HALF_L * 0.9, h: WHEEL_THICKNESS_IN },
  // 后左 / 后右
  { x: -HALF_L * 0.5, y: HALF_W + WHEEL_OUTSET_IN, w: HALF_L * 0.9, h: WHEEL_THICKNESS_IN },
  { x: HALF_L * 0.5, y: -(HALF_W + WHEEL_OUTSET_IN), w: HALF_L * 0.9, h: WHEEL_THICKNESS_IN },
  { x: -HALF_L * 0.5, y: -(HALF_W + WHEEL_OUTSET_IN), w: HALF_L * 0.9, h: WHEEL_THICKNESS_IN },
];

/**
 * 机器人图标（返回一个 `<g>`，需要放在 `scale(1,-1)` 的场地坐标系里）。
 */
export function RobotIcon(props: RobotIconProps): ReactElement {
  const {
    pose,
    color = '#3b82f6',
    label,
    ghost = false,
    scale = 1,
    showArrow = true,
    labelDy = HALF_W + WHEEL_OUTSET_IN + WHEEL_THICKNESS_IN + 2.2,
  } = props;

  const opacity = ghost ? 0.45 : 1;
  const dash = ghost ? '1.6 1.2' : undefined;
  const headingDeg = (pose.heading * 180) / Math.PI;

  return (
    <g
      transform={`translate(${pose.x} ${pose.y}) scale(${scale} ${scale}) rotate(${headingDeg})`}
      opacity={opacity}
    >
      {/* 轮子（画在车体下层） */}
      {WHEELS.map((wheel, i) => (
        <rect
          key={i}
          x={wheel.x - wheel.w / 2}
          y={wheel.y - wheel.h / 2}
          width={wheel.w}
          height={wheel.h}
          rx={0.5}
          fill="#0f172a"
          stroke={color}
          strokeWidth={ghost ? 0.35 : 0.3}
          strokeDasharray={dash}
        />
      ))}

      {/* 车体 */}
      <rect
        x={-HALF_L}
        y={-HALF_W}
        width={HALF_L * 2}
        height={HALF_W * 2}
        rx={1.2}
        fill={color}
        fillOpacity={ghost ? 0.18 : 0.82}
        stroke={color}
        strokeWidth={ghost ? 0.5 : 0.45}
        strokeDasharray={dash}
      />

      {/* 前后方向中线（帮助判断车头） */}
      <line
        x1={-HALF_L * 0.55}
        y1={0}
        x2={HALF_L * 0.55}
        y2={0}
        stroke="#0f172a"
        strokeWidth={0.35}
        strokeOpacity={0.55}
      />

      {/* 车头箭头 */}
      {showArrow ? (
        <polygon
          points={`${HALF_L - 0.4},0 ${HALF_L - 3.2},${1.9} ${HALF_L - 3.2},${-1.9}`}
          fill="#f8fafc"
          fillOpacity={ghost ? 0.5 : 0.95}
        />
      ) : null}

      {/* 标签：在旋转的组里再转回来，保证文字水平 */}
      {label !== undefined ? (
        <text
          x={0}
          y={labelDy}
          transform={`rotate(${-headingDeg})`}
          textAnchor="middle"
          fontSize={2.9}
          fontFamily="var(--font-sans), sans-serif"
          fill={color}
          fillOpacity={ghost ? 0.75 : 1}
          fontWeight={ghost ? 400 : 600}
          style={{ paintOrder: 'stroke', stroke: '#0b1220', strokeWidth: 0.8 }}
        >
          {label}
        </text>
      ) : null}
    </g>
  );
}

export default RobotIcon;
