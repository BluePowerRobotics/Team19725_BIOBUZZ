/**
 * `PathTestPaths.java` 的前端移植 —— 同样五条路径、同样覆盖 Road Runner 1.0.1
 * `TrajectoryActionBuilder` 的 16 个位置/航向组合方法。
 *
 * 为什么搬这个：它本身就是"RR 路径语义的活文档"，把 Java 里 `lineToX / strafeTo /
 * splineTo / turnTo / setTangent` 的**组合方式**原样搬过来，编辑器里画出来的轨迹
 * 就能和机器人在 `PathTest` 里跑的形状一一对上，方便对照调试。
 *
 * 用法：
 * ```ts
 * const plan = buildTestPath('combo', { x: -48, y: 48, heading: Math.PI / 2 });
 * plan.duration;   // 秒
 * plan.samples;    // 可直接画
 * ```
 */

import { PathBuilder } from './builder';
import type { PlannedPath } from './builder';
import { angleDiff } from './pose2d';
import type { Pose2d } from './pose2d';

/** 判定「航向已对齐到 +X」的阈值（弧度，0.5°），与 Java 版 `ALIGN_EPS` 一致 */
export const ALIGN_EPS = (0.5 * Math.PI) / 180;

/** 路径局部包络（相对起点，英寸），与 Java 版常量一致 */
export const ENVELOPE_MIN_X = -18.0;
export const ENVELOPE_MAX_X = 24.0;
export const ENVELOPE_MIN_Y = -16.0;
export const ENVELOPE_MAX_Y = 12.0;
/** 机身外接圆半径（in） */
export const ROBOT_HALF_IN = 9.0;
/** 四分之一场地边长（in） */
export const QUARTER_FIELD_IN = 72.0;

/**
 * 起点对齐：把车头摆到世界 +X。
 *
 * 与 Java 版一样，**已对齐就不加 turnTo(0)** —— RR 的 `TimeTurn` 对 0 角度会抛
 * `require(length > 0.0)`。
 */
export function aligned(b: PathBuilder): PathBuilder {
  if (Math.abs(angleDiff(0, b.pose.heading)) > ALIGN_EPS) b.turnTo(0);
  return b;
}

/** 一、直线族：24 × 12 in 矩形，8 个 `lineTo*` 各一段 */
export function appendLinePath(b: PathBuilder): PathBuilder {
  const px = b.pose.x;
  const py = b.pose.y;
  aligned(b)
    .lineToX(px + 6, 'tangent')
    .lineToX(px + 12, 'constant')
    .lineToX(px + 18, 'linear', -Math.PI / 2)
    .lineToX(px + 24, 'spline', -Math.PI)
    .lineToY(py - 3, 'tangent')
    .lineToY(py - 6, 'constant')
    .lineToY(py - 9, 'linear', -Math.PI / 2)
    .lineToY(py - 12, 'spline', 0)
    .lineToX(px + 12, 'constant')
    .lineToX(px + 0, 'constant')
    .lineToY(py + 0, 'tangent');
  return b;
}

/** 二、横移族：18 × 14 in 矩形，4 个 `strafeTo*` 各一段 */
export function appendStrafePath(b: PathBuilder): PathBuilder {
  const px = b.pose.x;
  const py = b.pose.y;
  aligned(b)
    .strafeTo(px + 18, py)
    .strafeToConstantHeading(px + 18, py - 14)
    .strafeToLinearHeading(px, py - 14, -Math.PI / 2)
    .strafeToSplineHeading(px, py, 0);
  return b;
}

/** 三、样条族：菱形（横向 16、纵向 14），4 个 `splineTo*` 各一段 */
export function appendSplinePath(b: PathBuilder): PathBuilder {
  const px = b.pose.x;
  const py = b.pose.y;
  aligned(b)
    .splineToHeading({ x: px + 16, y: py - 7, heading: -Math.PI / 2 }, 'constant', -90)
    .splineToConstantHeading(px, py - 14, -180)
    .splineToLinearHeading({ x: px - 16, y: py - 7, heading: -Math.PI }, -180)
    .splineToSplineHeading({ x: px, y: py, heading: 0 }, 90);
  return b;
}

/** 四、转向族：12 × 12 in 方框，中途原地转两次 + 倒车一段 */
export function appendTurnPath(b: PathBuilder): PathBuilder {
  const px = b.pose.x;
  const py = b.pose.y;
  aligned(b)
    .lineToX(px + 12, 'tangent')
    .turn(Math.PI / 2)
    .lineToY(py + 12, 'tangent')
    .turnTo(0)
    .lineToX(px + 0, 'constant') // 车头朝 +X 却向 -X 走：倒车（= setReversed(true)）
    .lineToY(py + 0, 'tangent');
  return b;
}

/** 五、经典组合：16 × 16 in 正方形 + 沿 X 来回两趟 */
export function appendComboPath(b: PathBuilder): PathBuilder {
  const px = b.pose.x;
  const py = b.pose.y;
  aligned(b)
    .strafeToConstantHeading(px + 16, py)
    .strafeToConstantHeading(px + 16, py - 16)
    .strafeToConstantHeading(px, py - 16)
    .strafeToConstantHeading(px, py)
    .lineToX(px + 20, 'tangent')
    .lineToX(px + 0, 'tangent')
    .lineToX(px + 20, 'tangent')
    .lineToX(px + 0, 'tangent');
  return b;
}

/** 六、全类型串联（总里程约 409 in） */
export function appendAllPaths(b: PathBuilder): PathBuilder {
  appendLinePath(b);
  appendStrafePath(b);
  appendSplinePath(b);
  appendTurnPath(b);
  appendComboPath(b);
  return b;
}

/** 五条路径的名字（UI 下拉/自测用） */
export type TestPathKind = 'line' | 'strafe' | 'spline' | 'turn' | 'combo' | 'all';

export const TEST_PATH_KINDS: readonly { readonly kind: TestPathKind; readonly name: string; readonly hint: string }[] = [
  { kind: 'line', name: '直线族 line', hint: '8 个 lineToX/Y 变体，24 × 12 in 矩形' },
  { kind: 'strafe', name: '横移族 strafe', hint: '4 个 strafeTo* 变体，18 × 14 in 矩形' },
  { kind: 'spline', name: '样条族 spline', hint: '4 个 splineTo* 变体，菱形 16 × 14 in' },
  { kind: 'turn', name: '转向族 turn', hint: '两次原地转向 + 一段倒车' },
  { kind: 'combo', name: '组合 combo', hint: '16 × 16 in 正方形 + 来回两趟' },
  { kind: 'all', name: '全类型串联 all', hint: '五条路径连跑，约 409 in' },
];

const APPENDERS: Record<TestPathKind, (b: PathBuilder) => PathBuilder> = {
  line: appendLinePath,
  strafe: appendStrafePath,
  spline: appendSplinePath,
  turn: appendTurnPath,
  combo: appendComboPath,
  all: appendAllPaths,
};

/** 以 `start` 为起点构造某条测试路径 */
export function buildTestPath(kind: TestPathKind, start: Pose2d): PlannedPath {
  return APPENDERS[kind](new PathBuilder(start)).build();
}

/** 路径包络宽度（含机身外廓），英寸 */
export function envelopeWidthIn(): number {
  return ENVELOPE_MAX_X - ENVELOPE_MIN_X + 2 * ROBOT_HALF_IN;
}

/** 路径包络高度（含机身外廓），英寸 */
export function envelopeHeightIn(): number {
  return ENVELOPE_MAX_Y - ENVELOPE_MIN_Y + 2 * ROBOT_HALF_IN;
}

/** 是否落在四分之一场地内 */
export function fitsQuarterField(): boolean {
  return envelopeWidthIn() <= QUARTER_FIELD_IN && envelopeHeightIn() <= QUARTER_FIELD_IN;
}
