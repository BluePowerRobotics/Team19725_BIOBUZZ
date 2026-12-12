/**
 * 场地几何 —— 全部**硬编码**自 `TeamCode/.../Parameter/HypParams.java` 的真值。
 *
 * 坐标系（见 CONTRACT §4.3）：
 * - 单位**英寸**，原点在场地**中心**，`x` 向右、`y` 向上（数学坐标系，不是屏幕坐标系）。
 * - 场地 144×144 英寸，即 `x ∈ [-72, 72]`、`y ∈ [-72, 72]`。
 * - `heading` 弧度，逆时针为正，0 指向 +x。
 * - 红队在下半场（`y < 0`），蓝队在上半场；**蓝队 = 红队的中心对称**：`(x, y, h) → (-x, -y, h + π)`。
 *   例外：`ResetPoseBlue` 在 HypParams 里不是红队的镜像（见下），按真值抄。
 *
 * 本文件**只放几何常量与纯函数**，不依赖 React / DOM。
 *
 * 数值来源对照（HypParams.java 行号）：
 * | 常量 | 行 | 值 |
 * | --- | --- | --- |
 * | `fieldHalfSizeIn` | 260 | 72.0 |
 * | `chassisHalfLengthIn` | 119 | 8.81968504 |
 * | `chassisHalfWidthIn` | 191 | 8.54330709 |
 * | `startPoseRed` | 32 | (72-8.81968504, -12, π) |
 * | `startPoseBlue` | 38 | (-(72-8.81968504), 12, 0) |
 * | `StopPoseRed` | 63 | (-(36-8.81968504), -(72-8.54330709-1), π) |
 * | `EatPoint1` | 147 | (24, -72) |
 * | `EatPoint2` | 152 | (-72, -24) |
 * | `GroundSweepStartRed` | 169 | (36, -48, π) |
 * | `GroundSweepEndRed` | 174 | (-36, -48, π) |
 * | `ShootFirstAreaRed` | 74-80 | 5 顶点 (24,-12) (48,-30) (48,-3) (72,-30) (72,-3) |
 * | `ShootSecondAreaRed` | 96-102 | 同上的 x 轴镜像 |
 * | `HiveRectRed` | 197-202 | x∈[-24,24], y∈[-25,-1] |
 * | `HiveForbiddenLineRed` | 218-219 | (24,-24) → (-24,-24) |
 * | `ParkZone1Red` | 269-274 | x∈[-36,-24.5], y∈[-72,-60] |
 * | `ParkZone2Red` | 276-281 | x∈[-47.5,-36], y∈[-72,-60] |
 * | `ResetPoseRed` | 236 | (63, -60.7, -π/2) |
 * | `ResetPoseBlue` | 242 | (63, 60.7, π/2) —— **不是**红队的中心对称 |
 * | `RedAudienceUp/Down` | 315-318 | (±19.5, -12.75) |
 *
 * ⚠ 任务书里给出的若干「近似值」与 HypParams 真值不符（GroundSweep / ShootArea / ParkZone），
 * 本文件一律采用**真值**。差异清单见交付报告。
 */

import type { TeamColor } from './ir';

// ============================================================ 基础类型

/** 场地平面上的一个点（英寸） */
export type Vec2 = readonly [number, number];

/** 轴对齐矩形（英寸，`x0<=x1`、`y0<=y1`） */
export interface FieldRect {
  readonly x0: number;
  readonly y0: number;
  readonly x1: number;
  readonly y1: number;
}

/** 多边形（顶点按逆时针，闭区间由调用方决定是否闭合） */
export interface FieldPoly {
  readonly points: readonly Vec2[];
}

/** 位姿（英寸 + 弧度） */
export interface FieldPoseSpec {
  readonly x: number;
  readonly y: number;
  readonly heading: number;
}

/** 场地标注的种类（决定颜色与样式，见 `RoomMap`） */
export type FieldLabelKind =
  | 'eat'
  | 'start'
  | 'stop'
  | 'reset'
  | 'shoot'
  | 'park'
  | 'hive'
  | 'sweep';

/** 场地上的一个文字标注 */
export interface FieldLabel {
  readonly id: string;
  readonly text: string;
  readonly x: number;
  readonly y: number;
  readonly kind: FieldLabelKind;
  /** 第二行小字（可选） */
  readonly detail?: string;
}

// ============================================================ 常量（真值）

/** 半场边长（英寸）—— `HypParams.fieldHalfSizeIn` */
export const FIELD_HALF_SIZE_IN = 72;
/** 整场边长（英寸） */
export const FIELD_SIZE_IN = FIELD_HALF_SIZE_IN * 2;
/** 网格间距（英寸）—— 每 12 英寸一条，共 12×12 格 */
export const FIELD_GRID_IN = 12;

/** 底盘半长（英寸）—— `HypParams.chassisHalfLengthIn` */
export const CHASSIS_HALF_LENGTH_IN = 8.81968504;
/** 底盘半宽（英寸）—— `HypParams.chassisHalfWidthIn` */
export const CHASSIS_HALF_WIDTH_IN = 8.54330709;
/** 铲子放下时额外伸出长度（英寸）—— `HypParams.shovelDownExtraIn` */
export const SHOVEL_DOWN_EXTRA_IN = 4.29133858;

/** 蜂巢避让余量（英寸）—— `HypParams.hiveAvoidClearanceIn` */
export const HIVE_AVOID_CLEARANCE_IN = 2.0;

/** 停靠判定阈值（ms）—— `HypParams.PARK_TIME_THRESHOLD_MS` */
export const PARK_TIME_THRESHOLD_MS = 3000;

/** 自动阶段总时长（ms）—— `HypParams.AUTONOMOUS_DURATION_MS` */
export const AUTONOMOUS_TOTAL_MS = 30000;

// ============================================================ 几何纯函数

/** 归一化角度到 `(-π, π]` */
export function normalizeAngle(a: number): number {
  const twoPi = Math.PI * 2;
  let r = a % twoPi;
  if (r <= -Math.PI) r += twoPi;
  else if (r > Math.PI) r -= twoPi;
  return r;
}

/** 弧度 → 度（仅用于显示） */
export function toDegrees(rad: number): number {
  return (rad * 180) / Math.PI;
}

/** 中心对称镜像一个点：`(x, y) → (-x, -y)` */
export function mirrorPoint(p: Vec2): Vec2 {
  return [-p[0], -p[1]] as const;
}

/** 中心对称镜像一个位姿：`(x, y, h) → (-x, -y, h + π)` */
export function mirrorPose(p: FieldPoseSpec): FieldPoseSpec {
  return { x: -p.x, y: -p.y, heading: normalizeAngle(p.heading + Math.PI) };
}

/** 由两点构造矩形（自动排序，保证 `x0<=x1`、`y0<=y1`） */
export function makeRect(ax: number, ay: number, bx: number, by: number): FieldRect {
  return {
    x0: Math.min(ax, bx),
    y0: Math.min(ay, by),
    x1: Math.max(ax, bx),
    y1: Math.max(ay, by),
  };
}

/** 矩形的四个角（逆时针，从左下开始） */
export function rectCorners(r: FieldRect): readonly [Vec2, Vec2, Vec2, Vec2] {
  return [
    [r.x0, r.y0],
    [r.x1, r.y0],
    [r.x1, r.y1],
    [r.x0, r.y1],
  ] as const;
}

/** 矩形中心 */
export function rectCenter(r: FieldRect): Vec2 {
  return [(r.x0 + r.x1) / 2, (r.y0 + r.y1) / 2] as const;
}

/** 点是否在矩形内（闭区间） */
export function rectContains(r: FieldRect, x: number, y: number): boolean {
  return x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1;
}

/** 多边形质心（顶点算术平均，与 `ConvexPolygon` 的排序基准一致） */
export function polygonCentroid(points: readonly Vec2[]): Vec2 {
  if (points.length === 0) return [0, 0] as const;
  let sx = 0;
  let sy = 0;
  for (const p of points) {
    sx += p[0];
    sy += p[1];
  }
  return [sx / points.length, sy / points.length] as const;
}

/** 鞋带公式有符号面积（正 = 逆时针） */
export function signedArea(points: readonly Vec2[]): number {
  let s = 0;
  for (let i = 0; i < points.length; i += 1) {
    const a = points[i];
    const b = points[(i + 1) % points.length];
    if (a === undefined || b === undefined) continue;
    s += a[0] * b[1] - b[0] * a[1];
  }
  return s / 2;
}

/**
 * 按逆时针重排顶点 —— 复刻 `ConvexPolygon(Vector2D[])` 的 `sortVerticesCCW`：
 * 先按相对质心的极角升序，再用鞋带公式判向，面积为负则反转。
 *
 * `HypParams` 里 `ShootFirst/SecondArea` 是以「乱序 5 点」交给 `ConvexPolygon` 的，
 * 直接按给定顺序连线会画出自交的星形，所以渲染前必须走一遍这个函数。
 */
export function sortCCW(points: readonly Vec2[]): Vec2[] {
  if (points.length < 3) return points.slice();
  const c = polygonCentroid(points);
  const sorted = points
    .slice()
    .sort((a, b) => Math.atan2(a[1] - c[1], a[0] - c[0]) - Math.atan2(b[1] - c[1], b[0] - c[0]));
  return signedArea(sorted) < 0 ? sorted.reverse() : sorted;
}

/** 多边形镜像（中心对称） */
export function mirrorPolygon(points: readonly Vec2[]): Vec2[] {
  return points.map(mirrorPoint);
}

/** 位姿线性插值（heading 走最短弧差） */
export function lerpPose(a: FieldPoseSpec, b: FieldPoseSpec, t: number): FieldPoseSpec {
  const k = t < 0 ? 0 : t > 1 ? 1 : t;
  const dh = normalizeAngle(b.heading - a.heading);
  return {
    x: a.x + (b.x - a.x) * k,
    y: a.y + (b.y - a.y) * k,
    heading: normalizeAngle(a.heading + dh * k),
  };
}

/** 把多边形顶点转成 SVG `points` 属性字符串（`"x0,y0 x1,y1 ..."`） */
export function polyToPointsAttr(points: readonly Vec2[]): string {
  return points.map((p) => `${p[0]},${p[1]}`).join(' ');
}

// ============================================================ 每队几何

/** 一个队伍的完整场地几何 */
export interface FieldGeometry {
  readonly team: TeamColor;
  /** 起点位姿（`startPoseRed` / `startPoseBlue`） */
  readonly startPose: FieldPoseSpec;
  /** 停靠点位姿（`StopPoseRed` / `StopPoseBlue`） */
  readonly stopPose: FieldPoseSpec;
  /** 重定位参考位姿（`ResetPoseRed` / `ResetPoseBlue`） */
  readonly resetPose: FieldPoseSpec;
  /** 两个取球点（`EatPoint1/2` 与蓝队变体） */
  readonly eatPoints: readonly { readonly id: string; readonly name: string; readonly x: number; readonly y: number }[];
  /** 第一发射区（5 顶点，已 CCW 排序） */
  readonly shootFirstArea: FieldPoly;
  /** 第二发射区（5 顶点，已 CCW 排序） */
  readonly shootSecondArea: FieldPoly;
  /** 蜂巢区域矩形 */
  readonly hiveRect: FieldRect;
  /** 蜂巢禁线（A→B） */
  readonly hiveForbiddenLine: readonly [Vec2, Vec2];
  /** 停靠区（两块） */
  readonly parkZones: readonly { readonly id: string; readonly rect: FieldRect }[];
  /** 扫球起止点 */
  readonly groundSweep: { readonly start: Vec2; readonly end: Vec2 };
  /** 球门开口（左/右两个观众区门） */
  readonly audienceGoals: readonly Vec2[];
  /** 该队视角下要标注的文字（由上面的几何派生，渲染层直接用） */
  readonly labels: readonly FieldLabel[];
}

/** `ShootFirstAreaRed` 原始 5 点（乱序，交给 `sortCCW`） */
const SHOOT_FIRST_RED_RAW: readonly Vec2[] = [
  [24, -12],
  [48, -30],
  [48, -3],
  [72, -30],
  [72, -3],
];

/** `ShootSecondAreaRed` 原始 5 点（= First 的 x 轴镜像） */
const SHOOT_SECOND_RED_RAW: readonly Vec2[] = [
  [-24, -12],
  [-48, -30],
  [-48, -3],
  [-72, -30],
  [-72, -3],
];

/** 红队几何（真值） */
function buildRed(): FieldGeometry {
  const startPose: FieldPoseSpec = {
    x: FIELD_HALF_SIZE_IN - CHASSIS_HALF_LENGTH_IN,
    y: -12,
    heading: Math.PI,
  };
  const stopPose: FieldPoseSpec = {
    x: -(36 - CHASSIS_HALF_LENGTH_IN),
    y: -(72 - CHASSIS_HALF_WIDTH_IN - 1),
    heading: Math.PI,
  };
  const resetPose: FieldPoseSpec = { x: 63, y: -60.7, heading: -Math.PI / 2 };
  const eatPoints = [
    { id: 'eat1', name: 'EatPoint1', x: 24, y: -72 },
    { id: 'eat2', name: 'EatPoint2', x: -72, y: -24 },
  ] as const;
  const hiveRect = makeRect(-24, -25, 24, -1);
  const parkZones = [
    { id: 'ParkZone1Red', rect: makeRect(-36, -72, -24.5, -60) },
    { id: 'ParkZone2Red', rect: makeRect(-47.5, -72, -36, -60) },
  ] as const;
  const shootFirstArea: FieldPoly = { points: sortCCW(SHOOT_FIRST_RED_RAW) };
  const shootSecondArea: FieldPoly = { points: sortCCW(SHOOT_SECOND_RED_RAW) };
  const groundSweep = { start: [36, -48] as const, end: [-36, -48] as const };

  const labels: FieldLabel[] = [
    { id: 'eat1', text: 'EatPoint1', x: 24, y: -72, kind: 'eat', detail: '(24, -72)' },
    { id: 'eat2', text: 'EatPoint2', x: -72, y: -24, kind: 'eat', detail: '(-72, -24)' },
    { id: 'shoot1', text: 'ShootFirstAreaRed', x: 48, y: -16, kind: 'shoot' },
    { id: 'shoot2', text: 'ShootSecondAreaRed', x: -48, y: -16, kind: 'shoot' },
    { id: 'hive', text: 'Hive', x: 0, y: -13, kind: 'hive' },
    { id: 'park1', text: 'ParkZone1Red', x: -30.25, y: -66, kind: 'park' },
    { id: 'park2', text: 'ParkZone2Red', x: -41.75, y: -66, kind: 'park' },
    { id: 'start', text: '起点', x: startPose.x, y: startPose.y, kind: 'start', detail: '(63.18, -12)' },
    { id: 'stop', text: '停靠', x: stopPose.x, y: stopPose.y, kind: 'stop', detail: '(-27.18, -62.46)' },
    { id: 'sweep', text: 'GroundSweep', x: 0, y: -48, kind: 'sweep' },
  ];

  return {
    team: 'RED',
    startPose,
    stopPose,
    resetPose,
    eatPoints,
    shootFirstArea,
    shootSecondArea,
    hiveRect,
    hiveForbiddenLine: [
      [24, -24],
      [-24, -24],
    ] as const,
    parkZones,
    groundSweep,
    audienceGoals: [
      [19.5, -12.75],
      [-19.5, -12.75],
    ] as const,
    labels,
  };
}

/** 蓝队几何：红队的中心对称（`ResetPose` 例外，按 HypParams 真值） */
function buildBlue(): FieldGeometry {
  const red = buildRed();
  const startPose: FieldPoseSpec = {
    x: -(FIELD_HALF_SIZE_IN - CHASSIS_HALF_LENGTH_IN),
    y: 12,
    heading: 0,
  };
  const stopPose: FieldPoseSpec = {
    x: 36 - CHASSIS_HALF_LENGTH_IN,
    y: 72 - CHASSIS_HALF_WIDTH_IN - 1,
    heading: 0,
  };
  // `ResetPoseBlue = (63, 60.7, π/2)` —— 真值不是红队 `(63,-60.7,-π/2)` 的中心对称
  const resetPose: FieldPoseSpec = { x: 63, y: 60.7, heading: Math.PI / 2 };
  const eatPoints = [
    { id: 'eat1', name: 'EatPoint1Blue', x: -24, y: 72 },
    { id: 'eat2', name: 'EatPoint2Blue', x: 72, y: 24 },
  ] as const;
  const hiveRect = makeRect(-24, 1, 24, 25);
  const parkZones = [
    { id: 'ParkZone1Blue', rect: makeRect(24.5, 60, 36, 72) },
    { id: 'ParkZone2Blue', rect: makeRect(36, 60, 47.5, 72) },
  ] as const;
  const shootFirstArea: FieldPoly = { points: mirrorPolygon(red.shootFirstArea.points) };
  const shootSecondArea: FieldPoly = { points: mirrorPolygon(red.shootSecondArea.points) };
  const groundSweep = { start: [-36, 48] as const, end: [36, 48] as const };

  const labels: FieldLabel[] = [
    { id: 'eat1', text: 'EatPoint1Blue', x: -24, y: 72, kind: 'eat', detail: '(-24, 72)' },
    { id: 'eat2', text: 'EatPoint2Blue', x: 72, y: 24, kind: 'eat', detail: '(72, 24)' },
    { id: 'shoot1', text: 'ShootFirstAreaBlue', x: -48, y: 16, kind: 'shoot' },
    { id: 'shoot2', text: 'ShootSecondAreaBlue', x: 48, y: 16, kind: 'shoot' },
    { id: 'hive', text: 'Hive', x: 0, y: 13, kind: 'hive' },
    { id: 'park1', text: 'ParkZone1Blue', x: 30.25, y: 66, kind: 'park' },
    { id: 'park2', text: 'ParkZone2Blue', x: 41.75, y: 66, kind: 'park' },
    { id: 'start', text: '起点', x: startPose.x, y: startPose.y, kind: 'start', detail: '(-63.18, 12)' },
    { id: 'stop', text: '停靠', x: stopPose.x, y: stopPose.y, kind: 'stop', detail: '(27.18, 62.46)' },
    { id: 'sweep', text: 'GroundSweep', x: 0, y: 48, kind: 'sweep' },
  ];

  return {
    team: 'BLUE',
    startPose,
    stopPose,
    resetPose,
    eatPoints,
    shootFirstArea,
    shootSecondArea,
    hiveRect,
    hiveForbiddenLine: [
      [-24, 24],
      [24, 24],
    ] as const,
    parkZones,
    groundSweep,
    audienceGoals: [
      [19.5, 12.75],
      [-19.5, 12.75],
    ] as const,
    labels,
  };
}

const GEOMETRY_CACHE: Record<TeamColor, FieldGeometry | null> = { RED: null, BLUE: null };

/** 取某队的场地几何（结果缓存，返回值只读） */
export function fieldGeometry(team: TeamColor): FieldGeometry {
  const cached = GEOMETRY_CACHE[team];
  if (cached !== null) return cached;
  const built = team === 'RED' ? buildRed() : buildBlue();
  GEOMETRY_CACHE[team] = built;
  return built;
}

/** 对方队伍 */
export function otherTeam(team: TeamColor): TeamColor {
  return team === 'RED' ? 'BLUE' : 'RED';
}
