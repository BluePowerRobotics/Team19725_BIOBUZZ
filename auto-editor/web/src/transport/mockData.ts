/**
 * Mock 数据集 —— 没有机器人时整个 UI 也能跑起来（CONTRACT §6 硬要求）。
 *
 * 三份数据：
 * - `MOCK_REGISTRY` ActionSpec 注册表，13 个 action，覆盖 §2.1 的全部 8 种参数类型
 * - `MOCK_PROGRAM`  复刻 `AutoRed` 的 8 状态循环（两轮 cycle + 停车），名义总时长 25.2s < 30s
 * - `MOCK_TRACE`    200 个采样点的平滑回放轨迹（0 → 30000ms），形状「去取球 → 回来射 → 再去 → 停车」
 *
 * 全部是**纯数据 + 纯函数**，不依赖 DOM，可被单测直接引用。
 */

import {
  AUTONOMOUS_DURATION_MS,
  IR_VERSION,
  START_POSE_RED,
  type AllyZoneRecipe,
  type AutoProgram,
  type ProgramNode,
} from '../model/ir';
import type { Registry } from '../model/spec';
import type { TraceSample } from './types';

// ============================================================ 注册表

/**
 * 13 个 action，id 与 `AutoFullFeatured.AutoActions.*` 的真实类对应。
 * 参数类型覆盖：number / bool / enum / pose / poseList / teamColor / int / expression。
 */
export const MOCK_REGISTRY: Registry = {
  version: 1,
  generatedAt: '2026-12-12T00:00:00+08:00',
  categories: [
    { id: 'shoot', name: '发射', color: '#ef4444' },
    { id: 'motion', name: '移动', color: '#3b82f6' },
    { id: 'intake', name: '集球', color: '#22c55e' },
    { id: 'system', name: '系统', color: '#a855f7' },
  ],
  actions: [
    {
      id: 'shoot.autoAim',
      name: '自动瞄准并发射',
      category: 'shoot',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoAimAction',
      doc: '瞄准 + 发射，依赖 Turret 就绪判据；未打满目标球数前一直返回 true。',
      duration: { kind: 'open', estimateMs: 2500, timeoutMs: 5000 },
      params: [
        { key: 'preload', label: '预加载', type: 'bool', default: true, group: 'main' },
        {
          key: 'leadMs',
          label: '前摇',
          type: 'number',
          default: 0,
          unit: 'ms',
          min: 0,
          max: 3000,
          step: 50,
          group: 'timing',
        },
        {
          key: 'settleMs',
          label: '后摇',
          type: 'number',
          default: 200,
          unit: 'ms',
          min: 0,
          max: 2000,
          step: 50,
          group: 'timing',
        },
      ],
      signals: ['auto.shots', 'auto.elapsed'],
      reads: ['pose', 'turret'],
      writes: ['shots'],
    },
    {
      id: 'shoot.aimOnly',
      name: '只瞄准不发射',
      category: 'shoot',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoTurretAimShootWithChassisAction',
      doc: '底盘 + 炮塔联动对准，不开火。',
      duration: { kind: 'estimated', estimateMs: 900 },
      params: [
        {
          key: 'target',
          label: '目标',
          type: 'enum',
          default: 'GOAL',
          options: [
            { value: 'GOAL', label: '球门' },
            { value: 'SHOOT_AREA', label: '射门区中心' },
            { value: 'MANUAL', label: '手动角度' },
          ],
          group: 'main',
        },
        {
          key: 'angleDeg',
          label: '手动角度',
          type: 'number',
          default: 0,
          unit: '°',
          min: -180,
          max: 180,
          group: 'main',
        },
      ],
      signals: ['auto.elapsed'],
      writes: ['turret'],
    },
    {
      id: 'motion.gotoEatPoint',
      name: '去取球点',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToUnvisitedEatPointAvoidHiveAction',
      doc: '按「未访问」优先级挑一个集球点并前往，绕开蜂巢。',
      duration: { kind: 'estimated', estimateMs: 3000 },
      params: [
        {
          key: 'which',
          label: '选点策略',
          type: 'enum',
          default: 'UNVISITED',
          options: [
            { value: 'UNVISITED', label: '未访问优先' },
            { value: 'NEAREST', label: '最近' },
            { value: 'FARTHEST', label: '最远' },
          ],
          group: 'main',
        },
        {
          key: 'maxSpeed',
          label: '最大速度',
          type: 'number',
          default: 0.8,
          min: 0.2,
          max: 1,
          step: 0.05,
          group: 'motion',
        },
        { key: 'avoidHive', label: '绕开蜂巢', type: 'bool', default: true, group: 'safety' },
      ],
      reads: ['pose'],
      writes: ['pose'],
    },
    {
      id: 'motion.gotoShootArea',
      name: '去射门区',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToShootAreaAction',
      doc: '前往当前 cycle 分配的射门区；`AREA_CYCLE_MODE` 决定分配方式。',
      duration: { kind: 'estimated', estimateMs: 2800 },
      params: [
        {
          key: 'area',
          label: '目标区域',
          type: 'int',
          default: 0,
          min: 0,
          max: 3,
          group: 'main',
        },
        {
          key: 'mode',
          label: '分配模式',
          type: 'enum',
          default: 'AUTO',
          options: [
            { value: 'AUTO', label: '自动（AREA_CYCLE_MODE）' },
            { value: 'NEAREST', label: '最近' },
            { value: 'FIRST', label: '第一优先' },
          ],
          group: 'main',
        },
        { key: 'viaHive', label: '经蜂巢', type: 'bool', default: false, group: 'safety' },
      ],
      reads: ['pose'],
      writes: ['pose'],
    },
    {
      id: 'motion.parkInZone',
      name: '停车进区',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ParkInZoneAction',
      doc: '收尾停车。剩余时间不足 `PARK_TIME_THRESHOLD_MS` 时会被强制投递。',
      duration: { kind: 'estimated', estimateMs: 2600 },
      params: [
        {
          key: 'parkPose',
          label: '停车位姿',
          type: 'pose',
          default: { x: 44, y: -40, heading: Math.PI / 2 },
          group: 'main',
        },
        {
          key: 'zone',
          label: '停车区',
          type: 'enum',
          default: 'AUTO',
          options: [
            { value: 'AUTO', label: '自动' },
            { value: 'CORNER', label: '角落' },
            { value: 'WALL', label: '贴墙' },
          ],
          group: 'main',
        },
        {
          key: 'depth',
          label: '入区深度',
          type: 'number',
          default: 4,
          unit: 'in',
          min: 0,
          max: 12,
          group: 'main',
        },
      ],
      reads: ['pose'],
      writes: ['pose'],
    },
    {
      id: 'motion.gotoPose',
      name: '前往指定位姿',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose',
      doc: '通用位姿移动；给 `waypoints` 会串成折线路径。',
      duration: { kind: 'estimated', estimateMs: 2500 },
      params: [
        {
          key: 'target',
          label: '目标位姿',
          type: 'pose',
          default: { x: 24, y: -60, heading: 0 },
          group: 'main',
        },
        {
          key: 'waypoints',
          label: '途经点',
          type: 'poseList',
          default: [],
          group: 'motion',
        },
        {
          key: 'speed',
          label: '速度',
          type: 'number',
          default: 0.7,
          min: 0.1,
          max: 1,
          step: 0.05,
          group: 'motion',
        },
        { key: 'headingLock', label: '锁头', type: 'bool', default: false, group: 'motion' },
      ],
      reads: ['pose'],
      writes: ['pose'],
    },
    {
      id: 'motion.followPath',
      name: '沿意图路径',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ContinuousRouteAction',
      doc: '把 path 泳道的意图点串成连续路线执行。',
      duration: { kind: 'estimated', estimateMs: 3200 },
      params: [
        { key: 'path', label: '路径点', type: 'poseList', default: [], group: 'main' },
        {
          key: 'speed',
          label: '速度',
          type: 'number',
          default: 0.75,
          min: 0.1,
          max: 1,
          step: 0.05,
          group: 'motion',
        },
        { key: 'reverse', label: '倒车', type: 'bool', default: false, group: 'motion' },
      ],
      reads: ['pose'],
      writes: ['pose'],
    },
    {
      id: 'intake.eat',
      name: '吸取球',
      category: 'intake',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.EatAction',
      doc: '吸球直到满或超时。',
      duration: { kind: 'open', estimateMs: 2000, timeoutMs: 3000 },
      params: [
        {
          key: 'power',
          label: '吸力',
          type: 'number',
          default: 1,
          min: 0,
          max: 1,
          step: 0.05,
          group: 'main',
        },
        {
          key: 'target',
          label: '目标球数',
          type: 'int',
          default: 3,
          min: 0,
          max: 9,
          group: 'main',
        },
        { key: 'stopOnFull', label: '满即停', type: 'bool', default: true, group: 'main' },
        {
          key: 'condition',
          label: '自定义条件',
          type: 'expression',
          default: 'auto.elapsed > 1500',
          group: 'advanced',
        },
      ],
      signals: ['auto.elapsed', 'auto.shots'],
      writes: ['intake'],
    },
    {
      id: 'intake.spin',
      name: '反转吐球',
      category: 'intake',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.EatAction',
      doc: '反向转一下，防止卡球。',
      duration: { kind: 'fixed', estimateMs: 800 },
      params: [
        {
          key: 'power',
          label: '功率',
          type: 'number',
          default: 0.6,
          min: 0,
          max: 1,
          step: 0.05,
          group: 'main',
        },
        {
          key: 'direction',
          label: '方向',
          type: 'enum',
          default: 'OUT',
          options: [
            { value: 'IN', label: '吸入' },
            { value: 'OUT', label: '吐出' },
          ],
          group: 'main',
        },
      ],
      writes: ['intake'],
    },
    {
      id: 'system.cycleEnd',
      name: '循环收尾',
      category: 'system',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoCycleAction',
      doc: '`cyclesDone++`，判断是否该转入停车。',
      duration: { kind: 'fixed', estimateMs: 100 },
      params: [
        { key: 'cycles', label: '目标循环数', type: 'int', default: 2, min: 1, max: 6, group: 'main' },
        {
          key: 'note',
          label: '收尾表达式',
          type: 'expression',
          default: 'auto.cycles >= 2',
          group: 'advanced',
        },
      ],
      signals: ['auto.cycles'],
    },
    {
      id: 'system.wait',
      name: '等待条件',
      category: 'system',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoCycleAction',
      doc: '阻塞到条件成真或超时。',
      duration: { kind: 'open', estimateMs: 700, timeoutMs: 2000 },
      params: [
        {
          key: 'condition',
          label: '等待条件',
          type: 'expression',
          default: 'auto.elapsed > 500',
          group: 'main',
        },
        {
          key: 'timeoutMs',
          label: '超时',
          type: 'number',
          default: 1500,
          unit: 'ms',
          min: 0,
          max: 5000,
          step: 100,
          group: 'timing',
        },
      ],
      signals: ['auto.elapsed', 'auto.gate'],
    },
    {
      id: 'system.config',
      name: '赛前配置',
      category: 'system',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoOpmode.AutoRed',
      doc: '写 OpMode 的 public static 全局量（下一局 init 生效）。',
      duration: { kind: 'fixed', estimateMs: 0 },
      params: [
        {
          key: 'team',
          label: '队伍',
          type: 'teamColor',
          default: 'RED',
          group: 'main',
        },
        { key: 'startShots', label: '开局球数', type: 'int', default: 4, min: 0, max: 9, group: 'main' },
        {
          key: 'secondCycleFirstArea',
          label: '次轮先进射门区',
          type: 'bool',
          default: false,
          group: 'advanced',
        },
      ],
      signals: [],
    },
    {
      id: 'system.stop',
      name: '停止',
      category: 'system',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoCycleAction',
      doc: '终止状态机，停止一切输出。',
      duration: { kind: 'fixed', estimateMs: 0 },
      params: [],
      signals: [],
    },
  ],
};

// ============================================================ 盟友区（AutoParams.ALLY_ZONE_1..5 的红队投影）

export const MOCK_ALLY_ZONES: AllyZoneRecipe[] = [
  {
    id: 1,
    name: 'AllyRange1-StartCorner',
    startMs: 0,
    endMs: 6000,
    poly: [
      [-70, 40],
      [-40, 40],
      [-40, 60],
      [-70, 60],
    ],
    color: '#f59e0b',
  },
  {
    id: 2,
    name: 'AllyRange2-MidLeft',
    startMs: 3000,
    endMs: 12000,
    poly: [
      [-20, 30],
      [10, 30],
      [10, 50],
      [-20, 50],
    ],
    color: '#f59e0b',
  },
  {
    id: 3,
    name: 'AllyRange3-RightStart',
    startMs: 0,
    endMs: 9000,
    poly: [
      [25, 35],
      [55, 35],
      [55, 55],
      [25, 55],
    ],
    color: '#f59e0b',
  },
  {
    id: 4,
    name: 'AllyRange4-NearHive',
    startMs: 8000,
    endMs: 20000,
    poly: [
      [-15, 8],
      [15, 8],
      [15, 28],
      [-15, 28],
    ],
    color: '#f59e0b',
  },
  {
    id: 5,
    name: 'AllyRange5-RightLow',
    startMs: 12000,
    endMs: 30000,
    poly: [
      [40, 5],
      [68, 5],
      [68, 25],
      [40, 25],
    ],
    color: '#f59e0b',
  },
];

// ============================================================ 示例程序（AutoRed 8 状态，两轮 cycle）

const node = (
  id: string,
  action: string,
  start: number,
  dur: number,
  durKind: 'fixed' | 'estimated' | 'open',
  params: ProgramNode['params'],
  out: ProgramNode['out'],
  extra: Partial<ProgramNode> = {},
): ProgramNode => ({
  id,
  lane: 'robot',
  action,
  t: { start, dur, durKind },
  params,
  out,
  ...extra,
});

/** 名义总时长 25200ms，距 30s 上限留 4.8s（> PARK_TIME_THRESHOLD_MS） */
export const MOCK_PROGRAM: AutoProgram = {
  version: IR_VERSION,
  name: 'AutoRed',
  teamColor: 'RED',
  notes:
    '复刻 AutoFullFeatured/AutoRed 的 8 状态循环：START_SHOOT → TO_EAT_POINT → EATING → ' +
    'TO_SHOOT_AREA → AIM_SHOOT → CYCLE_END，跑满 2 轮后 PARKING。剩余时间不足 3s 时强制停车。',
  globals: {
    START_SHOTS: 4,
    SECOND_CYCLE_FIRST_AREA: false,
    AREA_CYCLE_MODE: 0,
    CYCLES: 2,
  },
  nodes: [
    node(
      'n1',
      'shoot.autoAim',
      0,
      2500,
      'open',
      { preload: true, leadMs: 0, settleMs: 200 },
      [
        { to: 'n2', kind: 'onDone' },
        { to: 'n2', kind: 'timeout', ms: 5000 },
      ],
      { title: 'START_SHOOT', note: `起点 ${START_POSE_RED.x.toFixed(2)}, ${START_POSE_RED.y}, π` },
    ),
    node(
      'n2',
      'motion.gotoEatPoint',
      2500,
      3000,
      'estimated',
      { which: 'UNVISITED', maxSpeed: 0.85, avoidHive: true },
      [
        { to: 'n3', kind: 'onDone' },
        { to: 'n3', kind: 'timeout', ms: 4500 },
      ],
      { title: 'TO_EAT_POINT' },
    ),
    node(
      'n3',
      'intake.eat',
      5500,
      2000,
      'open',
      { power: 1, target: 3, stopOnFull: true, condition: 'auto.elapsed > 1500' },
      [
        { to: 'n4', kind: 'onDone' },
        { to: 'n4', kind: 'timeout', ms: 3000 },
      ],
      { title: 'EATING' },
    ),
    node(
      'n4',
      'motion.gotoShootArea',
      7500,
      2800,
      'estimated',
      { area: 0, mode: 'AUTO', viaHive: false },
      [
        { to: 'n5', kind: 'onDone' },
        { to: 'n5', kind: 'timeout', ms: 4000 },
      ],
      { title: 'TO_SHOOT_AREA' },
    ),
    node(
      'n5',
      'shoot.autoAim',
      10300,
      2500,
      'open',
      { preload: false, leadMs: 100, settleMs: 200 },
      [
        { to: 'n6', kind: 'onDone' },
        { to: 'n6', kind: 'timeout', ms: 5000 },
      ],
      { title: 'AIM_SHOOT' },
    ),
    node(
      'n6',
      'system.cycleEnd',
      12800,
      100,
      'fixed',
      { cycles: 2, note: 'auto.cycles >= 2' },
      [
        { to: 'n7', kind: 'onDone' },
        { to: 'n12', kind: 'gate', guard: 'auto.cycles >= 2' },
      ],
      { title: 'CYCLE_END' },
    ),
    node(
      'n7',
      'motion.gotoEatPoint',
      12900,
      2800,
      'estimated',
      { which: 'NEAREST', maxSpeed: 0.9, avoidHive: true },
      [
        { to: 'n8', kind: 'onDone' },
        { to: 'n8', kind: 'timeout', ms: 4200 },
      ],
      { title: 'TO_EAT_POINT', note: '第 2 轮' },
    ),
    node(
      'n8',
      'intake.eat',
      15700,
      1800,
      'open',
      { power: 1, target: 3, stopOnFull: true, condition: 'auto.elapsed > 1500' },
      [
        { to: 'n9', kind: 'onDone' },
        { to: 'n9', kind: 'timeout', ms: 2800 },
      ],
      { title: 'EATING', note: '第 2 轮' },
    ),
    node(
      'n9',
      'motion.gotoShootArea',
      17500,
      2600,
      'estimated',
      { area: 1, mode: 'AUTO', viaHive: true },
      [
        { to: 'n10', kind: 'onDone' },
        { to: 'n10', kind: 'timeout', ms: 3800 },
      ],
      { title: 'TO_SHOOT_AREA', note: '第 2 轮' },
    ),
    node(
      'n10',
      'shoot.autoAim',
      20100,
      2400,
      'open',
      { preload: false, leadMs: 100, settleMs: 150 },
      [
        { to: 'n11', kind: 'onDone' },
        { to: 'n11', kind: 'timeout', ms: 5000 },
      ],
      { title: 'AIM_SHOOT', note: '第 2 轮' },
    ),
    node(
      'n11',
      'system.cycleEnd',
      22500,
      100,
      'fixed',
      { cycles: 2, note: 'auto.cycles >= 2' },
      [
        { to: 'n12', kind: 'onDone' },
        { to: 'n12', kind: 'gate', guard: 'auto.cycles >= 2' },
      ],
      { title: 'CYCLE_END', note: '第 2 轮' },
    ),
    node(
      'n12',
      'motion.parkInZone',
      22600,
      2600,
      'estimated',
      { parkPose: { x: 44, y: -40, heading: Math.PI / 2 }, zone: 'AUTO', depth: 4 },
      [{ to: 'n13', kind: 'onDone' }],
      { title: 'PARKING' },
    ),
    node('n13', 'system.stop', 25200, 0, 'fixed', {}, [], { title: 'STOP' }),
    // path 泳道：只提供意图参数，不独立执行
    {
      id: 'p1',
      lane: 'path',
      action: 'motion.followPath',
      t: { start: 2500, dur: 3000, durKind: 'estimated' },
      params: {
        path: [
          { x: 55, y: -30, heading: 0 },
          { x: 40, y: -55, heading: 0 },
          { x: 24, y: -70, heading: 0 },
        ],
        speed: 0.85,
        reverse: false,
      },
      out: [],
      title: '取球路线',
      note: '意图参数：喂给 robot 泳道的 motion.gotoEatPoint',
    },
  ],
  allyZones: MOCK_ALLY_ZONES,
};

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
