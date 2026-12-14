/**
 * 预置自动程序 —— 把队伍**已经手写好、真机跑过**的自动阶段翻译成 IR，
 * 让「自动程序生成器」一打开就有可参照的真实样例，而不是从空画布开始。
 *
 * 为什么不做成 JSON 文件而是内联 TS 常量：
 * 1. 不 import JSON 就不需要动 `tsconfig.json` 的 `resolveJsonModule`（改它会影响全部既有构建）；
 * 2. 常量带类型，写错 action id / 参数 key 会在 `tsc --noEmit` 阶段就报出来；
 * 3. 同一个文件里能用 `buildProgram()` 自动算时序与边，避免手抄时间戳错位。
 *
 * **翻译口径**（`AutoFullFeatured/AutoOpModes/AutoRed.java` → IR）：
 * - `AutoRed` 是「动作队列空闲驱动」的循环：`if (!actionRunner.isBusy())` 才推进状态。
 *   在 IR 里这条语义恰好等价于 **`onDone` 边**（本节点 action 跑完 → 下一节点）。
 * - `while (shotsFired < START_SHOTS)` 连发 4 球 → IR 里拆成 **4 个串联的 `shoot.autoAim` 节点**
 *   （解释器每投递一个 `shoot.autoAim` 就把 `shots` 加一，四个节点正好 4 球）。
 * - `cyclesDone >= CYCLES` 转停车 → IR 里用 **`system.cycleEnd` + `gate` 边 `cycles >= 2`**。
 *   `system.cycleEnd` 是零时长的打点节点，解释器投递它时把 `cycles` 加一；
 *   没有它 `cycles` 永远是 0，gate 永不成立，程序会一直循环到 30 秒兜底停车。
 * - `sweeper.raiseShovelIfNotUp()` 散落在三个状态开头 → 在「显式铲子」变体里变成
 *   `intake.shovelUp` / `intake.shovelDown` 节点，让图上看得见。
 * - `AutoStartOptions.startShoot()`（开局是否发射）→ 想「不发射」就直接删掉前 4 个节点。
 * - `areaCycleMode()` 每圈换发射区 → IR 里两条 cycle 分别写死 `areaIndex`，
 *   第三种模式（EVERY）可通过再加一轮或改参数表达。
 *
 * **时间口径**：`t.dur` 只是编辑器的时间轴排布估计（`AutoProgramOpMode` 解释执行时
 * 只认 gate / timeout / onDone 三条边，不读 `t.dur`），所以这里的数值是「实测量级」的近似，
 * 用于预算条与视觉排布；真机实际耗时由各个 Action 自己决定。
 */

import {
  AUTONOMOUS_DURATION_MS,
  IR_VERSION,
  START_POSE_BLUE,
  START_POSE_RED,
  type AllyZoneRecipe,
  type AutoProgram,
  type DurKind,
  type Edge,
  type ProgramNode,
} from '../model/ir';
import type { ParamValue } from '../model/spec';

// ============================================================ 盟友区（AutoParams.ALLY_ZONE_1..5 的红队投影）

/**
 * 队友（盟友）自动阶段的占位区间 —— 一份数据两用：
 * 1. 时间轴「队友（推定）」泳道的色块；
 * 2. 场地上我们自己的**禁入区**（`)` `inForbidden` 的判据来源）。
 *
 * 数值来自 `AutoParams` 里队员手调的矩形，**是推定值而非实测**（没有跨队通信，
 * 物理上拿不到队友的真实轨迹），UI 上必须标「推定」。
 */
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

/** 中心对称镜像（红队 → 蓝队）：坐标取反，多边形顶点顺序保持不变（凸多边形仍有效） */
function mirrorZones(zones: AllyZoneRecipe[]): AllyZoneRecipe[] {
  return zones.map((z) => ({
    ...z,
    poly: z.poly.map(([x, y]) => [-x, -y] as [number, number]),
  }));
}

// ============================================================ 节点定义（声明式）

/** 一个节点的声明（不含 id / 起始时刻 / 出边，这三样由 `buildProgram` 算） */
interface Step {
  action: string;
  /** 名义时长（ms），仅用于时间轴排布与预算 */
  dur: number;
  kind: DurKind;
  params?: Record<string, ParamValue>;
  title?: string;
  note?: string;
  /** 额外挂一条 gate 边：guard 成立时跳去 `park`；不成立则走 onDone 继续 */
  parkGate?: string;
  /** 显式 timeout 边（缺省按 `dur × 1.6` 自动算；`dur` 为 0 则不加） */
  timeoutMs?: number;
  /** 不走自动 onDone，改为终止（最后节点） */
  terminal?: boolean;
}

/**
 * 把 Step 列表铺成 ProgramNode 列表。
 *
 * - id 依次 `n01`、`n02`……
 * - `start` 由前面所有节点的 `dur` 累加（**单调排布**：AutoRed 的两轮循环在时间上本来就是
 *   先后发生的，不存在并行分支，所以累加是正确的排布）
 * - 出边：默认 `onDone → 下一节点`；`dur > 0` 再加 `timeout(ms) → 下一节点`；
 *   `parkGate` 再加 `gate(guard) → PARKING 节点`（PARKING 是列表里 `action === 'system.park'`
 *   的那个节点，按 id 找）
 */
function buildProgram(name: string, teamColor: 'RED' | 'BLUE', steps: Step[]): AutoProgram {
  const ids = steps.map((_, i) => `n${String(i + 1).padStart(2, '0')}`);
  const parkIndex = steps.findIndex((s) => s.action === 'system.park');
  const parkId = parkIndex >= 0 ? ids[parkIndex] : null;

  let cursor = 0;
  const nodes: ProgramNode[] = steps.map((step, i) => {
    const id = ids[i];
    const nextId = i + 1 < steps.length ? ids[i + 1] : null;

    const out: Edge[] = [];
    if (!step.terminal && nextId !== null) {
      out.push({ to: nextId, kind: 'onDone' });
      if (step.dur > 0) {
        const ms = step.timeoutMs ?? Math.round((step.dur * 1.6) / 100) * 100;
        out.push({ to: nextId, kind: 'timeout', ms: Math.max(ms, step.dur + 500) });
      }
    }
    if (step.parkGate !== undefined && parkId !== null && parkId !== id) {
      out.push({ to: parkId, kind: 'gate', guard: step.parkGate, label: step.parkGate });
    }

    const node: ProgramNode = {
      id,
      lane: 'robot',
      action: step.action,
      t: { start: cursor, dur: step.dur, durKind: step.kind },
      params: step.params ?? {},
      out,
    };
    if (step.title !== undefined) node.title = step.title;
    if (step.note !== undefined) node.note = step.note;
    cursor += step.dur;
    return node;
  });

  return {
    version: IR_VERSION,
    name,
    teamColor,
    notes: '',
    globals: {
      START_SHOTS: 4,
      SECOND_CYCLE_FIRST_AREA: false,
      AREA_CYCLE_MODE: 0,
      CYCLES: 2,
    },
    nodes,
    allyZones: teamColor === 'BLUE' ? mirrorZones(MOCK_ALLY_ZONES) : MOCK_ALLY_ZONES.map((z) => ({ ...z })),
  };
}

/** 路径泳道的意图节点：不参与执行（解释器只跑 robot 泳道），只给人看路线走向 */
function pathLaneNode(
  id: string,
  action: string,
  start: number,
  dur: number,
  params: Record<string, ParamValue>,
  title: string,
): ProgramNode {
  return {
    id,
    lane: 'path',
    action,
    t: { start, dur, durKind: 'estimated' },
    params,
    out: [],
    title,
    note: '路径意图：只标注走向，解释器不执行本泳道',
  };
}

// ============================================================ 预置 1：AutoRed（忠实复刻）

const AUTO_RED_STEPS: Step[] = [
  // ======== START_SHOOT：预载的 4 球连发（AutoRed 里 `while (shotsFired < START_SHOTS)`）========
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 1 球（开局预载）' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 2 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 3 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 4 球' },

  // ======== 第 1 轮 ========
  {
    action: 'motion.goToNearestEatPoint',
    dur: 2800,
    kind: 'estimated',
    title: 'TO-EAT-POINT',
    note: 'AutoRed 用 GoToUnvisitedEatPointAvoidHive；注册表里对应「去最近集球点」',
  },
  {
    action: 'intake.eat',
    dur: 1600,
    kind: 'fixed',
    params: { durationMs: 1600 },
    title: 'EATING',
    note: 'EatAction 内部会 setShovelDown',
  },
  {
    action: 'motion.goToShootArea',
    dur: 2600,
    kind: 'estimated',
    params: { areaIndex: 1, throughHive: false, preload: false },
    title: 'TO-SHOOT-AREA',
    note: 'areaIndex 1 = FIRST；不绕 Hive',
  },
  { action: 'shoot.autoAim', dur: 2400, kind: 'open', title: 'AIM-SHOOT' },
  {
    action: 'system.cycleEnd',
    dur: 0,
    kind: 'fixed',
    title: 'CYCLE-END',
    parkGate: 'cycles >= 2',
    note: 'cycles 加一；满 2 轮转停车',
  },

  // ======== 第 2 轮 ========
  {
    action: 'motion.goToNearestEatPoint',
    dur: 2200,
    kind: 'estimated',
    title: 'TO-EAT-POINT',
    note: '第 2 轮（AutoRed 的 SECOND_CYCLE_FIRST_AREA 会影响挑哪个区）',
  },
  { action: 'intake.eat', dur: 1500, kind: 'fixed', params: { durationMs: 1500 }, title: 'EATING' },
  {
    action: 'motion.goToShootArea',
    dur: 2400,
    kind: 'estimated',
    params: { areaIndex: 2, throughHive: true, preload: false },
    title: 'TO-SHOOT-AREA',
    note: 'areaIndex 2 = SECOND；绕 Hive',
  },
  { action: 'shoot.autoAim', dur: 2200, kind: 'open', title: 'AIM-SHOOT' },
  {
    action: 'system.cycleEnd',
    dur: 0,
    kind: 'fixed',
    title: 'CYCLE-END',
    parkGate: 'cycles >= 2',
    note: '第 2 轮；cycles = 2 → 停车',
  },

  // ======== PARKING ========
  {
    action: 'system.park',
    dur: 2600,
    kind: 'fixed',
    params: { leadMs: 3000 },
    title: 'PARKING',
    terminal: true,
    note: 'AutoRed 的 startParking(matchTime)；兜底逻辑在剩余不足 3s 时也会自动投递',
  },
];

// ============================================================ 预置 3：把预载与铲子显式化

const AUTO_RED_PRELOAD_STEPS: Step[] = [
  {
    action: 'shoot.preload',
    dur: 1000,
    kind: 'fixed',
    params: { durationMs: 1000 },
    title: 'PRELOAD',
    note: '开局先把飞轮拉到预载转速——省掉第 1 球干等加速的 1~2 秒',
  },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 1 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 2 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 3 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 4 球' },

  // ---- 第 1 轮 ----
  { action: 'motion.goToNearestEatPoint', dur: 2800, kind: 'estimated', title: 'TO-EAT-POINT' },
  {
    action: 'intake.shovelDown',
    dur: 250,
    kind: 'fixed',
    params: { durationMs: 250 },
    title: 'SHOVEL-DOWN',
    note: '把「放铲」从 EatAction 内部副作用提到图上，可单独调时长',
  },
  { action: 'intake.eat', dur: 1600, kind: 'fixed', params: { durationMs: 1600 }, title: 'EATING' },
  {
    action: 'intake.shovelUp',
    dur: 250,
    kind: 'fixed',
    params: { durationMs: 250 },
    title: 'SHOVEL-UP',
    note: 'AutoRed 在 TO_SHOOT_AREA / AIM_SHOOT 开头调 raiseShovelIfNotUp()，这里显式化',
  },
  {
    action: 'motion.goToShootArea',
    dur: 2600,
    kind: 'estimated',
    params: { areaIndex: 1, throughHive: false, preload: true },
    title: 'TO-SHOOT-AREA',
    note: '途中预载 = true：跑路的同时飞轮加速、炮塔跟目标',
  },
  { action: 'shoot.autoAim', dur: 2400, kind: 'open', title: 'AIM-SHOOT' },
  { action: 'system.cycleEnd', dur: 0, kind: 'fixed', title: 'CYCLE-END', parkGate: 'cycles >= 2' },

  // ---- 第 2 轮 ----
  { action: 'motion.goToNearestEatPoint', dur: 2200, kind: 'estimated', title: 'TO-EAT-POINT', note: '第 2 轮' },
  {
    action: 'intake.shovelDown',
    dur: 250,
    kind: 'fixed',
    params: { durationMs: 250 },
    title: 'SHOVEL-DOWN',
  },
  { action: 'intake.eat', dur: 1500, kind: 'fixed', params: { durationMs: 1500 }, title: 'EATING' },
  {
    action: 'intake.shovelUp',
    dur: 250,
    kind: 'fixed',
    params: { durationMs: 250 },
    title: 'SHOVEL-UP',
  },
  {
    action: 'motion.goToShootArea',
    dur: 2400,
    kind: 'estimated',
    params: { areaIndex: 2, throughHive: true, preload: true },
    title: 'TO-SHOOT-AREA',
    note: '第 2 轮；绕 Hive 且途中预载',
  },
  { action: 'shoot.autoAim', dur: 2200, kind: 'open', title: 'AIM-SHOOT' },
  {
    action: 'system.cycleEnd',
    dur: 0,
    kind: 'fixed',
    title: 'CYCLE-END',
    parkGate: 'cycles >= 2',
    note: '第 2 轮',
  },

  { action: 'system.park', dur: 2600, kind: 'fixed', params: { leadMs: 3000 }, title: 'PARKING', terminal: true },
];

// ============================================================ 预置清单

/** 一条预置 */
export interface PresetEntry {
  id: string;
  /** 下拉里显示的名字 */
  label: string;
  /** 一句话说明（下拉 title + 载入后 toast） */
  desc: string;
  program: AutoProgram;
}

function withNotes(program: AutoProgram, notes: string): AutoProgram {
  return { ...program, notes };
}

const autoRed = withNotes(
  buildProgram('AutoRed', 'RED', AUTO_RED_STEPS),
  '忠实复刻 AutoFullFeatured/AutoOpModes/AutoRed：开局 4 球 → 两轮「去集球点 → 吸球 → 去发射区 → 瞄准发射」' +
    '→ 停车。状态名与 AutoRed 的 AutoState 枚举一一对应（START_SHOOT / TO_EAT_POINT / EATING / ' +
    'TO_SHOOT_AREA / AIM_SHOOT / CYCLE_END / PARKING）。第 2 轮换到 SECOND 区并绕 Hive。',
);

const autoBlue = withNotes(
  buildProgram('AutoBlue', 'BLUE', AUTO_RED_STEPS),
  'AutoRed 的蓝队镜像：teamColor = BLUE，盟友区沿中心对称取反。动作序列完全相同——' +
    '场地相关的位姿由各个 Action 内部按 teamColor 计算，IR 里不需要重复一份坐标。',
);

const autoRedPreload = withNotes(
  buildProgram('AutoRedPreload', 'RED', AUTO_RED_PRELOAD_STEPS),
  '在 AutoRed 基础上把三件原本藏在代码里的事变成可见节点：①开局显式飞轮预载；' +
    '②放铲 / 抬铲各自成为独立节点可单独计时；③去发射区途中开启「途中预载」，' +
    '跑路的同时把飞轮转速和炮塔仰角预备好。名义总时长比忠实版多约 0.5s，但实际发射间隔更短。',
);

// 路径泳道的示意节点（只挂在第一个预置上，避免每个预置都重复）
autoRed.nodes.push(
  pathLaneNode(
    'p01',
    'motion.routineMove',
    4400,
    2800,
    { target: { x: 24, y: -71, heading: 0 }, preload: false },
    '取球路线',
  ),
);

// ============================================================ 预置 4/5：整体合成型（AutoRedCycle / AutoRedContinuous）

/**
 * `AutoRedCycle` 的写法完全不同：它**不把一轮拆成四个状态**，而是开局用
 * `SequentialAction(4 个 AutoAimAction)` 发完 4 球，然后每轮只往队列里塞**一个**
 * `AutoCycleAction`（去集球点 → 吸 → 去发射区 → 瞄准 → 发射，全在内部），
 * 靠 `cycleCount++` 和 `areaCycleMode()` 决定下一轮去哪个区。
 *
 * 翻译成 IR 就退化成一个自环节点 —— 这是 IR 表达力的**下界**，也是「忠实复刻」的
 * 另一个极端：节点少但一个节点内部干了很多事，图上信息量低。两种预置都留着，
 * 正好让人对比「细粒度 vs 粗粒度」。
 */
const AUTO_RED_COARSE_STEPS: Step[] = [
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 1 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 2 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 3 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 4 球' },
  {
    action: 'shoot.autoCycle',
    dur: 9000,
    kind: 'open',
    params: { areaIndex: 1, includeAim: true },
    title: 'CYCLE',
    note: 'AutoRedCycle 的每一轮就是一个 AutoCycleAction：内部依次走 去集球点→吸球→去发射区→瞄准→发射',
  },
  {
    action: 'shoot.autoCycle',
    dur: 8500,
    kind: 'open',
    params: { areaIndex: 2, includeAim: true },
    title: 'CYCLE',
    note: '第 2 轮：areaCycleMode 决定去 FIRST 还是 SECOND，这里写死 SECOND',
  },
  {
    action: 'system.park',
    dur: 2600,
    kind: 'fixed',
    params: { leadMs: 3000 },
    title: 'PARKING',
    terminal: true,
  },
];

/**
 * `AutoRedContinuous`：开局 4 球之后挂**一个** `ContinuousRouteAction`，
 * 它在内部无限循环「最省时的取球-发射路线」，直到剩余时间不足才停泊。
 *
 * IR 里用 `shoot.continuousRoute` + 一条 `timeout` 边到 PARKING 表达：
 * 这个 action 自己不会「跑完」，所以只能靠时间边切出来 —— 这正是 `OPEN` 时长
 * （预估但无上限）的用途。**注意**：`onDone` 边在这里永远不触发，只有 timeout 生效。
 */
const AUTO_RED_CONTINUOUS_STEPS: Step[] = [
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 1 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 2 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 3 球' },
  { action: 'shoot.autoAim', dur: 1100, kind: 'open', title: 'START-SHOOT', note: '第 4 球' },
  {
    action: 'shoot.continuousRoute',
    dur: 20000,
    kind: 'open',
    params: { areaIndex: 1 },
    title: 'CONTINUOUS',
    note: 'ContinuousRouteAction 内部自循环，不会返回 done；靠超时边切到停车',
    timeoutMs: 20000,
  },
  {
    action: 'system.park',
    dur: 2600,
    kind: 'fixed',
    params: { leadMs: 3000 },
    title: 'PARKING',
    terminal: true,
  },
];

// 路径泳道的示意节点在下面 `autoRed` 定义之后追加（避免每个预置都重复一份）

const autoRedCoarse = withNotes(
  buildProgram('AutoRedCoarse', 'RED', AUTO_RED_COARSE_STEPS),
  '复刻 AutoRedCycle：开局 4 球后，每一轮只用**一个** shoot.autoCycle 节点代表' +
    '「去集球点 → 吸球 → 去发射区 → 瞄准 → 发射」整条内部流程。与「忠实复刻」对照着看，' +
    '能直观感受「节点粗 / 细」对状态机可读性的影响——粗粒度节点少、时间轴干净，' +
    '但出了问题只能靠 action 内部的日志排查。',
);

const autoRedContinuous = withNotes(
  buildProgram('AutoRedContinuous', 'RED', AUTO_RED_CONTINUOUS_STEPS),
  '复刻 AutoRedContinuous：开局 4 球后挂一个连续路线节点，它在内部无限循环最省时的' +
    '取球-发射路线，不会返回 done —— 所以 IR 里只能用 20s 的超时边把它切到停车。' +
    '这是「open 时长」这种节点的典型用法，也说明了为什么解释器不能只认 onDone。',
);

/** 全部预置（顺序即下拉顺序；第一个同时充当「没有机器人时的示例程序」） */
export const PRESETS: PresetEntry[] = [
  {
    id: 'autoRed',
    label: 'AutoRed（忠实复刻）',
    desc: '开局 4 球 + 两轮取球发射 + 停车；与 AutoFullFeatured/AutoRed 状态一一对应',
    program: autoRed,
  },
  {
    id: 'autoBlue',
    label: 'AutoBlue（蓝队镜像）',
    desc: '同一套动作序列，teamColor = BLUE，盟友区中心对称',
    program: autoBlue,
  },
  {
    id: 'autoRedPreload',
    label: 'AutoRed + 预载/铲子',
    desc: '把飞轮预载、放铲抬铲显式做成节点，并在去发射区途中开启预载',
    program: autoRedPreload,
  },
  {
    id: 'autoRedCoarse',
    label: 'AutoRedCycle（粗粒度）',
    desc: '每轮只用一个 shoot.autoCycle 节点，内部走完整流程；与忠实复刻对照',
    program: autoRedCoarse,
  },
  {
    id: 'autoRedContinuous',
    label: 'AutoRedContinuous（连续路线）',
    desc: '一个连续路线节点内部自循环，靠 20s 超时边切到停车',
    program: autoRedContinuous,
  },
];

/** 按 id 找预置（找不到返回 `undefined`，UI 容错） */
export function findPreset(id: string): PresetEntry | undefined {
  return PRESETS.find((p) => p.id === id);
}

/** 默认示例程序（离线 mock 与「新建」的兜底都指向它） */
export const MOCK_PROGRAM: AutoProgram = PRESETS[0].program;

/** 预置的名义总时长（给 UI 提示「30s 还剩多少」用） */
export function presetBudgetMs(entry: PresetEntry): number {
  return AUTONOMOUS_DURATION_MS - entry.program.nodes.reduce((sum, n) => sum + (n.lane === 'robot' ? n.t.dur : 0), 0);
}

/** 起点位姿（说明文字用，真机由各 Action 内部按 teamColor 取） */
export const PRESET_START_POSES = { RED: START_POSE_RED, BLUE: START_POSE_BLUE } as const;

/** 一条边都没有的节点数（预置自检：正常应为 0 或 1 个终止节点） */
export function countTerminalNodes(program: AutoProgram): number {
  return program.nodes.filter((n) => n.lane === 'robot' && n.out.length === 0).length;
}
