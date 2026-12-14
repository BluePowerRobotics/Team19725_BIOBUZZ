/**
 * Mock 注册表 —— 与机器人端 `AutoActionRegistry` 的 **17 个真实 action id 一一对应**。
 *
 * 为什么单独一个文件：这份数据必须和 Java 侧 `TeamCode/.../Auto/AutoEditor/AutoActionRegistry.java`
 * 保持逐字一致（id / 参数 key / 默认值 / 时长模型），否则「没有机器人时点出来的程序」
 * 一到真机就会被解释器报 `未注册的 action`。单独放一个文件方便和 Java 那张注册表逐条对照。
 *
 * 对照表（Java 里的 `registerXxx()` → 这里的一条）：
 * - `registerAutoAim()`                      → `shoot.autoAim`            无参数
 * - `registerAutoCycle()`                    → `shoot.autoCycle`          areaIndex / includeAim
 * - `registerAimShootWithChassis()`          → `shoot.aimShootChassis`    无参数
 * - `registerContinuousRoute()`              → `shoot.continuousRoute`    areaIndex
 * - `registerPreload()`                      → `shoot.preload`            durationMs
 * - `registerEat()`                          → `intake.eat`               durationMs
 * - `registerShovel()`                       → `intake.shovelDown` / `intake.shovelUp`  durationMs
 * - `registerGoToEatPoint()`                 → `motion.goToEatPoint`      pointIndex
 * - `registerGoToNearestEatPoint()`          → `motion.goToNearestEatPoint`  无参数
 * - `registerGoToShootArea()`                → `motion.goToShootArea`     areaIndex / throughHive / preload
 * - `registerGoToStopPose()`                 → `motion.goToStopPose`      target
 * - `registerGoToNearestShootAreaAvoidHive()`→ `motion.goToNearestShootAreaAvoidHive`  preload
 * - `registerGoToShootAreaNearestVertices()` → `motion.goToShootAreaNearestVertices`  无参数
 * - `registerShootAreaApproach()`            → `motion.shootAreaApproach` areaIndex / throughHive
 * - `registerRoutineMove()`                  → `motion.routineMove`       target / preload
 * - `registerParkInZone()`                   → `system.park`              leadMs
 * - `registerCycleEnd()`                     → `system.cycleEnd`          无参数（零时长）
 *
 * 参数类型故意覆盖 `number / int / bool / pose` 四种；`enum / teamColor / poseList / expression`
 * 在真机注册表里暂时没有 action 用到，mock 里也不虚构——**宁可少一种控件，也不能让队伍
 * 在 mock 下组出真机跑不了的程序**。
 */

import type { Registry } from '../model/spec';

/** 17 个 action，id 与参数与 Java 端 `AutoActionRegistry` 逐条对应 */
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
    // ---------------------------------------------------------------- 发射
    {
      id: 'shoot.autoAim',
      name: '自动瞄准',
      category: 'shoot',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoAimAction',
      doc: '原地转向把炮塔对准发射目标点，直到角度误差进入容差。构造只有 (drive, turret)，无参数。',
      duration: { kind: 'open', estimateMs: 2500, timeoutMs: 5000 },
      params: [],
      signals: [],
      reads: ['pose'],
      writes: ['turret'],
    },
    {
      id: 'shoot.autoCycle',
      name: '自动循环',
      category: 'shoot',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoCycleAction',
      doc: '一轮完整的吸球→瞄准→发射循环。投递本节点时解释器会把 cycles 计数 +1。',
      duration: { kind: 'open', estimateMs: 8000, timeoutMs: 15000 },
      params: [
        {
          key: 'areaIndex',
          label: '发射区(0=自动)',
          type: 'int',
          default: 0,
          min: 0,
          max: 2,
          group: 'main',
        },
        { key: 'includeAim', label: '包含瞄准', type: 'bool', default: true, group: 'main' },
      ],
      signals: [],
      reads: ['pose', 'ballCount'],
      writes: ['drive', 'sweeper', 'turret'],
    },
    {
      id: 'shoot.aimShootChassis',
      name: '炮塔瞄准并发射(底盘参与)',
      category: 'shoot',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoTurretAimShootWithChassisAction',
      doc: '炮塔瞄准的同时允许底盘微调，角度进入容差后发射。',
      duration: { kind: 'open', estimateMs: 2500, timeoutMs: 5000 },
      params: [],
      signals: [],
      reads: ['pose'],
      writes: ['turret', 'drive'],
    },
    {
      id: 'shoot.continuousRoute',
      name: '连续巡航发射',
      category: 'shoot',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ContinuousRouteAction',
      doc: '不停车，边移动边瞄准发射，直到本段弹药打完。',
      duration: { kind: 'open', estimateMs: 6000, timeoutMs: 12000 },
      params: [
        {
          key: 'areaIndex',
          label: '发射区(0=自动)',
          type: 'int',
          default: 0,
          min: 0,
          max: 2,
          group: 'main',
        },
      ],
      signals: [],
      reads: ['pose'],
      writes: ['turret', 'sweeper', 'drive'],
    },
    {
      id: 'shoot.preload',
      name: '飞轮预载',
      category: 'shoot',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoEditor.actions.PreloadAction',
      doc:
        '原地不动，让飞轮提前加速到预载转速、炮塔提前算好仰角。放在移动或瞄准节点之前可省 1~2 秒加速时间；' +
        '想边走边加速请改用移动节点的「途中预载」参数。',
      duration: { kind: 'fixed', estimateMs: 1500, timeoutMs: 8000 },
      params: [
        {
          key: 'durationMs',
          label: '预载时长',
          type: 'int',
          default: 1500,
          unit: 'ms',
          min: 200,
          max: 8000,
          group: 'timing',
        },
      ],
      signals: [],
      reads: ['pose'],
      writes: ['turret'],
    },

    // ---------------------------------------------------------------- 集球
    {
      id: 'intake.eat',
      name: '吸球',
      category: 'intake',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.EatAction',
      doc: '吸球电机正转，直到球满或超时。',
      duration: { kind: 'fixed', estimateMs: 2500, timeoutMs: 4000 },
      params: [
        {
          key: 'durationMs',
          label: '持续时间',
          type: 'int',
          default: 2500,
          unit: 'ms',
          min: 200,
          max: 6000,
          group: 'timing',
        },
      ],
      signals: [],
      reads: [],
      writes: ['sweeper'],
    },
    {
      id: 'intake.shovelDown',
      name: '放下铲子',
      category: 'intake',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoEditor.actions.ShovelAction',
      doc: '把铲子舵机放到集球位，等舵机走完再交棒给下一个节点。',
      duration: { kind: 'fixed', estimateMs: 250, timeoutMs: 1500 },
      params: [
        {
          key: 'durationMs',
          label: '动作时长',
          type: 'int',
          default: 250,
          unit: 'ms',
          min: 100,
          max: 1500,
          group: 'timing',
        },
      ],
      signals: [],
      reads: [],
      writes: ['sweeper'],
    },
    {
      id: 'intake.shovelUp',
      name: '抬起铲子',
      category: 'intake',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoEditor.actions.ShovelAction',
      doc: '把铲子抬到行驶位，避免去发射区的路上刮到场地。',
      duration: { kind: 'fixed', estimateMs: 250, timeoutMs: 1500 },
      params: [
        {
          key: 'durationMs',
          label: '动作时长',
          type: 'int',
          default: 250,
          unit: 'ms',
          min: 100,
          max: 1500,
          group: 'timing',
        },
      ],
      signals: [],
      reads: [],
      writes: ['sweeper'],
    },

    // ---------------------------------------------------------------- 移动
    {
      id: 'motion.goToEatPoint',
      name: '去集球点',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToEatPointAction',
      doc: '沿预定轨迹前往指定的集球点（1 起）。',
      duration: { kind: 'estimated', estimateMs: 3000, timeoutMs: 8000 },
      params: [
        { key: 'pointIndex', label: '集球点', type: 'int', default: 1, min: 1, max: 9, group: 'main' },
      ],
      signals: [],
      reads: ['pose'],
      writes: ['drive'],
    },
    {
      id: 'motion.goToNearestEatPoint',
      name: '去最近集球点',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToNearestEatPointAction',
      doc: '就近选择未被访问过的集球点并前往。',
      duration: { kind: 'estimated', estimateMs: 3000, timeoutMs: 8000 },
      params: [],
      signals: [],
      reads: ['pose'],
      writes: ['drive'],
    },
    {
      id: 'motion.goToShootArea',
      name: '去发射区',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToShootAreaAction',
      doc: '前往第一/第二发射区。areaIndex 只接受 1（FIRST）或 2（SECOND）。',
      duration: { kind: 'estimated', estimateMs: 3000, timeoutMs: 9000 },
      params: [
        { key: 'areaIndex', label: '发射区', type: 'int', default: 1, min: 1, max: 2, group: 'main' },
        { key: 'throughHive', label: '绕行蜂巢', type: 'bool', default: false, group: 'path' },
        { key: 'preload', label: '途中预载飞轮', type: 'bool', default: false, group: 'path' },
      ],
      signals: [],
      reads: ['pose'],
      writes: ['drive'],
    },
    {
      id: 'motion.goToNearestShootAreaAvoidHive',
      name: '去最近发射区(绕蜂巢)',
      category: 'motion',
      impl:
        'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToNearestShootAreaAvoidHiveAction',
      doc: '就近选择发射区并绕开蜂巢区域前往。',
      duration: { kind: 'estimated', estimateMs: 3500, timeoutMs: 9000 },
      params: [{ key: 'preload', label: '途中预载飞轮', type: 'bool', default: false, group: 'path' }],
      signals: [],
      reads: ['pose'],
      writes: ['drive', 'sweeper'],
    },
    {
      id: 'motion.goToShootAreaNearestVertices',
      name: '去最近发射区顶点',
      category: 'motion',
      impl:
        'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToShootAreaNearestVerticesAction',
      doc: '比较两个发射区的所有顶点，去几何距离最近的那个。',
      duration: { kind: 'estimated', estimateMs: 2500, timeoutMs: 6000 },
      params: [],
      signals: [],
      reads: ['pose'],
      writes: ['drive'],
    },
    {
      id: 'motion.shootAreaApproach',
      name: '发射区接近段',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ShootAreaApproachAction',
      doc: '按给定的基础航点接近指定发射区，可指定是否绕行 Hive。',
      duration: { kind: 'estimated', estimateMs: 2500, timeoutMs: 6000 },
      params: [
        { key: 'areaIndex', label: '发射区', type: 'int', default: 1, min: 1, max: 2, group: 'main' },
        { key: 'throughHive', label: '绕行 Hive', type: 'bool', default: false, group: 'path' },
      ],
      signals: [],
      reads: ['pose'],
      writes: ['drive'],
    },
    {
      id: 'motion.goToStopPose',
      name: '回安全位',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose',
      doc: '从当前位置直行到给定安全位（禁区脱困用）。',
      duration: { kind: 'estimated', estimateMs: 1500, timeoutMs: 5000 },
      params: [
        {
          key: 'target',
          label: '安全位',
          type: 'pose',
          default: { x: 0, y: 0, heading: 0 },
          group: 'main',
        },
      ],
      signals: [],
      reads: ['pose'],
      writes: ['drive'],
    },
    {
      id: 'motion.routineMove',
      name: '移动到点',
      category: 'motion',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineMoveAction',
      doc: '直线移动到一个指定位姿（x, y, headingDeg）。',
      duration: { kind: 'estimated', estimateMs: 2000, timeoutMs: 6000 },
      params: [
        {
          key: 'target',
          label: '目标位姿',
          type: 'pose',
          default: { x: 0, y: 0, heading: 0 },
          group: 'main',
        },
        { key: 'preload', label: '途中预载飞轮', type: 'bool', default: false, group: 'path' },
      ],
      signals: [],
      reads: ['pose'],
      writes: ['drive'],
    },

    // ---------------------------------------------------------------- 系统
    {
      id: 'system.park',
      name: '停泊',
      category: 'system',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ParkInZoneAction',
      doc: '在比赛末尾开进停泊区并停机。兜底逻辑会在剩余时间不足时自动投递它。',
      duration: { kind: 'fixed', estimateMs: 3000, timeoutMs: 6000 },
      params: [
        {
          key: 'leadMs',
          label: '提前量',
          type: 'int',
          default: 3000,
          unit: 'ms',
          min: 0,
          max: 10000,
          group: 'timing',
        },
      ],
      signals: [],
      reads: ['pose', 'remaining'],
      writes: ['drive'],
    },
    {
      id: 'system.cycleEnd',
      name: '循环收尾',
      category: 'system',
      impl: 'org.firstinspires.ftc.teamcode.Auto.AutoEditor.actions.CycleEndAction',
      doc:
        '零时长的打点节点：把「跑完一圈」画在状态机上，让轮次计数 +1。' +
        '放在每圈末尾，后面接 gate 边（如 cycles >= 2）决定继续还是停车。',
      duration: { kind: 'fixed', estimateMs: 0, timeoutMs: 100 },
      params: [],
      signals: [],
      reads: [],
      writes: [],
    },
  ],
};
