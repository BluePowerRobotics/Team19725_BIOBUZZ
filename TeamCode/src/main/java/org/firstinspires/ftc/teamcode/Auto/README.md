# Auto 目录总览

本目录包含 BIOBUZZ 的全部自动阶段代码，按**四层架构**组织：
**路线层**（`Route/`）→ **Action 层**（`Action/Move|Score|Avoid`）→ **Action 调用层**（`ActionCall/`）
→ **主程序层**（`OpModes/`），外加底盘自动标定与离线工具。

> 所有点位（起始位姿、发射区域、取球点、停靠位）统一存放在
> [`Parameter/HypParams.java`](../Parameter/HypParams.java)，赛前标定一次即可。
> Pedro Pathing 导出的 `.pp.json` 与转换规则见 [PedroPaths.md](PedroPaths.md)。

---

## 1. 目录结构

```
Auto/
├── Route/                       路线层：所有自动程序的路线，按组存放
│   ├── RouteKey.java            路线唯一寻址键（30 个）
│   ├── AutoRoutes.java          路线总入口：route(key, team) / startPose(key, team)
│   ├── PathEngine.java          段声明 → Action（Pedro line 1:1 直译 RR 原语）
│   ├── RoutinePathDataBase.java Pedro→RR 换算、mirror、smartPark
│   ├── ParkMirrorY/  HiveDown/  ParkAfterHiveDown/
│   ├── ShootAndParkMirrorY/  ShootAndParkPushGroundBall/  ShootAndParkTakeGroundBall/
│   ├── Routine/  RoutinePushGroundBall/      各组路线数据类（path* / *PathJsonData / *.pp.json；点位表 = path* 的 POINTS）
│   └── tools/                   离线查看器：PathViewer / SmartParkViewer / PathOnlyRoutes / AllAutoRoutesViewer
├── Action/                      底层 Action
│   ├── Move/                    移动类（25）：GoTo* / *RouteAction / RoutineMove / SplineMove / SweepMove / ParkInZone / HiveSideSwap
│   ├── Score/                   得分类（8）：EatAction / FixedShoot / ManualFeedShoot / *AimAction / *AimShootWithChassis
│   └── Avoid/                   避障类（1）：AllyZoneHoldAction（盟友活动区守卫）
├── ActionCall/                  Action 调用层
│   ├── AutoBoard / AutoStep / AutoContext / AutoActionDispatcher
│   └── FullFeatured|Conservative|Routine/     三板块调用程序
├── OpModes/                     主程序层
│   ├── AutoOpModeBase.java      自动 OpMode 公共骨架（硬件 + 生命周期 + 停靠窗口）
│   ├── FullFeatured/  Conservative/  Routine/  比赛程序
│   ├── PathOnly/                纯路径调试程序（51 个）
│   └── Test/                    ActionTest / PathTest / VisionTest 测试程序（25 个）
├── Calibration/                 底盘 SVA / PID 自动标定（1 个 TeleOp + 5 个辅助类）
├── AutoEditor/                  自动程序图形化编辑器（离线工具）
├── PedroPaths.md                Pedro 路径 → Road Runner 转换全记录
└── README.md                    本文件
```

---

## 2. 程序族

| 程序族 | 核心特点 | 适用场景 |
|---|---|---|
| **AutoFullFeatured** | 状态机 + 就近选发射区域 + 途中按实时球门改道（`ShootAreaApproachAction`）+ 抬升侧二次检查（`LiftedSideAimShootAction`） | 常规比赛，追求单周期最短 |
| **AutoConservative** | 单段直达、不做途中改道；仅保留到达后的抬升侧检查 | 场地不确定、调试时间紧 |
| **AutoRoutine** | 点位固定（`HypParams`）+ 固定路径（`PathEngine` 段声明）；含常规循环、ShootAndPark、ParkOnly、PushGroundBall / TakeGroundBall 等 | 点位与路线高度固定、追求可复现 |
| **OpModes/PathOnly/**（PathOnly） | 与对应比赛程序**同一套状态机与路径**，但跳过炮台/吸球动作、段末停顿，只跑底盘 | 路径调试、逐段核对控制点 |

两个额外的说明：

- **Action/Move|Score|Avoid**：三族的 Action 已按职责合并去重。内容完全相同的
  （`RoutineMoveAction`、`SweepMoveAction`、`SplineMoveAction`）只保留一份；
  保守版与全功能版**同名但实现不同**的 7 个类，保守版统一加 `Conservative` 前缀区分 ——
  `ConservativeGoToShootAreaAction`、`ConservativeGoToStopPose`、`ConservativeAutoAimAction`、
  `ConservativeAutoTurretAimShootWithChassisAction`、`ConservativeGoToNearestShootAreaAvoidHiveAction`、
  `ConservativeGoToNearestShootAreaViaHiveAction`、`ConservativeHiveRouteAction`。
- **Route**：`*.pp.json` 的几何数据与路径数据类；路径**不再手写采样点**，
  而是按 JSON line 顺序声明 `PathEngine.Seg`，由引擎 1:1 直译成 RR 原语
  （详见第 4 节与 [PedroPaths.md](PedroPaths.md)）。

---

## 3. OpMode 清单（共 117 个）

| 分组 `group` | 数量 | 目录 | 说明 |
|---|---|---|---|
| `Auto/FullFeatured` | 12 | `OpModes/FullFeatured` | 红蓝 × {基础、`ChassisAim`、`ChassisAimViaHive`、`Continuous`、`Cycle`、`ViaHive`} |
| `Auto/Conservative` | 22 | `OpModes/Conservative` | 红蓝 × 11 家族：`ShootAndPark`、`ShootAndParkMirrorY`、`-PushGroundBall`、`-TakeGroundBall`、`ParkOnlyMirrorY`、`TakeGroundball`、`TakeGroundballMirrorY`、`FullSpline`、`RoutineMirrorY`、`RoutineHiveAlign`、`RoutineMirrorYHiveAlign` |
| `Auto/Routine` | 5 | `OpModes/Routine` | `AutoRedRoutine`、`AutoRedRoutine-PushGroundBall`、`AutoBlueRoutine`、`AutoBlueRoutine-Path`、`AutoBlueRoutine-PushGroundBall` |
| `AutoPath/PathOnly` | 51 | `OpModes/PathOnly` | 三族的一一对应 PathOnly 镜像：27（Routine 族）+ 12（FullFeatured）+ 12（Conservative） |
| `Auto/Test` | 25 | `OpModes/Test` | `ActionTest` 11 + `PathTest` 6 + `AutoTest` 4 + `VisionTest` 4 |
| `Auto/Calibration` | 2 | `Calibration` | `Cal: Chassis SVA/PID` 底盘自动标定、`EatPointSpeedCalib` 取球速度标定 |

**PathOnly 的 51 个**：命名与对应比赛程序一一对应，只在末尾加 ` PathOnly`
（如 `AutoRedRoutineHiveAlign PathOnly`、`ConservativeAutoBlueCycle PathOnly`）；
DS 名逐字保留，便于与完整版在同一台机器上对照。

> 测试与标定的详细说明见 [OpModes/Test/测试说明-AutoTest.md](OpModes/Test/测试说明-AutoTest.md)、
> [OpModes/Test/测试说明-PathTest.md](OpModes/Test/测试说明-PathTest.md)、
> [标定操作指南](Calibration/标定操作指南.md)。

---

## 4. 路径系统（PathEngine）

| 组件 | 位置 | 职责 |
|---|---|---|
| `PathEngine` | `Route/` | 段声明 → `Action`；`route × headingMode` 1:1 直译 RR 原语；蓝方镜像；起点吸附 |
| `RoutinePathDataBase` | `Route/` | `pedro()`/`pedroAngle()`/`pedroPoint()` 换算、`mirror()`、`run()`、速度档、`smartPark()` |

### JSON line → Road Runner 原语（1:1）

| `route` | `headingMode` | Road Runner 调用 |
|---|---|---|
| `splineTo` | `tangent` | `splineTo(pos, tangent)` |
| `splineTo` | `spline` | `splineToSplineHeading(new Pose2d(pos, heading), tangent)` |
| `splineTo` | `linear` | `splineToLinearHeading(new Pose2d(pos, heading), tangent)` |
| `splineTo` | `constant` | `splineToConstantHeading(pos, tangent)` |
| `strafeTo` | `constant` | `strafeToConstantHeading(pos)` |
| `strafeTo` | `linear` | `strafeToLinearHeading(pos, heading)` |
| `strafeTo` | `spline` | `strafeToSplineHeading(pos, heading)` |
| `strafeTo` | `tangent` | `strafeToSplineHeading(pos, tangent)` |

- 段声明：`Seg.splineTo(...) / Seg.strafeTo(...)`，链式 `.waitAfter(sec)`（JSON `waitAfterMs`）、`.reversed()`
- 蓝方：`PathEngine.mirror(segs)` 中心对称 `(x,y)→(−x,−y)`、`heading / tangent → +180°`，红方只写一份
- 起点：视觉复位后与实际设计起点距离 < 1 in 则吸附回固定起点（`START_SNAP_TOLERANCE_IN`）
- 无隐式插点：不做贝塞尔复刻、不做 4 in 采样，也不额外下发 `setTangent`

> 与 Pedro 的差异、`.pp.json` 坐标换算、历史采样点基准表：
> 见 [PedroPaths.md](PedroPaths.md)。

---

## 5. 全局参数（FTC Dashboard，不读手柄）

自动阶段**全程不读手柄**：所有可调项都是 `@Config public static` 字段，在 FTC Dashboard 里热调，
遥测实时显示当前值。

| 字段 | 所在类 | 默认 | 作用 |
|---|---|---|---|
| `startShoot` / `startShots` | `AutoOpModeBase` | `true` / `4` | 开局是否先发预载、发几发 |
| `enableAllyZoneGuard` | `AutoOpModeBase` | `true` | 盟友活动区守卫总开关（PathOnly 恒关） |
| `enableHiveDownRoute` / `hiveTagTimeoutMs` | `AutoOpModeBase` | `false` / `7000` | HIVE 抬升侧超时后改走备用路线 |
| `secondCycleFirstArea` | `DynamicRouteOnlyBase` 等 | `false` | 第二次起改去第一发射区域 |
| `areaCycleMode` | 同上 | `0` | 按循环数轮换发射区域：`0=OFF / 1=EVEN / 2=ODD / 3=EVERY` |
| `blueTeam` / `optionIndex` / `goalDown` | `ActionTestBase` | `false` / `1` / `false` | Action 单测选队伍、序号、球门 |

> 旧的 [`utility/AutoStartOptions`](../utility/AutoStartOptions.java)（手柄 `X` / `Y` / `A` 切换）
> 已无任何自动程序引用，仅作历史留存，新代码不要再使用。

**发射区域选择优先级**：`areaCycleMode ≠ OFF` > `secondCycleFirstArea` > **默认第二发射区域**。

---

## 6. 统一行为约定

| 约定 | 说明 |
|---|---|
| **取球点按铲尖** | 仅「移动到取球点」类 Action 用 `chassisHalfLengthIn + shovelDownExtraIn` 反推中心位姿；其余动作仍按 `chassisHalfLengthIn` |
| **抬铲三时机** | 前往发射区域途中、到达发射位、两次循环结束（`PARKING`）；用 `Sweeper.raiseShovelIfNotUp()`，已抬起则不动 |
| **停靠炮台回正** | 停靠一旦调度（`parkScheduled`），主循环**每帧**调用 `turretBig/turretSmall.updateManualStartPose()`：yaw 朝车头、两炮压到最低仰角、飞轮停转。只发一帧无效——平转是位置闭环，随后 `turret.stop()` 会把功率归零 |
| **停靠触发阈值** | 通用 `PARK_TIME_THRESHOLD_MS = 4000`；PushGroundBall / TakeGroundBall 停靠段较长，用 `PARK_TIME_THRESHOLD_LONG_MS = 4500` |
| **自适应停靠** | `smartPark()`：距 JSON 末段设计起点 ≤ 6 in 走固定末段，否则改用 `GoToStopPose + outerLaneVia` 外车道绕 Hive，避免控制点把车带出场外 |
| **盟友活动区守卫** | 统一由 `AutoOpModeBase.enableAllyZoneGuard`（Dashboard）控制，`routeOnly()` 的 PathOnly 程序恒为关；`AutoParams.useAllyZones` 仍是禁区区域表总开关 |
| **定位** | 比赛程序：`RobotPosition` 单例（Pinpoint + Limelight + 自适应 EKF），`update()` 是唯一推进点，末尾统一 `DashboardFieldPublisher.publish()`；AutoTestBase 直接调 `drive.updatePoseEstimate()` 并每帧只发一个 TelemetryPacket |
| **轨迹阶段限制** | 自动初始化 `MecanumDrive.useAutoProfile()`（60 / -60 / 60）；TeleOp 初始化 `useTeleOpProfile()`（80 / -80 / 80）。只影响 Road Runner 轨迹 |
| **两轮循环** | 取球点 1 → 发射 → 取球点 2 → 发射 → 停靠；`round/cycleCount/cyclesDone` 计数 |

---

## 7. 文档索引

| 文档 | 内容 |
|---|---|
| [PedroPaths.md](PedroPaths.md) | 坐标换算、6 个固定位姿、历史采样点基准表、`route × headingMode → RR 调用` 映射表、与 Pedro 的具体差异 |
| [Action/Actions-FullFeatured.md](Action/Actions-FullFeatured.md) | Action 清单与参数、状态机、发射区域改道、组合 Action、抬铲 |
| [Action/Actions-Conservative.md](Action/Actions-Conservative.md) | 保守版实现与差异说明 |
| [Action/Actions-Routine.md](Action/Actions-Routine.md) | 固定路线 7/10 状态机、点位表、吸球流程 |
| [OpModes/Test/测试说明-AutoTest.md](OpModes/Test/测试说明-AutoTest.md) | 4 条测试路径、视觉校准规则、遥测判读、故障排查 |
| [OpModes/Test/测试说明-PathTest.md](OpModes/Test/测试说明-PathTest.md) | 16 个路径方法覆盖矩阵、起点任意实现、场地包络、Dashboard 双路可视化自检 |
| [Calibration/标定操作指南.md](Calibration/标定操作指南.md) | 底盘 SVA / PID 标定：前置条件、流程、参数回填 |
| [Action/Avoid/避障设计.md](Action/Avoid/避障设计.md) | **设计草案**：基于距离传感器的前向避障，当前尚未实现 |

---

## 8. 代码检查结论（最近一次）

| 检查项 | 结果 |
|---|---|
| `:TeamCode:compileDebugJavaWithJavac` | 通过 |
| OpMode 名称唯一性 | 117 个无重名 |
| 分组分布 | `Auto/FullFeatured` 12 / `Auto/Conservative` 22 / `Auto/Routine` 5 / `AutoPath/PathOnly` 51 / `Auto/Test` 25 / `Auto/Calibration` 2 |
| 路径渲染 | 所有路径共用同一份 `Seg` 数据与同一个 `build()` 入口；JSON line → RR 原语 1:1 直译 |
| 蓝方一致性 | 全部由 `PathEngine.mirror()` 生成，避免手抄误差 |

---

## 9. 维护约定

1. **改行为必须同步 md**：状态机、Action 构造、点位、开关含义变化时，更新对应
   `Actions.md`、[PedroPaths.md](PedroPaths.md) 与本文件第 2/4/6 节。
2. **新增路径**：优先在 `Route/.../*PathJsonData` 里声明 `Seg`，不要手写采样点；
   蓝方一律 `PathEngine.mirror(...)`，不要手抄坐标。
3. **新增 OpMode**：继承 `AutoOpModeBase`（PathOnly 用 `FixedRouteOnlyBase` / `DynamicRouteOnlyBase`），
   需要的可调项一律用基类的 `@Config public static` 字段，**不要读手柄**。
4. **新增点位**：一律写入 `HypParams`，不要在 OpMode 里写死坐标。
5. **新增 Action**：三族通用时放 `Action/Move`（或 `Score` / `Avoid`），实现不同才加 `Conservative` 前缀分开；
   并在对应 `Actions.md` 的清单表登记构造参数、目标位姿来源与遥测键。
6. **测试程序与比赛程序隔离**：`OpModes/Test` 下的测试程序只读场地、不写参数、不参与比赛，
   修改时勿引入对比赛族的依赖。
