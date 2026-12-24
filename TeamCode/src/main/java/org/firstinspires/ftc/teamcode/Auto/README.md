# Auto 目录总览

本目录包含 BIOBUZZ 的全部自动阶段代码：**三套战术程序族**、**路径版（AutoAllPath / AutoPath）**、
**底盘测试**、**底盘自动标定**，以及对应的说明文档。

> 所有点位（起始位姿、发射区域、取球点、停靠位）统一存放在
> [`Parameter/HypParams.java`](../Parameter/HypParams.java)，赛前标定一次即可。
> Pedro Pathing 导出的 `.pp.json` 与转换规则见 [PedroPaths.md](PedroPaths.md)。

---

## 1. 目录结构

```
Auto/
├── AutoAllPath/                 由 Pedro .pp.json 导出的固定路径数据与路径版程序
│   ├── AutoRoutine/
│   │   ├── PathBuild/           PathEngine：段声明 → Action（JSON line 1:1 直译 RR）
│   │   ├── Routine/
│   │   │   ├── RoutineBasicPath/ RoutinePathDataBase：Pedro→RR 换算、mirror、smartPark
│   │   │   ├── Routine/Routine/  AutoRoutine_PathJsonData（path1 / path3new）
│   │   │   └── PushGroundBall/   Routine_PushGroundBall_PathJsonData
│   │   ├── ShootAndPark/        MirrorY / PushGroundBall / TakeGroundBall 三组路径
│   │   └── ParkOnly/            仅停靠路径
│   ├── AutoConservative/        保守版路径数据
│   └── AutoFullFeatured/        全功能版路径数据
├── AutoPath/                    纯路径（PathOnly）程序组，用于路径调试
│   ├── AutoRoutine/             Routine 系列的 PathOnly 镜像组
│   ├── AutoConservative/        Conservative 系列的 PathOnly 镜像组
│   └── AutoFullFeatured/        FullFeatured 系列的 PathOnly 镜像组
├── AutoFullFeatured/            全功能版（12 个比赛 OpMode + 状态机 + Action）
│   ├── AutoOpModes/  AutoActions/  AutomaticCalibration/
├── AutoConservative/            保守版（12 个比赛 OpMode，单段直达）
├── AutoRoutine/                 固定点位 / 固定路线版（27 个 OpMode）
├── AutoActionGeneral/           两族共用的 6 个通用 Action（内容完全一致者合并至此）
├── AutoEditor/                  自动程序图形化编辑器（离线工具）
├── AutoTest/                    底盘测试（8 个 OpMode）
├── AutoPathTest/                路径类型测试（6 个 OpMode）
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
| **AutoPath/**（PathOnly） | 与对应比赛程序**同一套状态机与路径**，但跳过炮台/吸球动作、段末停顿，只跑底盘 | 路径调试、逐段核对控制点 |

两个额外的说明：

- **AutoActionGeneral**：`EatAction`、`ParkInZoneAction`、`GoToEatPointAction`、`GoToNearestEatPointAction`、
  `GoToUnvisitedEatPointAvoidHiveAction`、`GoToUnvisitedEatPointViaHiveAction` 六个 Action 在
  Conservative / FullFeatured 两族中内容完全相同，已合并到此包，两族统一 import；
  同名但实现不同的 Action（如 `AutoAimAction`、`HiveRouteAction`）**仍留在各自包内**。
- **AutoAllPath**：`*.pp.json` 的几何数据与路径数据类；路径**不再手写采样点**，
  而是按 JSON line 顺序声明 `PathEngine.Seg`，由引擎 1:1 直译成 RR 原语
  （详见第 4 节与 [PedroPaths.md](PedroPaths.md)）。

---

## 3. OpMode 清单（共 139 个）

| 分组 `group` | 数量 | 说明 |
|---|---|---|
| `Auto` | 12 | FullFeatured：`AutoRed/Blue`、`ViaHive`、`ChassisAim`、`ChassisAimViaHive`、`Cycle`、`Continuous`（红蓝各 6） |
| `Conservative` | 12 | Conservative，同名同结构（前缀 `ConservativeAuto`） |
| `AutoRoutine` | 27 | 见下表 |
| `AutoPath/AutoRoutine` | 27 | 上述 Routine 程序的一一对应 PathOnly 版 |
| `AutoPath/AutoFullFeatured` | 12 | FullFeatured 的 PathOnly 版 |
| `AutoPath/AutoConservative` | 12 | Conservative 的 PathOnly 版 |
| `ActionTest` | 22 | Action 单测（FullFeatured / Conservative 各 11） |
| `AutoTest` | 8 | 底盘测试：`Test:` / `TestVision:` × `Slalom / HighSpeed / HiveLoop / FigureEight` |
| `PathTest` | 6 | `PathTest: All / Line / Strafe / Spline / Turn / Combo` |
| `Calib` | 1 | `EatPointSpeedCalib` |

**AutoRoutine 的 27 个**按功能分成十一组（除最后一组外均为红蓝成对）：

| 组 | 数量 | OpMode 名称 |
|---|---|---|
| 路径版 Routine（path1 + path3new） | 4 | `AutoRedRoutine`、`AutoBlueRoutine-Path`、`AutoRedRoutine-PushGroundBall`、`AutoBlueRoutine-PushGroundBall` |
| HiveAlign Routine | 4 | `AutoRedRoutineHiveAlign` / `AutoBlueRoutineHiveAlign`、`AutoRedRoutineMirrorYHiveAlign` / `AutoBlueRoutineMirrorYHiveAlign` |
| MirrorY Routine | 2 | `AutoRedRoutineMirrorY`、`AutoBlueRoutineMirrorY` |
| ShootAndPark（单段停靠） | 2 | `AutoRedShootAndPark`、`AutoBlueShootAndPark` |
| ShootAndParkMirrorY | 2 | `AutoRedShootAndParkMirrorY`、`AutoBlueShootAndParkMirrorY` |
| ShootAndPark + 推地面球 | 2 | `AutoRedShootAndPark-PushGroundBall`、`AutoBlueShootAndPark-PushGroundBall` |
| ShootAndPark + 取地面球 | 2 | `AutoRedShootAndPark-TakeGroundBall`、`AutoBlueShootAndPark-TakeGroundBall` |
| ParkOnly | 2 | `AutoRedParkOnlyMirrorY`、`AutoBlueParkOnlyMirrorY` |
| TakeGroundball（HypParams 取球循环） | 4 | `AutoRedTakeGroundball` / `AutoBlueTakeGroundball`、`AutoRedTakeGroundballMirrorY` / `AutoBlueTakeGroundballMirrorY` |
| FullSpline（全样条对照） | 2 | `AutoRedFullSpline`、`AutoBlueFullSpline` |
| 旧 HypParams 固定点位版 | 1 | `AutoBlueRoutine`（红方对应名已被路径版占用） |

> AutoTest / AutoPathTest / Calib 的详细说明见 [AutoTest/测试说明.md](AutoTest/测试说明.md)、
> [AutoPathTest/测试说明.md](AutoPathTest/测试说明.md)、
> [标定操作指南](AutoFullFeatured/AutomaticCalibration/标定操作指南.md)。

---

## 4. 路径系统（PathEngine）

| 组件 | 位置 | 职责 |
|---|---|---|
| `PathEngine` | `AutoAllPath/AutoRoutine/PathBuild/` | 段声明 → `Action`；`route × headingMode` 1:1 直译 RR 原语；蓝方镜像；起点吸附 |
| `RoutinePathDataBase` | `AutoAllPath/AutoRoutine/Routine/RoutineBasicPath/` | `pedro()`/`pedroAngle()`/`pedroPoint()` 换算、`mirror()`、`run()`、速度档、`smartPark()` |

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

## 5. 全局开关（waitForStart 前）

由 [`utility/AutoStartOptions`](../utility/AutoStartOptions.java) 统一管理，
在 init 阶段按**按下沿**切换，遥测实时显示：

| 按键 | 开关 | 默认 | 作用 |
|---|---|---|---|
| `X` | `startShoot` | `true` | 自动一开始是否先发射预载 |
| `Y` | `SECOND_CYCLE_FIRST_AREA` | `false` | 第二次起改为去第一发射区域 |
| `A` | `AREA_CYCLE_MODE` | `0(OFF)` | 按循环数轮换发射区域：`0=OFF / 1=EVEN / 2=ODD / 3=EVERY` |

每个 OpMode 另有同名 `public static` 字段（`@Config`），可在 FtcDashboard 实时修改；
运行时取值为「OpMode 字段 **或** 全局按键」。

**发射区域选择优先级**：`AREA_CYCLE_MODE ≠ OFF` > `SECOND_CYCLE_FIRST_AREA` > **默认第二发射区域**。

---

## 6. 统一行为约定

| 约定 | 说明 |
|---|---|
| **取球点按铲尖** | 仅「移动到取球点」类 Action 用 `chassisHalfLengthIn + shovelDownExtraIn` 反推中心位姿；其余动作仍按 `chassisHalfLengthIn` |
| **抬铲三时机** | 前往发射区域途中、到达发射位、两次循环结束（`PARKING`）；用 `Sweeper.raiseShovelIfNotUp()`，已抬起则不动 |
| **停靠炮台回正** | 停靠一旦调度（`parkScheduled`），主循环**每帧**调用 `turret.updateStow()`：yaw 朝车头、两炮压到最低仰角、飞轮停转、扳机关闭。只发一帧无效——平转是位置闭环，随后 `turret.stop()` 会把功率归零 |
| **停靠触发阈值** | 通用 `PARK_TIME_THRESHOLD_MS = 3000`；PushGroundBall / TakeGroundBall 停靠段较长，用 `PARK_TIME_THRESHOLD_LONG_MS = 4000` |
| **自适应停靠** | `smartPark()`：距 JSON 末段设计起点 ≤ 6 in 走固定末段，否则改用 `GoToStopPose + outerLaneVia` 外车道绕 Hive，避免控制点把车带出场外 |
| **盟友活动区守卫** | `AutoParams.useAllyZoneGuardInAutoRoutine = false`：**全部 AutoRoutine / AutoPath 程序默认不启用**（代码保留，改回 `true` 即恢复）；AutoFullFeatured / AutoConservative 仍由 `useAllyZones` 控制 |
| **定位** | 比赛程序：`RobotPosition` 单例（Pinpoint + Limelight + 自适应 EKF），`update()` 是唯一推进点，末尾统一 `DashboardFieldPublisher.publish()`；AutoTestBase 直接调 `drive.updatePoseEstimate()` 并每帧只发一个 TelemetryPacket |
| **轨迹阶段限制** | 自动初始化 `MecanumDrive.useAutoProfile()`（60 / -60 / 60）；TeleOp 初始化 `useTeleOpProfile()`（80 / -80 / 80）。只影响 Road Runner 轨迹 |
| **两轮循环** | 取球点 1 → 发射 → 取球点 2 → 发射 → 停靠；`round/cycleCount/cyclesDone` 计数 |

---

## 7. 文档索引

| 文档 | 内容 |
|---|---|
| [PedroPaths.md](PedroPaths.md) | 坐标换算、6 个固定位姿、历史采样点基准表、`route × headingMode → RR 调用` 映射表、与 Pedro 的具体差异 |
| [AutoFullFeatured/AutoActions/Actions.md](AutoFullFeatured/AutoActions/Actions.md) | Action 清单与参数、状态机、发射区域改道、组合 Action、抬铲 |
| [AutoConservative/AutoActions/Actions.md](AutoConservative/AutoActions/Actions.md) | 保守版实现与差异说明 |
| [AutoRoutine/Actions.md](AutoRoutine/Actions.md) | 固定路线 7/10 状态机、点位表、吸球流程 |
| [AutoTest/测试说明.md](AutoTest/测试说明.md) | 4 条测试路径、视觉校准规则、遥测判读、故障排查 |
| [AutoPathTest/测试说明.md](AutoPathTest/测试说明.md) | 16 个路径方法覆盖矩阵、起点任意实现、场地包络、Dashboard 双路可视化自检 |
| [AutoFullFeatured/AutomaticCalibration/标定操作指南.md](AutoFullFeatured/AutomaticCalibration/标定操作指南.md) | 底盘 SVA / PID 标定：前置条件、流程、参数回填 |
| `AutoFullFeatured/AutoActions/避障.md`、`AutoConservative/AutoActions/避障.md` | **设计草案**：基于距离传感器的前向避障，当前尚未实现 |

---

## 8. 代码检查结论（最近一次）

| 检查项 | 结果 |
|---|---|
| `:TeamCode:compileDebugJavaWithJavac` | 通过 |
| OpMode 名称唯一性 | 139 个无重名 |
| 分组分布 | `Auto` 12 / `Conservative` 12 / `AutoRoutine` 27 / `AutoPath/*` 51 / `ActionTest` 22 / `AutoTest` 8 / `PathTest` 6 / `Calib` 1 |
| 路径渲染 | 所有路径共用同一份 `Seg` 数据与同一个 `build()` 入口；JSON line → RR 原语 1:1 直译 |
| 蓝方一致性 | 全部由 `PathEngine.mirror()` 生成，避免手抄误差 |

---

## 9. 维护约定

1. **改行为必须同步 md**：状态机、Action 构造、点位、开关含义变化时，更新对应
   `Actions.md`、[PedroPaths.md](PedroPaths.md) 与本文件第 2/4/6 节。
2. **新增路径**：优先在 `AutoAllPath/.../*PathJsonData` 里声明 `Seg`，不要手写采样点；
   蓝方一律 `PathEngine.mirror(...)`，不要手抄坐标。
3. **新增 OpMode**：必须同时提供 `SECOND_CYCLE_FIRST_AREA`、`AREA_CYCLE_MODE`、
   `START_SHOTS` 三个 `public static` 字段，并加入 init 遥测。
4. **新增点位**：一律写入 `HypParams`，不要在 OpMode 里写死坐标。
5. **新增 Action**：两族实现一致时放 `AutoActionGeneral/AutoActions`，实现不同才留在各自包；
   并在对应 `Actions.md` 的清单表登记构造参数、目标位姿来源与遥测键。
6. **测试程序与比赛程序隔离**：`AutoTest` 与 `AutoPathTest` 只读场地、不写参数、不参与比赛，
   修改时勿引入对比赛族的依赖。
