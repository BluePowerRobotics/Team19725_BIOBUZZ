# 自动阶段编辑器（Auto Editor）设计草案

> 分支：`auto-editor`（从 `origin/yycsb` 切出，基点 `54bcd34 小球标定`）
> 目录：`auto-editor/`（本目录只放设计文档与前端工程，**机器人端代码仍进 `TeamCode/`**）
> 状态：设计草案 v0.1 · 待主设计拍板

---

## 0. 结论先行

**可以做，而且 Biobuzz 现在的代码结构比大多数 FTC 队更适合作这件事。** 三个关键前提已经天然具备：

1. **`Action` 接口本身就是可序列化的最小执行单元**（`boolean run(TelemetryPacket)`），`utility/ActionRunner` 已经是一个串行队列执行器 —— "把程序拆成一串 action" 这件事在代码里已经完成了 80%。
2. **已经存在完整的运行时可观测通道**：`ActionRunner.drawMotionPath()` 每帧把位姿历史 + 机器人轮廓画进 `TelemetryPacket.fieldOverlay()`，`DashboardFieldPublisher` 已经在发 `pose_x/pose_y/heading/vx/vy/omega` 八个键。状态展示器基本是"抄 Field + 换数据源"。
3. **已经存在跨 OpMode 落盘能力**：`RobotStateStore` 用 `AppUtil.getInstance().getSettingsFile(...)` + `stream.getFD().sync()`。这就是"编辑器生成的程序 → 机器人立即执行"的传输带，不需要 SD 卡权限、不需要重装 APK。

**难度分布是极不均匀的**：五个子系统里两个是低难度（状态展示器、标定器的记录部分），两个是中高难度（生成器的多泳道时间轴 UI、函数接口层的元数据 schema），一个是高难度且必须改设计（**位姿标定的"真值"问题** —— 见 §5 Q6）。

**必须先纠正一个前提**：你说的"端口与 dashboard 相同都是 8080"实际上把三个东西混在一起了，见 §1。这不是坏消息 —— 它反而让"不隶属 dashboard"的实现更干净。

---

## 1. 平台事实核查（先对齐事实，再谈设计）

| 端口 | 归属 | 协议 | 说明 |
|---|---|---|---|
| **8080** | RobotController 的 Program & Manage 网页服务器 | HTTP | `CoreRobotWebServer`：`DEFAULT_PORT = 8080`。FtcDashboard 通过 `@WebHandlerRegistrar` 往这里**挂静态资产**（`/dash`、`/dash/`、`/images/...`）并注入一个状态 TextView |
| **8081** | 同一个服务器的 SDK 原生 WebSocket | WS | `CoreRobotWebServer` 原文注释：`// The websocket port is the HTTP port + 1.` 有 `WebSocketManager`，支持注册自定义 namespace |
| **8000** | **FtcDashboard 自建的 NanoWSD 服务** | HTTP + WS 同端口 | `FtcDashboard.java`：`private NanoWSD server = new NanoWSD(8000)`，`server.start()` 在构造函数里。**和 8080 完全无关** |

由此得到三条可选通道方案（§5 Q1 需要你拍板）：

- **方案 A（推荐）：静态资产挂 8080 + 数据走 8081 原生 WS。**
  `@WebHandlerRegistrar void attach(Context, WebHandlerManager)` 里同时拿到两块：`manager.register("/auto", ...)` 挂页面（与 `/dash` 并列、互不干扰，后注册覆盖先注册），`manager.getWebServer().getWebSocketManager().registerNamespaceHandler(new AutoEditorNamespaceHandler("auto-editor"))` 开数据通道。**不监听任何新端口，不依赖 dashboard 是否在场。**
- **方案 B：照抄 dashboard，自建 `new NanoWSD(8010)`。** `NanoWSD` 与 `nanohttpd-websocket:2.3.1` 已经通过 `dashboard:0.5.1` 的传递依赖躺在 APK classpath 上，**不需要新增 Gradle 依赖**。好处是协议可完全自定；坏处是多一个监听端口 + 多一套握手/重连逻辑。
- **方案 C：复用 dashboard 的 8000 与 `DashboardCore` 协议。** 前端拿到 `custom`/`field` 数据最省事，但**违反你"不隶属 dashboard、重新开发"的要求**，且被 `DashboardCore.TelemetryUpdateRunnable` 的"只保留最新非空 fieldOverlay"怪癖强约束。仅作为状态展示器的**只读旁路**保留（看 dashboard 已经发的 field 数据，零成本）。

> ⚠️ 无论哪个方案，**改前端都必须重打 APK**（`TeamCode/src/main/assets/auto/` 打进 assets）。这与现在 dashboard-client 的处境一样。

---

## 2. 总体架构

```
┌──────────────── PC 浏览器 ────────────────┐
│  Auto Editor 前端（React + Vite）         │
│  ┌────────┬────────┬────────┬────────┐   │
│  │时间轴  │状态机  │状态展示│标定器  │   │
│  │编辑器  │/Gate   │器(Field)│       │   │
│  └────────┴────────┴────────┴────────┘   │
│         ↕ JSON (AutoProgram IR)           │
└───────────────┬──────────────────────────┘
                │ 8081 WS namespace "auto-editor"（或 8000/8010）
┌───────────────▼──────────────────────────┐
│ 机器人端 AutoEditorServer（新增，TeamCode）│
│  ├ ProgramStore  ←→ settings/auto_program.json
│  ├ ActionRegistry（ActionSpec 表）         │
│  ├ StateBridge    ← 订阅 AutoTelemetry     │
│  └ CalibRecorder  ← 标定数据流             │
└───────────────┬──────────────────────────┘
                │ 直接调用现有 Java 对象
┌───────────────▼──────────────────────────┐
│ 现有：ActionRunner / RobotPosition /       │
│       Chassis / Sweeper / Turret /         │
│       MecanumDrive(actionBuilder) /        │
│       HypParams / AutoParams.AllyZone      │
└──────────────────────────────────────────┘
```

**核心思想：编辑器不生成 Java 代码，生成一份 JSON 中间表示（AutoProgram IR）；机器人端有一个通用解释执行器 `AutoProgramOpMode`，把 IR 翻译成 `Action` 序列塞进 `ActionRunner`。** 详见 §3.2。这是"立即执行"唯一现实的路径。

---

## 3. 五大子系统

### 3.1 函数接口层 —— Action Registry

**目标**：让"队伍代码里已注册的函数"能被前端发现、拖拽、配参数、并且机器人端能把参数还原成真实对象。

**做法**：一个集中注册表 + 一份机器可读的 `ActionSpec`。

```java
public final class AutoActionRegistry {
    public static void registerAll() {
        register(new ActionSpec(
            "drive.gotoPose",                 // 全局唯一 id（前端用它）
            "移动到指定位姿",                   // 显示名
            Category.MOTION,
            DurationModel.estimated(TrajectoryCost::estimate), // 时长模型
            List.of(
                Param.pose("target", "目标位姿", new Pose2d(0,0,0)),
                Param.bool("throughHive", "经 Hive 车道", false)
            ),
            params -> new RoutineMoveAction(
                AutoContext.teamColor(), params.pose("target"), AutoContext.sweeper())
        ));
        ...
    }
}
```

关键设计点：

- **`ActionSpec.factory` 是 `Function<ParsedParams, Action>`**，不是反射的 `Constructor.invoke`。理由：现有 Action 的构造依赖 `RobotPosition.getInstance()` / `Sweeper` / `Turret` 这些运行时单例（见 `RoutineMoveAction` 构造：它直接抓 `RobotPosition.getInstance()` 取起点位姿），反射无法表达这种依赖。`AutoContext` 提供这批单例。
- **不要用 `@Config` 做参数 schema。** `@Config` 是给 dashboard 的全局静态量用的，无法表达"每个 action 实例一份参数"。
- **不要用 DexFile 扫描自动发现 action。** 需要描述的信息（默认值、取值范围、单位、关联表达式、时长模型、前置条件）远超反射能给出的，而且 Android 上 DexFile 扫描脆弱。**手写注册表 + 一份 `Actions.md` 同步校验**成本最低。真正需要防漏的地方用编译期检查：`AutoActionRegistryTest`（JUnit 已有 mockito/junit 依赖）断言"`AutoActions` 目录下每个 implements Action 的类都在注册表里有条目"。
- 现有 20 个 `AutoActions` + 2 个 `AutoRoutine` action 就是首批注册对象。**这一步的产物同时是"函数接口"和"程序生成器的调色板"** —— 两件事一次做完。
- 参数支持四种类型：`number / bool / pose / enum / expression`。"参数相关联"用 **expression** 实现（§5 Q4）。

### 3.2 自动程序中间表示（AutoProgram IR）

```jsonc
{
  "version": 1,
  "name": "RedCycle2",
  "teamColor": "RED",
  "lanes": {
    "path":    [ /* 赛道：是否/如何绕 Hive —— 影响生成器算轨迹，不独立执行 */ ],
    "robot":   [ /* 机器人真实动作泳道（唯一可执行泳道） */ ],
    "ally":    [ /* 队友泳道：只读推定，来自 AutoParams.AllyZone */ ]
  },
  "nodes": [
    { "id": "n1", "lane": "robot", "action": "shoot.autoAim",
      "t": { "start": 0, "dur": 2500 }, "params": { "shots": 4 },
      "out": [ { "to": "n2", "kind": "onDone" } ] },
    { "id": "n2", "lane": "robot", "action": "drive.gotoEatPoint",
      "t": { "start": 2500, "dur": 3200 }, "params": { "avoidHive": true },
      "out": [ { "to": "n3", "kind": "onDone" },
               { "to": "n3", "kind": "timeout", "ms": 5000 } ] }
  ],
  "globals": { "START_SHOTS": 4, "AREA_CYCLE_MODE": 0, "SECOND_CYCLE_FIRST_AREA": false }
}
```

**为什么是 JSON 而不是 Java 源码**：

| 维度 | JSON IR | 生成 Java 源码 |
|---|---|---|
| 立即执行 | ✅ 落盘 + 通用 OpMode 读取，无需编译 | ❌ 必须 Gradle 重建 + 重装 APK |
| 与 git 协作 | ✅ 一行一节点，diff 可读 | ⚠️ 生成物易冲突 |
| 表达力上限 | ⚠️ 受 Registry 已注册 action 限制 | ✅ 任意代码 |
| 与现有程序共存 | ✅ 现有 `AutoRed` 等原样保留 | ⚠️ 会抢 OpMode 命名空间 |
| 调试 | ✅ 可手改 JSON 复现 | ⚠️ 改一次编译一轮 |

**双出口**：IR 是运行时真相源；同时提供 `export → Java` 的**代码打印器**（把 IR 打印成一个继承 `AutoRed` 骨架的 .java 文件，供"固化"用）。这样既满足"立即执行"，也满足你说的"导出顺序 / 直接转化为可执行程序"。

**传输与落盘**：编辑器保存 → WS 送到机器人 → `RobotStateStore` 同款 `getSettingsFile("auto_program.json")` 写入 + `sync()` → `AutoProgramOpMode.init()` 读取。**跨 OpMode 持久、跨重启持久、无需权限。** 多程序用 `auto_programs/` 目录下一文件一份。

### 3.3 自动程序生成器（时间轴 + 状态机 + 多泳道）

你提了四个能力，逐个说清 "能不能" 和 "怎么统一"：

**(a) 30s 时间轴 + 拖入 action + 前摇后摇**

可行。轴宽 = `HypParams.AUTONOMOUS_DURATION_MS = 30000`，已是现成常量。每个 `ActionSpec` 的 `DurationModel` 决定它在轴上怎么画：

- `FIXED(ms)` —— 如 `EatAction`（默认 2500ms）。画实心块。
- `ESTIMATED(fn)` —— 轨迹类。**必须离线预算**：给定起点位姿 + 目标位姿，用 `MecanumDrive.actionBuilder` 构造一次轨迹取 `duration()`（纯数学，不动硬件）。画实心块 + "预算"角标。
- `UNKNOWN` —— 条件驱动（`AutoAimAction` 实际耗时取决于瞄准）。画**斜纹开区间块**，右边界虚线。

**"前摇后摇"**这个概念在你的代码里其实已经存在，只是没有统一名字：
- **前摇** = 构造期固化 + 不可抢占段（轨迹类 Action 一 `build()` 就定了时刻表，中途改目标就物理停车）
- **后摇** = `beginEndVel = 0` 强制末端速度为零（`Actions.md` 明确写了"任何组合器都无法消除两条独立轨迹间的物理停车"）

所以设计上不要另造一个 "lead/lag" 字段，而是让 `ActionSpec` 显式声明：
```java
Param.number("leadMs",   "提前量（前摇）", 0)
Param.number("settleMs", "停稳时间（后摇）", 0)
```
这两个量进入 `DurationModel` 计算，也就自动在时间轴上占据实体宽度。**这是把已有物理约束变成 UI 可见信息，而不是给生成器加新语义。**

**(b) 参数修改 + 参数相关联**

可行。参数编辑面板由 `ActionSpec.params` 驱动渲染。关联用轻量表达式：
```
"params": { "target": "@prev.pose.end", "shots": "min(4, 6 - cycle)" }
```
求值器只支持：字面量、`@prev.*` 引用（上一节输出）、四则运算、少数函数（`min/max/abs/clamp`）。**不做通用依赖求解器** —— 那是无底洞。表达式在保存时求值、在预览时高亮失败项。

**(c) 状态机**

这里是最需要设计统一的地方。**不要做两套机制（时间轴 + 状态机），做成一套：**

> **时间轴 = 状态机的默认边（`onDone`）与超时边的可视化。**

- 每个节点自动拥有一条 `onDone → 下一个节点` 的边。
- 在节点上手动画一条 `timeout` 边（含毫秒值）或 `gate` 边（条件表达式，如 `shotsFired >= 4`、`remainingMs <= 3000`、`inForbidden`、`ballCount >= 3`）。
- 渲染时：默认边画在轴上（顺滑），`timeout`/`gate` 边画成跨节点的弧线。
- 执行语义 = **OR 语义**（任一入边成立即跳转），与 `AutoRed.java` 现有的 `if (!actionRunner.isBusy() && !zoneEscapeActive) { switch (currentState) ... }` 完全同构 —— 现有状态机天然就是"节点完成后选下一状态"，只是选择逻辑写死在 `switch` 里。

现有 `AutoRed` 的 8 个状态 `START_SHOOT / TO_EAT_POINT / EATING / TO_SHOOT_AREA / AIM_SHOOT / CYCLE_END / PARKING / STOP` + `CYCLES` 循环 + `ParkInZoneAction` 的"剩余时间阈值"触发，**可以 1:1 表达成这套图结构**。这既是验证 IR 表达力的最好用例，也是 P1 里程碑的验收标准（§PLAN P1）。

`gate` 可用的信号白名单直接复用 `AutoRed.telemetry()` 里已经在发的键：`State / Shots fired / Cycles done / Remaining(ms) / Active Zones / In Forbidden / In Forbidden Half / x / y / heading(deg)`，再加上 `RobotPosition` 的 `getBallCount()`。**不复用就新造，是重复劳动。**

**(d) 多轴 / 多泳道**

你描述的是"两条轴"，但列了三条泳道。我理解为 **一条时间基准 + 三条泳道**：

| 泳道 | 内容 | 可编辑 | 参与执行 |
|---|---|---|---|
| `path` | 路径意图（去哪个点、经不经 Hive、绕内/外车道） | ✅ | ❌ 作为参数喂给 `robot` 泳道的轨迹 action |
| `robot` | 真实 action 序列 | ✅ | ✅ **唯一可执行** |
| `ally` | 队友行动 | ⚠️ 编辑时间窗与区域 | ❌ 只读推定，防撞用 |

**队友泳道的数据模型不需要新造 —— `AutoParams.AllyZone` 已经是它了**：5 个 `AllyZone(name, startMs, endMs, area)`，时间基准明确写着"相对自动阶段 START 的毫秒数，与 OpMode 的 `ElapsedTime matchTime` 同一基准"，总时长 `AUTONOMOUS_DURATION_MS`，且蓝队由红队 `(0,0,π)` 中心对称镜像生成。编辑器把 `ALLY_ZONE_1..5` 渲染成 ally 泳道的色块，允许改时间窗和矩形，**自动同步给 `AutoParams.isForbidden / firstConflictingZone` 的防撞逻辑** —— 也就是说"编辑队友行动"和"防撞"是同一个数据，改一处两处都受益。

**但必须澄清（重要，见 §5 Q7）**：机器人在场上**拿不到队友的真实位姿**（没有跨队通信）。所以展示器里的"队友当前位姿"只能是 **"如果队友按其计划行动，则此刻位姿应为 X"的推定值**，来源于 ally 泳道的时间窗 + 区域中心/入口点插值。这足以做"防撞预警"，但**不是真实测量**。你的表述"可以计算两个机器人的位姿"需要按这个口径重新定义，否则会做出一个看起来能防撞、实际不能的功能。

### 3.4 自动程序状态展示器

四件事，难度依次递增：

1. **实时状态机状态** —— 低。订阅现有遥测键，画出"当前节点高亮 + 已走节点灰化 + 剩余预算时间"。
2. **Field 复刻** —— 低（真正的抄作业）。`dashboard-client/src/components/views/FieldView/FieldView.jsx` 的核心只有：
   ```js
   this.overlay = this.props.telemetry.reduce((acc, { field, fieldOverlay }) =>
     fieldOverlay.ops.length === 0 ? acc : plan(acc, { ops: [...field.ops, ...fieldOverlay.ops] }), ...)
   ```
   `Field.js` 负责 144×144 英寸、原点居中、x右y上、渲染时旋转 90°。**这块直接拷 `Field.js` + `AutoFitCanvas` 就能用**，因为机器人端 `ActionRunner` / `DashboardFieldPublisher` 已经在往 `fieldOverlay` 里塞 `drawPoseHistory` + `Drawing.drawRobot` 了。
   ⚠️ 注意 `DashboardCore` 的怪癖：一批 packet 只保留**最新一个非空 fieldOverlay**，之前所有 packet 的 field 会被 clear。如果新通道不走 dashboard，就不受此限，可以自己决定帧合并策略。
3. **位姿历史 / 走过的路径** —— 低。`MecanumDrive.drawPoseHistory(c)`（内部 `LinkedList<Pose2d> poseHistory`，上限 `POSE_HISTORY_MAX`）+ `DashboardFieldPublisher.trail`（`TRAIL_MAX_FRAMES = 150` ≈ 3s @50Hz，`MIN_SEG_INCH = 0.2` 抽稀）。**两者已在工作，展示器只需要把 canvas ops 渲染出来。** 若要"整场轨迹"而非 3s 尾巴，需要新增一个 `AutoPathRecorder`（见 P5）。
4. **拖动时间轴反推当前位姿** —— **中高难度，且这是整个方案里最容易被低估的一块。**
   拖动时间轴要"算出那一刻机器人在哪"，前提是**知道那段轨迹**。而现有轨迹是 `Action` 在运行时才 `build()` 的（`RoutineMoveAction` 构造时才 `drive.actionBuilder(start)`），并且 `DeferredAction` 的存在就是为了"执行时才构造"。所以：
   - **唯一可行路线**：录制。每次实际跑完自动，把 50Hz 采样（`matchMs, x, y, heading, stateId`）存成一条 `trace`，编辑器把这个 trace **绑定到程序版本**，之后拖动时间轴就是查这条 trace（线性插值）。
   - **不能**做"纯粹由 IR 数学推演位姿"—— 因为起点位姿依赖实车、轨迹速度变化受电池/打滑影响。做出来的会是个漂亮但假的动画。
   - 因此：**"拖动时间轴"是"回放已录制 trace"的功能，不是"仿真"的功能。** 这个定位差别决定了工作量是 1 天还是 3 周。
   - 附带好处：trace 是 regress 测试素材（改了 action 后对比新旧 trace 是否漂移）。

### 3.5 位姿标定器

**"整体程序可视为一个很长的 teleop" —— 这个类比很准，可以直接落地**：写一个 `AutoCalibOpMode`，主循环就是
```
RobotPosition.getInstance().update();      // 定位器推进
chassis.update(Kx, Ky, Komega);            // 摇杆驱动（update 已有此重载）
recorder.sample(pose, matchTime);          // 50Hz 采样
```
摇杆部分零成本：`Chassis.update(double Kx, double Ky, double Komega)` 是现成重载。

**打点记录**：`PoseRecorder` 按 50Hz 采样 → 用 RDP（Ramer–Douglas–Peucker，阈值 0.5~1 in）抽稀 → 导出为 `Pose2d` 序列，直接喂给生成器成为 `drive.gotoPose` 链或一条自定轨迹。

**但"手动推机器人"这件事必须说清楚（§5 Q6）**：FTC 的定位是**纯里程计**（Pinpoint / OTOS / 三轮 + EKF 融合 AprilTag），**场上没有外部真值**。手动推机器人的后果是：
- 底盘电机断电时里程计仍在采样（编码器随轮转），**短距离慢推基本准确，快推/打滑会漂**；
- 你无法知道"漂了多少"，因为没有参考。

所以标定器的正确定位不是"校准绝对位姿"，而是**"录相对轨迹"**：以 `ResetPoseTo()` 设一个基准点开始，记录相对位移。真值只能靠**场地几何约束**来反证（比如推到已知的场地边线/贴墙，检查读数是否在 72in 附近）。

要真的做绝对标定，只有一条路：**用 AprilTag/视觉在固定点做锚定**（`VisionLocalizer` / `FusionLocalizer` 已在代码里）。所以标定器应该提供"锚点打点"模式：推到某个已知场地标记 → 按手柄某键 → 用当前视觉测量值覆盖里程计值。**这是有真值的唯一方式。**

### 3.6 现有自动程序适配 + ftcformat 扩展

**适配策略：零侵入 + 统一发布器。**

现有 12 个 AutoFullFeatured OpMode + 7 个 AutoRoutine + 8 个 AutoTest 不动逻辑，只统一遥测：

新增 `utility/AutoTelemetryPublisher`，规定一套**标准键**，所有自动 OpMode 在 `telemetry()` 里调用它一次：

| 键 | 类型 | 含义 |
|---|---|---|
| `auto.state` | String | 当前状态名（如 `TO_EAT_POINT`） |
| `auto.node.id` | String | 当前 IR 节点 id（手写程序可填状态名） |
| `auto.elapsed(ms)` | long | `matchTime.milliseconds()` |
| `auto.remaining(ms)` | long | `AUTONOMOUS_DURATION_MS - elapsed` |
| `auto.shots` | String | `fired/target` |
| `auto.cycles` | int | 完成循环数 |
| `auto.gate` | String | 当前等待的条件表达式及其真假 |
| `auto.inForbidden` | bool | 是否在盟友活动区（`AutoParams.firstConflictingZone`） |
| `auto.zones` | String | `AutoParams.activeZoneNames(...)` |
| `auto.queue` | String | `ActionRunner` 待执行队列的 id 序列 |

**ftcformat 新增章节**：`## 自动阶段遥测与状态机显示规范`（建议放在现有 `### 9 飞轮遥测规范` 之后，编号顺延为 `### 10`）。内容对齐现有第 9 节风格：
- 10.1 键表（上表）+ 命名规则（`auto.` 前缀、驼峰/短横线约定、必须随帧成对出现的量）
- 10.2 状态机显示约定：`auto.state` 必须是**有限状态机枚举名**；新增状态必须登记到 `Auto/README.md` 的状态表；`auto.node.id` 与 IR 节点 id 一致
- 10.3 Field overlay 绘制约定：每帧只发**一个** `TelemetryPacket`（现有 `AutoTest` 已遵守，理由写在 `AutoTestBase`：双重 send 会造成 Field 叠加冲突）；轨迹用 `drawPoseHistory`，机器人用 `Drawing.drawRobot`，描边色统一 `#3F51B5`
- 10.4 禁止项：不得在自动阶段发高频图像、不得用重复 caption（现有规范已有"caption 必须以设备名开头"的先例，这里同理）

这套规范的最大价值：**状态展示器只需要认这 10 个键，不需要认任何一个具体 OpMode。** 新增自动程序自动被展示器支持。

---

## 4. 可行性矩阵

| 设想 | 可行性 | 难度 | 主要风险 |
|---|---|---|---|
| 独立于 dashboard 的远程调参界面 | ✅ | **中** | 静态资产要打进 APK，改前端必重打包（与现 dashboard 同病） |
| 端口与 dashboard 相同 | ⚠️ 需改口径 | 低 | 见 §1：8080 是 SDK 网页服务器，8000 才是 dashboard；需你选通道方案 |
| 函数接口（可直接生成调用） | ✅ | **中高** | Action 构造依赖运行时单例，反射行不通，必须手写 factory 注册表 |
| 自动程序生成器：时间轴拖拽 | ✅ | **中高** | UI 交互工作量远大于机器人端 |
| └ action 时间计算（前摇后摇） | ✅ | 中 | 轨迹类需离线预算；条件驱动只能给开区间 |
| └ 参数修改 + 参数关联 | ✅ | 中 | 表达式求值器要限死文法，否则变成半个编译器 |
| └ 状态机（条件推进） | ✅ | 中 | 必须与时间轴统一成一套 OR 边语义，否则两套模型打架 |
| └ 多轴/多泳道（路径/行动/队友） | ✅ | **高** | `ally` 泳道数据源是推定值，不是测量值 |
| 状态展示器：实时状态 | ✅ | 低 | 依赖 §3.6 的标准键先落地 |
| └ Field 实时路径 + 位姿 | ✅ | 低 | 直接抄 `FieldView.jsx` + `Field.js` |
| └ 拖动时间轴算位姿 | ⚠️ **需改定义** | 中 | 只能"回放已录制 trace"，不能"仿真推演" |
| └ 两机器人位姿防撞 | ⚠️ **需改定义** | 中 | 本方实时、队友推定；建议直接复用 `AutoParams.isForbidden` |
| 位姿标定器：摇杆 / 手动推 | ✅ | 低 | `Chassis.update(Kx,Ky,Komega)` 是现成重载 |
| └ 实时位姿 + 打点记录 | ✅ | 低 | 50Hz 采样 + RDP 抽稀 |
| └ 记录反馈至生成器 | ✅ | 低 | 转 `Pose2d` 链即可 |
| `ftcformat` 增加自动遥测规范 | ✅ | 低 | 纯文档 + 统一发布器 |
| 现有自动程序适配 | ✅ | 低 | 零侵入，只加发布器调用 |

**总工作量粗估**：机器人端 ~2~3 周（含注册表、IR、解释执行器、标定 OpMode、遥测发布器）；前端 ~3~4 周（时间轴编辑器是最重的一块）；联调 + 文档 ~1 周。**一个人做，需要把它当"赛季级项目"而不是"周任务"**。若只能投入零碎时间，建议按 P1（能立即执行）→ P5（展示器）→ P2/P3（编辑器 UI）的顺序挤，见 PLAN。

---

## 5. 需要你拍板的框架性问题（含我的倾向）

**Q1 通道方案。** A（8080 静态 + 8081 原生 WS）/ B（自建 NanoWSD 8010）/ C（复用 dashboard 8000）。
→ 我倾向 **A**。理由：唯一不需要新端口、不依赖 dashboard、且 SDK 提供了完整 namespace 机制的方案。代价是要学一套 `FtcWebSocketMessage`（payload 线上自动 Base64）协议。**若你想最快出原型，用 B**（照抄 dashboard 的 NanoWSD 写法，代码量最小）。
审批：A

**Q2 IR 的真相源是 JSON 还是 Java？** → 我倾向 **JSON 为运行时真相源 + Java 打印器为固化出口**。理由见 §3.2 表。若你更看重"生成的程序要能进 git review"，可以把 JSON 也纳入版本管理（一行一节点，diff 友好）。
审批：JSON

**Q3 "立即执行"的边界。** 是"改参数不用重编译"就够，还是"新增 action 也不用重编译"？
→ 前者 JSON IR 就够；后者做不到（新 action 必须重编译）。**建议明确划在"复用已注册 action 改结构/参数"这条线上**，这正是你 §3.1 说的"队伍代码中已经注册使用方法的函数接口"。
审批：前者即可

**Q4 参数关联的表达力上限。** 表达式（`A = B*2`）vs 约束求解（"A 与 B 之和不超过 X"）。
→ 我倾向 **只用表达式**。约束求解会让 UI 从"输入框"变成"求解器面板"，收益远小于成本。
审批：表达式，只做状态判断

**Q5 时间轴的"秒"是名义还是真实？** 30s 轴上的刻度是"计划时长"还是"实测时长"？
→ 建议**双模式**：编辑态显示名义时长（虚线标不确定区），回放态显示实测 trace。轴上永远标出 `AUTONOMOUS_DURATION_MS - sum(nominal)` 的余量，"超时预警"比"精确仿真"重要得多。
审批：建议

**Q6 标定器要不要做"绝对真值"？**
→ 我倾向 **不做**，只做相对轨迹录制 + AprilTag 锚点打点。理由是纯里程计没有真值来源，硬做会得到一个看起来专业但不可信的功能。
审批：直接使用读取的数据

**Q7 队友位姿的口径。** 接受"推定值"还是要求"真实值"？
→ 真实值**物理上不可能**（无跨队通信）。建议明确接受推定值，并且把 UI 上标成"队友（推定）"。**这一条如果没对齐，后面会返工。**
审批：直接使用推定值

**Q8 编辑器与现有 12+7+8 个 OpMode 的关系。** 是替换它们，还是并行？
→ 建议 **并行共存**：`AutoProgramOpMode` 是第 20 个 OpMode，读 IR；现有 OpMode 全部保留原样作为"手写参照实现"。**理由：现有程序是验证 IR 表达力的金标准**，一旦 IR 能复现 `AutoRed` 的行为，就说明设计对了。
审批：并行

---

## 6. 风险登记册

| # | 风险 | 影响 | 缓解 |
|---|---|---|---|
| R1 | SDK 原生 WebSocket（8081）是否默认对第三方 namespace 开放，未经实机验证 | 若不可用，方案 A 崩塌 | **P0 第一件事就验证**：注册一个 echo namespace，用浏览器直连测试。失败则退方案 B |
| R2 | `WebSocketNamespaceHandler.onSubscribe/onMessage` **可能从任意线程调用** | 数据竞争、`ActionRunner` 被并发改 | 所有机器人端状态操作统一 post 到主循环线程（用一个 `ConcurrentLinkedQueue` 在 OpMode 循环里消费） |
| R3 | 每份 `build()` 轨迹必然 `beginEndVel = 0` | 时间轴上串接两个移动 action 必然有物理停车，实测时长超预算 | 生成器对相邻移动 action 做**合并提示**（同一 `actionBuilder` 链的中间点不构成独立节点）；预算时长按"合并后"计算 |
| R4 | 改前端必须重打 APK | 迭代慢 | 开发期用 `vite dev` 直连机器人 WS（现有 `VITE_REACT_APP_HOST` / `VITE_REACT_APP_PORT` 机制已有先例）；交付期再打包 |
| R5 | 静态资产缓存 | 页面看到旧 bundle | 复用 `DashboardCacheHeaders` 的现成范式（index.html `no-store`、带 8 位 hex hash 的资产 `immutable`），并注意**不要往空位注册** |
| R6 | 30s 预算时长不准 | 拖出来的程序实际跑不完 | 状态机必须有 `remaining <= PARK_TIME_THRESHOLD_MS` 的兜底 gate（现有 `AutoRed` 已有此逻辑，直接继承） |
| R7 | `ActionRunner.add()` 对同一实例重复入队会跳过 | 循环复用的节点失效 | IR 执行器每次投递都新建 action 实例（对应 `Actions.md`「构造时刻固化」约定）；`DeferredAction` 包装移动段其实更安全 |

---

## 7. 目录与命名

```
Biobuzz/
├── auto-editor/                     ← 本次新增（本目录）
│   ├── README.md                    设计草案（本文件）
│   ├── PLAN.md                      初步实践计划
│   ├── web/                         独立前端工程（React + Vite，复用 dashboard-client 的 Field/Canvas）
│   └── docs/                        接口 schema、IR schema、ftcformat 增补草案
└── TeamCode/src/main/
    ├── java/.../teamcode/
    │   ├── Auto/AutoEditor/          ← 新增：IR 模型、解释执行器
    │   │   ├── AutoProgram.java          IR 数据类（Gson 可序列化）
    │   │   ├── AutoProgramOpMode.java    通用解释执行 OpMode
    │   │   ├── ActionSpec.java           元数据
    │   │   ├── ParsedParams.java         参数解析 + 表达式求值
    │   │   └── AutoActionRegistry.java   注册表（唯一真相源）
    │   ├── Auto/AutoEditor/Server/    ← 新增：WebSocket namespace + 静态路由
    │   ├── utility/AutoTelemetryPublisher.java   ← 新增：标准遥测键
    │   ├── utility/PoseRecorder.java             ← 新增：标定采样 + RDP
    │   └── OpModes/Tuning/AutoCalibOpMode.java    ← 新增：标定 OpMode
    └── assets/auto/                  ← 新增：前端构建产物（结构同 assets/dash/）
```

**命名注意**：`FTC_Format.md` 规定 `utility/` 下不得直接或间接控制部件、不得依赖 `Controllers`。所以 `AutoTelemetryPublisher` 和 `PoseRecorder` 放 `utility/` 是合规的（只读位姿 + 拼字符串），但**注册表与解释执行器必须放在 `Auto/AutoEditor/`**（它们要 new `Sweeper`/`Turret`/轨迹 action，属于"功能"不属于"工具"）。

---

## 8. 这份草案没解决的事（诚实清单）

1. **多机器人位姿防撞的具体算法**：现在只有 `AutoParams` 的矩形禁区判据。两个圆盘（半径 `chassisHalfLengthIn`）× 时间轴滑动的时空碰撞检测要不要做？我倾向**先不做**，因为队友位姿本身就是推定值，精确碰撞检测建立在不可靠输入上是伪精度。
2. **轨迹预算的缓存策略**：预算一次轨迹要跑一次 `actionBuilder`（纯数学但非零成本）。轴上 10 个移动节点的实时重算是多少 ms？未测。
3. **前端时间轴的技术选型**：`react-grid-layout`/`react-draggable` 已有，但"可拖拽的横向时间轴 + 跨泳道连线 + 缩放"超出它们的能力范围，需要评估 `dnd-kit` 或自研 SVG/Canvas 层。**这是前端最大的技术未知。**
4. **`AutoProgramOpMode` 与 `TeamColor` / `AutoStartOptions` 的交互**：现在每个 OpMode 都有自己的 `public static START_SHOTS` 等（`Actions.md` 维护约定 5 条要求新增 OpMode 必须带这三个 public static 并加入 init 遥测）。IR 的 `globals` 是否要同步写回这些 static？未定。
5. **标定 trace 与程序版本的绑定粒度**：绑到程序名？绑到内容 hash？内容 hash 更严谨但每次微调参数都会让 trace 失配。

---

## 9. 第一版实现状态（2026-12-12）

> 本节是**实际做完的东西**，与上面第 1~8 节的**设计意图**分开看。凡与设计不一致处，
> 以本节为准；原因都写在这里。

### 9.1 一行命令看效果（不需要机器人）

```powershell
# 1) 构建前端
powershell -NoProfile -ExecutionPolicy Bypass -File auto-editor/scripts/build-web.ps1

# 2) 本地起静态预览（默认 5273，避开 DSH 的 3080 / dashboard 的 8000）
powershell -NoProfile -ExecutionPolicy Bypass -File auto-editor/scripts/serve-web.ps1 -Open
```

打开 `http://127.0.0.1:5273/auto/`。此时没有 8081，前端**自动降级到内置 mock**
（状态条左下角显示 `MOCK`），时间轴、场地、状态机、回放、标定全部可交互。

三个视图可以直接用 URL 参数进：`?mode=edit`（默认）/ `?mode=run` / `?mode=calib`。

### 9.2 装到机器人

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File auto-editor/scripts/deploy-web.ps1
# 会把 web/dist 拷到 TeamCode/src/main/assets/auto/，然后照常 gradle 装 APK
```

装好后：`http://<robot-ip>:8080/auto/`（静态页，端口 8080 是对的）+
`ws://<robot-ip>:8081`（数据通道，SDK 原生 WebSocket，namespace `auto-editor`）。

也可以本地预览但连真机：`http://127.0.0.1:5273/auto/?ws=192.168.43.1:8081`。

### 9.3 已完成

| 子系统 | 状态 | 证据 |
|---|---|---|
| Action Registry（18 个 action + 8 种参数类型） | ✅ 可编译可测 | `AutoEditorRegistryTest` 9 项全过 |
| AutoProgram IR + 受限表达式求值 | ✅ | `Auto/AutoEditor/Expr.java`、前端 `model/expr.ts` |
| 解释执行 OpMode | ✅ 编译通过，**未上真机** | `AutoProgramOpMode.java` |
| 8081 WebSocket 服务端（17 类消息） | ✅ 编译通过，**未联调** | `Server/AutoEditorNamespaceHandler.java` |
| 8080 静态资产挂载 | ✅（修过一个真 bug，见 9.5） | `Server/AutoEditorAttachment.java` |
| 标准遥测发布 + 20Hz trace 录制 | ✅ | `utility/AutoTelemetryPublisher.java`、`TraceRecorder.java` |
| 时间轴：拖拽/吸附/缩放/连线/undo | ✅ 全交互 | `components/Timeline/*` |
| 调色板 + 参数编辑器（含 `=表达式`） | ✅ | `components/Palette`、`Inspector` |
| 场地渲染（移植 dashboard `Field.js`） | ✅ 数学一行未改 | `components/Field/FieldRenderer.ts` |
| 场地几何（吃 HypParams 真值） | ✅ | `components/Field/fieldGeometry.ts` |
| 实时状态展示 + 状态机高亮 | ✅ | `components/Status/*` |
| 时间轴回放（拖动算位姿） | ✅ | `TimelinePlayback.tsx` |
| 位姿标定器（相对轨迹采样） | ✅ 打点/插入队列可用 | `components/Calib/CalibPanel.tsx` |
| **复现现有自动程序（5 条预置）** | ✅ | `web/src/presets/index.ts` |
| **飞轮预载 / 铲子升降 / 循环收尾** | ✅ 3 个新 action | `AutoEditor/actions/*.java` |
| **「▶ 运行」热重启 + 「设为主程序」** | ✅ 前端+服务端 | `Toolbar.tsx`、`program.setMain` |
| ftcformat §10 自动阶段规范 | ✅ 已并入 | `TeamCode/.../FTC_Format.md` |
| 路径规划引擎（MeepMeep / Road Runner 语义移植） | ✅ 离线预演 + 场地绘制 | `model/path/*`、`scripts/path-plan.mjs` 106 项断言 |

### 9.3.1 复现现有自动程序（预置清单）

`web/src/presets/index.ts` 把队伍**已经在真机上跑过**的手写自动程序翻译成 IR。
顶栏「载入预置…」下拉可直接切换，也可以用 URL 直开：`/auto/?preset=autoRedCoarse`。

| 预置 id | 对应源码 | 翻译口径 |
|---|---|---|
| `autoRed` | `AutoFullFeatured/AutoOpModes/AutoRed.java` | **忠实复刻**：全局 4 球拆成 4 个 `shoot.autoAim`；两轮循环拆成「去集球点→吸球→去发射区→瞄准」，`system.cycleEnd` 计轮次，gate `cycles >= 2` 转停车 |
| `autoBlue` | `AutoRed`（蓝队） | 同一序列，`teamColor=BLUE`，盟友区中心对称 |
| `autoRedPreload` | `AutoRed` + 新增能力 | 显式 `shoot.preload` 开局预载、`intake.shovelDown/Up` 独立计时、`motion.goToShootArea{preload:true}` 边走边预热 |
| `autoRedCoarse` | `AutoRedCycle.java` | **粗粒度**：每轮只用**一个** `shoot.autoCycle`，内部走完整流程 |
| `autoRedContinuous` | `AutoRedContinuous.java` | 一个 `shoot.continuousRoute` 内部自循环，靠 20s `timeout` 边切到停车 |

翻译原则（也写进了 `presets/index.ts` 的头注释）：
- `if (!actionRunner.isBusy())` 推进状态 ⇔ **`onDone` 边**
- `while (shotsFired < START_SHOTS)` ⇔ N 个串联 `shoot.autoAim`（不是 `shoot.autoCycle`）
- `cyclesDone >= CYCLES` ⇔ `system.cycleEnd` + `gate` 边
- `raiseShovelIfNotUp()` 散落在状态开头 ⇔ 可选的 `intake.shovelUp` 节点
- `startShoot`（开局是否发射）⇔ 删/留前 4 个节点
- `areaCycleMode()` 每圈换区 ⇔ 两条 cycle 分别写死 `areaIndex`

### 9.4 没做完（诚实清单）

1. **解释执行 OpMode 没上过真机**。它是按 `AutoFullFeatured/AutoRed.java` 的启动范式写的
   （`Chassis` 构造里已调 `RobotPositioninit`，OpMode 里不再重复调），但只验证到编译。
2. **8080/8081 没做端到端联调**。服务端消息处理是照 CONTRACT 写的，前端 mock 全通，
   真机握手未测。线格式已按 SDK 实证对齐（见 9.6），但仍有两点未知：
   ①`payload` 线上是否真的 Base64（javadoc 说会、字节码里没有转换）——前端已做双路兼容；
   ②`program.save` 的落盘目录（`ProgramStore` 写 `context.getFilesDir()`）在 APK 上是否可写。
3. **「打锚点」按钮是占位**（`disabled`）。FTC 纯里程计拿不到绝对真值，
   真要做需要 AprilTag + 视觉测距，属于另一个课题。
4. **队友位姿是推定的**。没有跨队通信，队友位置取活动 zone 的质心近似，
   UI 上一律带「推定」标注。**不要**据此做精确防撞判断。
5. **参数联动只做「一参数写成表达式」，没做约束求解**。够用，但不支持「A 改了 B 自动算」的反向传播。
6. **Ally 泳道的多边形不能在界面上手绘**，只能改时间窗；`poly` 来自程序级镜像/示例数据。
7. **「从场上取点」按钮是占位**，`Inspector` 里已有回调位，但没接 Field 的坐标拾取。
8. 前端未做多选、节点复制粘贴、泳道高度拖拽。

### 9.5 实现期发现并修掉的真问题

- **`AutoEditorAttachment` 静态资产一个都没注册**：原遍历只在「目录且无子项」时返回，
  但 `AssetManager.list(文件)` 也返回空数组，结果所有文件都被当成目录跳过。已按
  `FtcDashboard.addAssetWebHandlers` 的真义修正：**带点的路径当文件直接 `manager.register`**。
- **CONTRACT §1.1 的示例 `"guard": "shots >= 4"` 用 §1.2 的算术文法解析不了**：
  文档自相矛盾。实现上把文法扩成严格超集（`|| && ! == != < <= > >=`），算术子集行为不变。
- **`Controllers` 是三级包名**（`Controllers.Chassis.Chassis` / `Controllers.Sweeper.Sweeper` /
  `Controllers.Turret.Turret`），任务是按二级包写的，编译时 25 个错误。
- **场地几何：早先给的「近似值」与 `HypParams.java` 真值差很远**，已全部换成真值：
  `GroundSweep` 是 (36,-48)→(-36,-48)（不是 y=-60）；`ShootFirst/SecondArea` 是 5 顶点凸多边形
  （不是矩形）；`ParkZone1/2` 在 x∈[-47.5,-24.5], y∈[-72,-60]（不是场地四角）。
  仍在近似的三项（`ResetPoseBlue=(63,60.7,π/2)` 是特例不是中心对称、
  `jiveForbiddenLine` 与 `HiveRect` 的边不同源、`audienceGoals=(±19.5,-12.75)`）已在代码注释标注。
### 9.6 线格式（线上帧到底长什么样）

从 `RobotCore-11.0.0.aar` 里 `javap -v` 抠出来的事实，不是猜的：

- 服务端 `FtcWebSocketMessage` 三个字段全是 `private String`：`namespace` / `type` / `payload`，
  序列化走 `SimpleGson.getInstance()`（裸 `new Gson()`，**无任何自定义 adapter**）。
- 因此**线上帧是一个 JSON 对象，`payload` 是字符串字段**：
  `{"namespace":"auto-editor","type":"telemetry","payload":"{\"ms\":1234,...}"}`
- javadoc 原文说 payload「transparently converted to and from Base64」，但字节码里
  全 aar 只有 `CmdReceiveFrameChunk` 一个类提到 Base64 —— 说明**转换不在 Java 侧**。
  结论：`payload` 可能被 JS 端 Base64 过，也可能没有。前端**两种都能解**。
- `registerNamespaceHandler` 只把「帧上 namespace 匹配」的消息转给 handler，
  所以**客户端出站必须自己带 namespace**，否则服务端根本收不到。

前端落地在 `auto-editor/web/src/transport/wsCodec.ts`：

- `encodeClientFrame(msg)` → `{"namespace":"auto-editor","type":"<type>","payload":"<业务JSON>"}`
  （业务体里保留 `rid`，剔除 `type`——它在信封上）。
- `decodeServerFrame(raw)` 五级递降：信封 → `payload` 字符串 parse（失败再 `atob` 后 parse）
  → 服务端 `{rid,payload}` 二次信封 → 扁平帧 → 都解不出返回 `null`。
  Base64 分支额外做了 UTF-8 还原（`atob` 只给 latin1 字节串，中文会乱码）。

`web/scripts/smoke.mjs` 里有 35 条针对这些分支的断言（含 Base64 中文、双信封、垃圾输入不抛），
加上预置校验后共 114 条全过。**这修掉的是「真机上一帧都收不到」级别的 bug**：
修复前前端发的是扁平 `{"type":"hello"}`，服务端按 namespace 路由，一条都进不来。

### 9.8 第二轮补的东西（2026-12-12 下午）

用户提了四件事，逐一落地：

**① 复现现有自动程序** → 5 条预置（见 9.3.1）。翻译是机械的：动作队列空闲 ⇔ `onDone` 边，
`cyclesDone>=CYCLES` ⇔ `system.cycleEnd`+gate，连发 N 球 ⇔ N 个 `shoot.autoAim`。
冒烟测试逐条断言「action 全部已注册 / 零校验错误 / 无悬空边 / 名义时长 ≤30s /
恰好一个终止节点 / gate 可解析」，防止以后改 action id 时预置悄悄失效。

**② action 系统扩充**（注册表 14 → 18）：

| 新 action | 干了什么 | 底层 API |
|---|---|---|
| `shoot.preload` | 原地把飞轮拉到预载转速、炮塔跟目标，扳机恒关 | `Turret.updateAutoAssist()` |
| `intake.shovelDown` | 放铲，可单独计时 | `Sweeper.setShovelDown()` |
| `intake.shovelUp` | 抬铲 | `Sweeper.setShovelUp()` |
| `system.cycleEnd` | 零时长打点，让「跑完一圈」在图上可见并计轮次 | `dispatch()` 里 `cyclesDone++` |

另外给 `motion.goToShootArea` / `motion.goToNearestShootAreaAvoidHive` / `motion.routineMove`
加了 `preload: bool` 参数，用 `PreloadingAction` 装饰器实现**边走边预热**——
`Turret.update(allowFire, preload, ...)` 的第二个形参本来就是 preload，
`AutoAimAction` 默认也开着，所以真实缺失的只是「移动途中」这一段。

> 为什么 `shoot.preload` 要单独做一个 action 而不是只靠参数：`AutoRed` 的 `TO_SHOOT_AREA`
> 只调 `sweeper.raiseShovelIfNotUp()` 就出发，飞轮是冷的；开局第 1 球要干等 1~2s 加速。
> 把它做成可见节点，才能在时间轴上看出「这 1.5s 是花在预载上的」。

**③ 编辑完立刻在机器人上测**（这题的诚实答案见对话回复）：加了两个按钮。
- **设为主程序**：`program.save` 写到 `auto_programs/<name>.json`，开机读的是
  `auto_program.json` —— **原本另存之后开机还是加载旧程序**。新增 `program.setMain`
  把指定程序提升为主程序，OpMode 与离线两条路径都实现了。
- **▶ 运行**：协议里的 `program.run` 早就实现了（服务端加载+`rebuildNodeList()`+`restartProgram()`），
  但前端一个按钮都没接。现在接上了，按一下就能让正在跑的 OpMode 热重启到当前程序。
- **顺带修掉一个真 bug**：`drainWebSocketRequests()` 只在 `while (opModeIsActive())` 里调，
  **INIT 阶段的 WS 请求全部堆在队列里，按 ▶ 之后才一次性执行**——表现就是「网页点了没反应」。
  已在 `waitForStart()` 之前加 `while (opModeInInit()) { drainWebSocketRequests(); ... }`。

**④ 运行视图状态机显示不出、不能滚、被挤到下面**：根因是 `App.tsx` 把 `RunView`
塞进中栏第二个 `<section>`，而 `.editor-center` 的 `grid-template-rows: auto minmax(0,1fr)`
上排被时间轴占满，run 视图只拿到残余高度；`StatusPanel` 的 `.sp-nodes` 自己虽有
`overflow-y:auto`，但父链高度塌陷，于是列表被压成一条。
修法：run/calib 模式让主区变单列（`.editor-main--focus`）、中栏只留一行
（`.editor-center--focus`）、隐藏时间轴 `section`，并补 `.panel[hidden]{display:none!important}`
（否则 `.panel` 的 `display:flex` 会盖掉 `[hidden]` 的 `display:none`）。

### 9.9 与上游 yycsb 的同步（2026-12-12 傍晚）

本分支从 `origin/yycsb@0c98c69` 切出。期间上游又推了 6 个提交（`天与咒缚` 及其
revert / merge / reapply，`小球标定`，`AutoPlan.md` + 5 张路线图，`Shooter.java` 微调，
`AutoGeometryTest`），已全部合入（merge commit，无冲突）。

合并后发现**两个上游自带的问题**，都不是这次改动引入的：

1. **`AutoGeometryTest.java` 编译不过**。它引用 `AutoGeometry` / `AutoConfig` / `AutoActions`
   三个类，而这三个类随 `96469d6 Revert "天与咒缚"` 一起被删了，测试文件却留在了树里。
   后果是整个 `:TeamCode:testDebugUnitTest` 任务编译失败 —— 连我们的
   `AutoEditorRegistryTest` 都跑不起来。已把该文件改名为 `.disabled`（不改内容，
   等上游把类补回来时改名即可恢复），并在提交信息里写明原因。
2. **`HiveRoutePlannerTest` 有 2 个断言失败**（`viaHive_red_hasWaypointFullyInsideRect_andNoLineContact`
   中转点 `(24.18, -20.64)` 落在禁线内；`viaHive_blue_isCentralSymmetric_ofRed`）。
   同样与本次改动无关（该 planner 与其测试合并前后一字未改），属于上游遗留，
   留给负责避障路由的人处理。全量 146 tests 里只有这 2 个失败，其余全过。

### 9.10 下一步（按优先级）

1. **真机联调**（最重要）。装 APK → 浏览器开 `http://<robot>:8080/auto/` →
   F12 看 WS 帧。三个待验点：握手 `hello`→`welcome`、`program.save` 落盘、20Hz telemetry 是否丢帧。
2. **`AutoProgramOpMode` 上真机**，用载入的 `autoRed` 预置当被测、手写 `AutoRed` 当对照组，
   比对 30s 内完成圈数与射球数 —— 这是「IR 解释执行不丢保真度」的唯一硬证据。
3. **`ExportJava` 反向闭环**：现在生成的是骨架（节点顺序 + action 调用），没做参数内联，
   也还没验证生成代码能编过。目标：导出 → 放进 `AutoFullFeatured/` → `gradle compile` 直接过。
4. 「从场上取点」接上 Field 坐标拾取（现在 Inspector 里预留了回调位）。
5. Ally 泳道多边形手绘（现在只能改时间窗）。
6. 多轴并行（车跑向发射区 + 炮塔独立追目标）：现在解释器是单线程顺序执行，
   `motion.*` 的 `preload` 参数只能在**单个 action 内部**并行；真正的并行分支需要
   解释器支持 fork/join，属于架构改动，建议单独立项。

### 9.11 路径规划引擎（MeepMeep / Road Runner 语义移植，2026-12-13）

**为什么要它**：MeepMeep 是 FTC 圈通用的离线路径预演器（based on Road Runner 1.0 的
`TrajectoryActionBuilder` / `PathBuilder`），它把「路径怎么走 + 多久到」可视化。
我们把它的语义移植成纯 TS，放在 `web/src/model/path/`，让编辑器**离线就能预览自动程序
的轨迹**，不需要机器人、不需要 Java 运行时。

**模块（`web/src/model/path/`）**

| 文件 | 内容 |
|---|---|
| `pose2d.ts` | `Pose2d {x,y,heading}`、`normalizeAngle`（值域 (-π, π]）、`angleDiff`、`lerpAngle`、`distance`、`headingBetween`、`turnDegrees` |
| `segs.ts` | 三种段：`line`（直线）、`arc`（圆弧）、`spline`（三次 Hermite，控制点幅度 = 弦长/3，对齐 RR `splineTo`）；每段按 `headingMode`（`constant` / `linear` / `spline`）插值航向；坐标约定与场地一致（原点场地中心、x 右 y 上、heading 逆时针） |
| `profile.ts` | `minTimeProfile`：给定 `DriveLimits{maxVel,maxAccel,maxDecel,maxAngVel,maxAngAccel}`（默认 60 in/s、50 in/s²、4 rad/s、16 rad/s²）对稠密采样点做**前向+后向**速度包络（曲率限速 `v=sqrt(a/κ)`，60 in/s 上限），再用积分给出每点 `d`/`t`/`v`；另有 `timeAtDistance`、`distanceAtTime`、`turnDuration` |
| `builder.ts` | `PathBuilder(start, limits)`：`.strafeTo / .strafeToConstantHeading / .lineToLinearHeading / .lineToConstantHeading / .splineTo / .turnTo / .wait(ms) / .speed(factor) / .withNode(nodeId)`，`build(program?)` 产出 `PlannedPath`（`waypoints` + 稠密 `samples{pose,d,t,v}` + `nodeRanges`）和 `steps`（`move|turn|wait`）|
| `testPaths.ts` | 6 种自检路径 `line/strafe/spline/turn/combo/all`，`combo` 是 MeepMeep `PathTestPaths.combo` 的移植（16×16 `strafeToConstantHeading` 正方形 + 两趟 20 in 直线往返，约 144 in / 3~12 s）|
| `programPlan.ts` | **IR 程序 → 计划**：`planProgram(program)` 遍历 IR 节点，读 `params.target`/`params.path` 等（14 种 action 里 `motion.gotoPose/gotoEatPoint/gotoShootArea/parkInZone/followPath`），把目标位姿夹到场地内（±72 in），按各节点的 `duration` 位置生成 `PlannedPath` 与 `nodeRanges`（时间轴 → 节点区间）；不产生轨迹的 action 自动跳过；带 `warnings`（如 `avoidHive` 未建模、`reverse` 只影响真机）|

**与 RR 的语义对照**（写代码时请按这个对）

- `splineTo(pose, tangent)`：三次 Hermite，两端切向 = 给定 `tangent` 方向；起点切线用上一步的终点切线。`splineToConstantHeading` / `splineToLinearHeading` / `splineToSplineHeading` 对应 `headingMode = constant / linear / spline`。
- `lineToLinearHeading(pose)` = 位置直线 + heading 线性插值；`strafeTo` = 位置直线、heading 不变。
- `speed(factor)`：**同时**缩放该段 `maxVel / maxAccel / maxDecel`（× factor），所以「0.5 倍速 120 in」= 5.0 s——这是为了符合真机调慢后加减速也按比例降的直觉，不是 RR 的字面实现。
- 验证基线（全部写进 `scripts/path-plan.mjs`）：60 in 直线 2.0 s、120 in 3.0 s、90° 原地转 √2 s、`MOCK_PROGRAM` 规划出 5 个移动节点（n2,n4,n7,n9,n12）、里程 >150 in、用时 5~30 s、起点 (63.18,-12)、parkInZone 目标 (44,-40)。

**接线**：`FieldView.tsx` 在 3D 场地上叠加 `<PlannedPathLayer>`（`components/Field/PlannedPath.tsx`）：
计划轨迹按进度分「已走（实心）+ 未走（半透明）+ 箭头 + 路点圆点 + 幽灵车体」，
当前时间所在的节点（`nodeRanges[nodeId]` 命中 `playhead`）用高亮色；图例显示
`计划 {里程} in · {用时} s`。没有可规划的动作时（`plan === null`）仍退回旧的虚线轨迹显示。

**怎么验证**

```powershell
cd auto-editor\web
node scripts\path-plan.mjs   # 106 项断言（pose2d/segs/profile/builder/testPaths/programPlan）
node scripts\smoke.mjs       # 74 项既有断言（线格式/IR/表达式）
npm run build                # tsc --noEmit && vite build
npm run dev                  # http://127.0.0.1:5273/auto/ ，编辑态默认加载 mock 程序即可看到计划层
```

**已知边界**：①圆弧段 `arc` 只在 `segs` 里有、`PathBuilder` 还没暴露 `arcTo`（IR 目前用不到）；
②`avoidHive` 尚未参与避障（只出 warning）；③计划层的用时在 `FieldView` 图例显示，尚未回写到时间轴/状态条的 `duration` 字段；④`trajectory` 里的 `reverse` 只做提示，不反演轨迹。
