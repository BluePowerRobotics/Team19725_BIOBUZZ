# Auto Editor 接口统一可行性报告与接口汇总

> 日期：2026-12-30 · 分支 `auto-editor` · HEAD `2ed342b`（Merge branch 'master' into auto-editor）
> 目标：先把“接口”统一，支撑后续三件事——①把 Action 打包成可改参数的积木（如发射时调速）；②从外部工具（Pedro Pathing / MeepMeep / RR Visualizer）导入路径并直接导出正常自动程序；③后续用 Dashboard 方式绕过 Driver Station 直接测试、用手柄选点。

---

## 0. 结论先行

**可行，推荐路线是：以 JSON 为唯一外部契约，以 Road Runner `Action` 为唯一执行内核，不引入 Pedro Pathing 运行时库。**

- 仓库已经有一套成型的 Auto Editor 骨架：`ActionSpec/ParsedParams` 类型化参数、`AutoProgram` JSON IR、`AutoActionRegistry` 注册表、`AutoProgramOpMode` 解释执行器、`JavaPrinter` 导出 `@Autonomous` Java 源码、PathEngine 把语义路径直译为 RR `TrajectoryActionBuilder`。缺的不是从零设计，而是**把已有约定收拢成一个稳定、可版本化、外部工具能照着生成的契约**。
- 外部路径工具（Pedro Pathing）与机器人之间不需要“同一套库”，只需要**同一份路径 JSON 契约**。`.pp.json` 在本仓库从来不是运行时输入：它是编辑器资产，现行链路是 `pp.json →(Visualizer) 生成 Java + waypoints → 手抄成 *PathJsonData(Seg) → PathEngine.build()`。真正缺的是 `JSON → Seg / RR Action` 的加载器。
- “打包 Action 且可改参数”现有注册表已覆盖 80%：参数 schema、默认值、范围、表达式求值、工厂实例化都在。缺口是：**参数来源不统一**（构造参数 / static 字段如 `AutoCycleAction.includeAim` / `@Config` 静态量如 `HypParams.autoFireSpeedTrim` / 未注册参数如 `waypoints` 并存），且**运行中的轨迹 Action 在构造时已固化**，热改参数只能“下一个节点/下一次实例化”生效，不能中途改轨迹。
- 热修改程序 JSON 这件事，**不要用 `@Config` 做**（`@Config` 只能改类的静态字段，表达不了“每个节点/每个 Action 实例一份参数”，也不能改 JSON 结构）。沿用已有 `auto-editor` WebSocket（8080 静态页 + 8081 原生 WS，namespace `auto-editor`）推送 JSON、`program.run` 热重启才是正路。

### ⚠️ P0：先修复合并后的编译基线（本次调研新发现）

`2ed342b`（2026-12-30 19:11:59，`Merge branch 'master' into auto-editor`）的合并结果相对其第一父提交 `1e48df2`（auto-editor 侧最后一个完整提交）**删除了**：

- `TeamCode/.../Auto/AutoEditor/` 下 **13 个核心文件**：`ActionSpec.java`、`AllyZoneRecipe.java`、`AutoContext.java`、`AutoProgram.java`、`Edge.java`、`Expr.java`、`JavaPrinter.java`、`Json.java`、`ParsedParams.java`、`ProgramNode.java`、`Server/AutoEditorAttachment.java`、`Server/ProgramStore.java`、`Server/TraceRecorder.java`。当前目录只剩 8 个文件。
- `auto-editor/` 下 **62 个文件**（`auto-editor/web` 从 71 个降到 23 个，`PLAN.md`、`docs/CONTRACT.md`、Timeline/Palette/Status/Calib 组件、构建脚本等全部缺失）。
- 同时 master 侧第六代整改把 `Auto/AutoFullFeatured/AutoActions/*` 等重命名/移动到了 `Auto/Action/Move/*`、`Auto/Action/Score/*`、`Auto/AutoRoutine/*`；但合并后的 `AutoActionRegistry`、`AutoProgramOpMode`、`PreloadingAction` 仍 `import ...Auto.AutoFullFeatured.AutoActions.*`，而这些文件里引用的 `Server.ProgramStore/Json/TraceRecorder` 也已不存在。

所以当前 `auto-editor` 分支**不能编译**。建议第一步从 `1e48df2` 恢复上述被删文件（`git show 1e48df2:<path>` / `git checkout 1e48df2 -- <path>`），再把 AutoEditor 内对旧包名的 import 批量改到新包名并校正构造函数签名，最后跑通 `:TeamCode:compileDebugJavaWithJavac` 与 `AutoEditorRegistryTest`。旧的 `docs/CONTRACT.md`（在 `1e48df2`）就是现成的线格式/参数契约底稿。

---

## 1. 现状盘点：已有接口与执行链路

### 1.1 执行内核：Road Runner `Action`

- 团队代码里所有 `implements Action` 最终实现的都是 `com.acmerobotics.roadrunner.Action`：`boolean run(TelemetryPacket) const` 语义 + `preview(Canvas)`。**不存在团队自研的 Action 接口**，Road Runner 的 `Action` 就是最小执行单元，这本身就是统一接口的良好基础。
- 执行器 `utility/ActionRunner`：`Queue<Action> pendingActions` + `currentAction`；`add(Action)` 对**同一实例**静默跳过（`!pendingActions.contains(action)`），所以每次投递必须新建实例；`update()` 每帧 poll 新 Action → `preview` → `run` → 返回 false 视为完成 → 同一 packet 上 `drawMotionPath()` → `dashboard.sendTelemetryPacket(packet)`；另有 `clear()` / `isBusy()` / `getCurrentAction()`。
- 复合/装饰执行模式已存在：`PreloadingAction`（边走边给飞轮预热）、`PreloadAction`、`ShovelAction`、`CycleEndAction`、`ShootAreaApproachAction`；其中 `GoToShootAreaAction` 构造时就把目标位姿与轨迹固化（注释明确“应在入队前、机器人位于目标发射位置附近时再创建”）。

### 1.2 动作注册表（动作“函数接口”）

预合并版本（`1e48df2:.../AutoEditor/AutoActionRegistry.java`，659 行）关键签名：

```java
public final class AutoActionRegistry {
    public static final String CAT_SHOOT = "shoot", CAT_MOTION = "motion",
                               CAT_INTAKE = "intake", CAT_SYSTEM = "system";
    public static AutoActionRegistry getInstance();
    public static AutoActionRegistry create();
    public static AutoContext context();  public static void setContext(AutoContext ctx);
    public void register(ActionSpec spec);
    public ActionSpec get(String id);  public boolean contains(String id);
    public Set<String> ids();  public List<ActionSpec> all();  public int size();
    public Action instantiate(String actionId, ParsedParams params); // factory.apply(params)，失败返回 null
    public String toJson();       // {version:1, generatedAt, categories:[...], actions:[...]}
    public String toJsonString();
}
```

`registerBuiltins()` 已注册约 19 个 action（`1e48df2`）：

| 分类 | action id |
|---|---|
| shoot | `shoot.autoAim`、`shoot.chassisAim`、`shoot.autoCycle`、`shoot.aimShootChassis`、`shoot.continuousRoute`、`shoot.preload` |
| motion | `motion.goToEatPoint`、`motion.goToNearestEatPoint`、`motion.goToShootArea`、`motion.goToStopPose`、`motion.goToNearestShootAreaAvoidHive`、`motion.routineMove`、`motion.goToShootAreaNearestVertices`、`motion.shootAreaApproach`、`system.park` |
| intake | `intake.eat`、`intake.shovelDown`、`intake.shovelUp` |
| system | `system.cycleEnd` |

**`ActionSpec`（`1e48df29:.../AutoEditor/ActionSpec.java`）** 字段：`id`、`name`、`category="system"`、`impl`（实现类全名）、`doc`、`durationKind`（`DurKind`：`FIXED / ESTIMATED / OPEN`）、`estimateMs`、`timeoutMs`、`params: List<ParamSpec>`、`reads: List<String>`、`writes: List<String>`（仅声明/文档用，不自动推导）、`factory: Function<ParsedParams, Action>`；链式 `duration(...) / param(...) / reads(...) / writes(...)`；`toJson()` 输出示例：`{"key":"leadMs","label":"前摇","type":"number","default":0,"unit":"ms","min":0,"max":3000,"group":"timing"}`。

**`ParamSpec`**：`key, label, type, defaultValue, unit, min, max, options, group="main", required`；静态工厂 `number / integer / bool / enumOf / pose / teamColor`（`ParamType` 共 8 种：number、integer、bool、enum、pose、poseList、string、teamColor）。

**`ParsedParams`**：把 IR 的 `Map<String,String>` 按 `ParamSpec` 解析/校验/夹紧为强类型：`getDouble/getLong/getInt/getBool/getEnum/getTeamColor/getPose/getPoseArray/getPoseList/getString`；数值超范围按 `[min,max]` 钳制；支持 `=expr` 延迟表达式；`ParamException` 报错；`TEAM_PLACEHOLDER="TEAM"` 在实例化时替换为实际队色；本类不持有硬件。

**`AutoContext`**（`1e48df2`）向 factory 注入运行时单例：`drive / turret / sweeper / teamColor / goalPose / matchTime / durationMs / pose` 等；这也是不用反射 `Constructor.invoke`、而用 `Function<ParsedParams, Action>` 工厂的原因（Action 构造依赖 `RobotPosition.getInstance()` 等单例）。

### 1.3 程序中间表示（IR）

`AutoProgram`（`1e48df2`，`CURRENT_VERSION = 1`）JSON 字段：

| 字段 | 说明 |
|---|---|
| `version` | `1`（建议下一版加 `schemaVersion` 独立于版本，便于兼容） |
| `name` | 程序名，缺省 `untitled` |
| `teamColor` | `RED` / `BLUE` |
| `notes` | 备注 |
| `globals` | `Map<String,String>`，如 `START_SHOTS`、`AREA_CYCLE_MODE`、`SECOND_CYCLE_FIRST_AREA` |
| `nodes` | `ProgramNode[]`（见下） |
| `allyZones` | `AllyZoneRecipe[]`（队友时间窗/区域；只读推定，不参与执行） |

`ProgramNode`：`id`；`lane ∈ {ROBOT, PATH, ALLY}`（只有 ROBOT 真正入队执行；PATH 只给 motion action 提供意图参数；ALLY 只展示防撞）；`action`（注册表 id）；`startMs`；`durMs`；`durKind ∈ {FIXED, ESTIMATED, OPEN}`；`params: Map<String,String>`（值一律字符串，可写成 `=表达式`）；`out: List<Edge>`。`out` 为空时执行器自动补隐式 `onDone` 指向下一节点。

`Edge`：`{to, kind, ms?, guard?}`；`kind ∈ {ON_DONE, TIMEOUT, GATE}`，**OR 语义**（任一边满足即跳转）：`ON_DONE` = Action 的 `run()` 返回 false；`TIMEOUT` = 经过 `ms`；`GATE` = `guard` 表达式为真。`validate()` 规则：节点 id 唯一、action 非空、边目标存在、gate 必须有表达式、timeout > 0、禁区多边形 ≥ 3 点。

`Expr`：无第三方依赖的递归下降求值器。支持 `|| && ! == != < <= > >= + - * / %`、括号、`@ident(.ident)?`（`@prev.*` 读上一节点输出快照，裸名读实时信号）、函数 `min/max/abs/clamp/round/deg/rad`；未知标识求值为 NaN；`params` 中以 `=` 开头的值走表达式，否则走字面量。

示例（压缩后的最小程序）：

```json
{
  "version": 1,
  "name": "RedCycle2",
  "teamColor": "RED",
  "notes": "",
  "globals": { "START_SHOTS": "4", "CYCLES": "2" },
  "nodes": [
    { "id": "n1", "lane": "ROBOT", "action": "shoot.autoAim", "startMs": 0, "durMs": 2500, "durKind": "OPEN", "params": {} },
    { "id": "n2", "lane": "ROBOT", "action": "motion.goToShootArea", "startMs": 2500, "durMs": 3000, "durKind": "ESTIMATED", "params": { "areaIndex": "1", "throughHive": "false", "preload": "true" }, "out": [ { "to": "n3", "kind": "ON_DONE" }, { "to": "n3", "kind": "TIMEOUT", "ms": 6000 } ] }
  ],
  "allyZones": []
}
```

### 1.4 运行时通道与落盘

- SDK 的 Program & Manage：**8080 HTTP**（静态页，`/auto/` 与 `/dash` 并列）+ **8081 WebSocket**（原生 WS，namespace 路由，`registerNamespaceHandler` 只转发帧上 namespace 匹配的消息）。
- FtcDashboard 自建 NanoWSD 在 **8000**，与 8080/8081 无关。
- 已有 `AutoEditorNamespaceHandler` + `AutoEditorAttachment`（在 `1e48df2`）实现 `auto-editor` namespace 与静态资产注册，消息含 `hello/welcome`、`telemetry`、`program.save/load/list/run/setMain/exportJava` 等（README §9.3 称 17 类）。线上帧为 SDK `FtcWebSocketMessage`：`{"namespace":"auto-editor","type":"<type>","payload":"<业务 JSON 字符串>"}`（payload 是否 Base64 在 11.0.0 AAR 中未证实，前端已做双路兼容）。
- `ProgramStore` 落盘在 `context.getFilesDir()` 下：`auto_program.json` 为主程序，`auto_programs/<name>.json` 为多程序；跨 OpMode、跨重启持久，无需存储权限。
- 已有 `JavaPrinter.print(AutoProgram, AutoActionRegistry)`（`1e48df2`，调用入口 `program.exportJava`，返回 `program.java` 消息 `{"source": "..."}`）：生成 package `...AutoEditor.Generated` 下带 `@Autonomous(name=..., group=...)` 的 `LinearOpMode` 子类骨架（含硬件初始化、节点投递、`onDone/timeout/gate` 推进、参数内联、队色/信号替换）；未直接写入 Gradle 源码目录——`app/src/main/java` 不在 assets 里，导出后需要人工/脚本放到 `TeamCode/src/main/java/.../Auto/AutoEditor/Generated/` 编译。README §9.10 明确它仍是“骨架”，参数内联和“生成代码能编译通过”尚未验证。

### 1.5 路径体系（Pedro ↔ Road Runner）

**现状真实链路**：

```
Pedro .pp.json（仓库 12 个，全部 v2.0.0）
   →（Pedro Pathing Visualizer / RR-Visualizer-Standalone，非仓库构建的一部分）
      path*.java（static START_POSE + route(MecanumDrive) 返回 RR Action）
      path*_waypoints.java（POINTS[]）
   → 人工把关键点抄成 *PathJsonData.java 里的 Seg 列表（toFieldFrame 等变换）
   → PathEngine.build(maxWheelVel, endWaitSec, segs[, fixedStart]) → RR Action
   → ActionRunner / OpMode
```

- `pp.json` v2.0.0 示例（`Auto/Route/Routine/path.pp.json`）：`startPoint{x,y,name,locked,headingDeg:90}`；每条 `line`：`id/color/name/locked/waitBeforeMs/waitAfterMs/kind:"atomic"/endPoint{x,y,locked}/controlPoints[]/throughPoints[]/heading{type:"linear",reverse,degrees,startDeg,endDeg,piecewiseHeading{segments[{startProgress,endProgress,interpolationType,reversed,parameters{...}}]}}`。
- 项目里 `auto-editor/RR-Visualizer-Standalone`（未跟踪）是 v3.0.0 版 Road Runner 路点编辑器，编辑 `.pp.json` 并导出 RR Java；`Auto/PedroPaths.md §4.0` 定义的 **v3 语义 JSON** 每条 line 为：`route ∈ {strafeTo, splineTo, lineToX, lineToY, turn}`、`headingMode ∈ {tangent, constant, linear, spline}`、`endPoint{x,y,headingDeg}`、`endTangentDeg?`、`reversed?`、`waitBeforeMs/waitAfterMs`（turn 为原地旋转）。**当前仓库里的 12 个 `.pp.json` 仍是 v2**，`PathEngine` 吃的是 v3 语义手抄的 Seg，不是 JSON。

**PathEngine 的 v3 语义直译表（已在文档与代码中实现）**：

| route × headingMode | Road Runner builder 调用 |
|---|---|
| splineTo × tangent | `splineTo(posVec, tangentRad)` |
| splineTo × spline | `splineToSplineHeading(new Pose2d(pos, headingRad), tangentRad)` |
| splineTo × linear | `splineToLinearHeading(new Pose2d(pos, headingRad), tangentRad)` |
| splineTo × constant | `splineToConstantHeading(posVec, tangentRad)` |
| strafeTo × constant | `strafeToConstantHeading(posVec)` |
| strafeTo × linear | `strafeToLinearHeading(posVec, headingRad)` |
| strafeTo × spline | `strafeToSplineHeading(posVec, headingRad)` |
| strafeTo × tangent | `strafeToSplineHeading(posVec, tangentRad)` |

其它语义：`reversed` → 先 `builder.setReversed(true)`，且只影响 tangent 模式的切线（切线 +180°）；heading 一律取 JSON 的 `headingDeg`；不额外 `setTangent`；`waitAfterSec>0` → `builder.waitSeconds(...)`，另有 `endWaitSec`；起始 `drive.actionBuilder(start, 0.0, maxWheelVel)`，若当前实车位姿距 `fixedStart` 平面距离 `< PathEngine.START_SNAP_TOLERANCE_IN`（1.0 in）用固定起点，否则用实时代码位姿；`smartPark` 的固定段容差为 `RoutinePathDataBase.PARK_FIXED_START_TOLERANCE_IN = 6.0 in`。

**坐标与单位**（全部英寸/度）：

- 场地中心为原点、x 右、y 上；Pedro 为左下原点、右手系：`pedro(x,y,headingDeg) = (72 - y, x - 72, pedroAngle(h))`，`pedroAngle` 归一后 `+90°` 转弧度；`useGeneratedFrameAsIs=false` 时生成文件帧→实车帧同样按 `xp=x+70.75, yp=y+70.75, pos'=(72-yp, xp-72), heading'=heading+90°` 变换（该开关为 `@Config static boolean`，改后需重 Init+Start）。
- 蓝方镜像：`PathEngine.mirror` 中心对称 `(x,y) → (-x,-y)`，heading/tangent `+180°`。
- 速度：`RoutinePathDataBase.LONG_PATH_MAX_VEL = 54 in/s`、`SHORT_PATH_MAX_VEL = 47 in/s`；Pedro 文件默认 forward 75 / strafe 65 / accel 30，而 RR `MecanumDrive` 自动 profile 为 60/60——**两种后端的物理速度不同，导入时不能悄悄丢这个差异**。

**已生成的 Java 路径契约**（Visualizer 产物，例如 `Auto/Route/HiveDown/pathHiveDown.java`）：

```java
public class pathHiveDown {
    private static final Pose2d START_POSE = new Pose2d(-8.75, 61.430315, Math.toRadians(90.0));
    public static Action route(MecanumDrive drive) {
        return drive.actionBuilder(START_POSE)
                .strafeTo(new Vector2d(-9.05, -57.85))
                .build();
    }
}
```

`path*_waypoints.java` 提供 `POINTS[]`，`*PathJsonData.java` 再手写 `Seg.splineTo(...)/Seg.strafeTo(...)/.waitAfter(...)/.reversed()` 并通过 `toFieldFrame` 转换。`PathEngine.Seg` 工厂：`Seg.splineTo(HeadingMode, Pose2d end, double endTangentRad)`、`Seg.strafeTo(HeadingMode, Pose2d end, double headingRad)`；实例方法 `waitAfter(sec)`、`reversed()`、`forward()`；`build(...)` / `buildFrom(...)` / `mirror(...)` / `append(...)`。

---

## 2. 目标一：统一 Action 接口，支持“打包且可改参数”

### 2.1 要统一的三层“参数”

| 层 | 现状 | 问题 | 统一后的位置 |
|---|---|---|---|
| ① 节点参数（IR `params`） | `ActionSpec.params` + `ParsedParams`（类型/默认值/范围/表达式） | 注册表与类构造参数重复维护，且有个别参数未登记（如 `motion.shootAreaApproach` 的工厂读 `waypoints`，但未注册 `ParamSpec`） | 保留并扩展 `ParamSpec`，作为唯一 schema |
| ② 算法/调参常量 | 散落在 `@Config` 类（`HypParams.maxV/maxOmega/autoFireSpeedTrim`、`Shooter.Params.speedModel`、`Turret.fireHoldTime` 等）和 Action 静态字段（`AutoCycleAction.includeAim`、`aimShootWithChassis` 的 `headingTol`） | Action 工厂直接改 `static` 字段（`AutoCycleAction.includeAim = ...`）是全局副作用；`@Config` 改的是全局静态值，按节点传参做不到 | 提升为 `ParamSpec`，由 Action 实例**每次读取** `RuntimeParams`；保留 `@Config` 仅作全局标定 |
| ③ 轨迹运动学（速度/加速度/终点等待） | `PathEngine.build(maxWheelVel, endWaitSec, segs)`；`RoutinePathDataBase` 里写死 54/47 | 未暴露到 ActionSpec，无法“发射时调速”那样从节点参数改 | 新增 `maxWheelVel`（必选，带上限/默认值）、`endWaitSec` 等参数；每个 motion action 显式声明 |

### 2.2 建议的新契约（向后兼容现有 RR Action）

```java
// 1) 执行层仍是 RR Action；新增“可热读参”能力，不改变 ActionRunner
public interface AutoAction extends Action {
    default void onParamsUpdated(RuntimeParams params) {} // 可选：节点内热更新
}

// 2) 一个 Action 一条注册：schema 与实现同处声明，工厂只做“new + 注入”
ActionSpec.number("maxWheelVel", "最大轮速", 54, "in/s", 10, 60, "motion")
          .hot(false)                      // 运行时是否允许中途改
          .reads("pose").writes("drive");

// 3) 参数对象由 OpMode 持有，节点实例化时快照 + 执行中可查询
RuntimeParams p = new RuntimeParams(program.globals, node.params, signals, prevSnapshot);
Action a = registry.instantiate(node.action, p);   // 每次新实例（ActionRunner 要求）
```

- **“打包”分两级**：
  - **节点级 Action**：一个类封装一段能力（`shoot.autoCycle`、`shoot.aimShootChassis` 等已是），参数通过 `ParamSpec` 暴露；**禁止**工厂里写 `static` 字段（把 `includeAim`、`headingTol` 改成实例字段并进入 `ParamSpec`）。
  - **程序级宏/参数化子程序**：IR 子图 + 程序级 `params`（声明 `name/type/default`，节点里用 `=$param` 引用）或 `system` 分类下的组合 Action。建议先做“程序级 params”，实现成本最低且外部工具天然可生成。
- **调速示例的落点**：发射速度目前由 `Shooter` 根据射程解算（`speed = sqrt(slope·R² + intercept)`，再叠加 `HypParams.autoFireSpeedTrim` 与 `Turret.setAutoTrims(speedTrim, pitchTrim)`，钳制到 `FlywheelParams.speedMax`）。后续把“射速偏移 / 速度系数 / 目标转速”做成 `shoot.*` 的 `ParamSpec`，在 `Turret.updateAutoAssist()` 每帧读取 `RuntimeParams`；这类“控制回路参数”可以真正热生效，不需要重建 Action。
- **热修改边界（必须写进文档）**：
  - 轨迹类 Action 在构造/首次 `run()` 时 `build()` 出不可变轨迹；**运行中改速度/目标位姿不会改变正在走的轨迹**，只对“下一次实例化/下一个节点”生效，除非重建该 Action（`program.run` 当前就是重启）。
  - 执行器是单线程顺序队列；热更新事件应经 `ConcurrentLinkedQueue` 投递到 OpMode 主循环消费，不要在 WS 回调线程直接改状态。

### 2.3 可行性

| 项 | 结论 | 说明 |
|---|---|---|
| 类型化参数 + schema 统一 | ✅ 高可行 | 基础类在 `1e48df2` 已写好，恢复后补齐缺漏参数与测试即可 |
| 打包复合 Action 可调参 | ✅ 可行（工作量中） | 现有 `PreloadingAction` 等装饰器+复合 Action 模式已验证；需要规范“参数进实例字段” |
| 发射速度/控制回路参数热调 | ✅ 可行（已有半成品） | `HypParams.autoFireSpeedTrim`、`Turret.setAutoTrims` 已是运行时生效路径，缺的是挂到 IR 参数并暴露 |
| 运行中轨迹热改 | ⚠️ 不可行/不建议 | RR 轨迹构造时固化；强行重建会造成物理急停；定位为“下一节点生效 + 重启程序” |

---

## 3. 目标二：外部工具导入路径 → 直接导出正常自动程序

### 3.1 外部路径接口契约（建议 v1）

```json
{
  "schema": "team19725.path.v1",
  "units": "in,deg",
  "frame": "field-center",          // 场地中心为原点，x右 y上，heading 逆时针
  "start": { "x": -8.75, "y": 61.43, "headingDeg": 90.0 },
  "sampleRate": "bezier",           // 仅供编辑器预览；执行端只按语义段
  "lines": [
    { "route": "splineTo", "headingMode": "spline",
      "endPoint": { "x": -9.05, "y": -57.85, "headingDeg": 180.0 },
      "endTangentDeg": 180.0, "reversed": false,
      "waitBeforeMs": 0, "waitAfterMs": 0 }
  ]
}
```

- 执行端只认 `route × headingMode` 语义表；**不解析 `controlPoints/throughPoints`**（那是 v2 的曲线采样信息，RR 轨迹由 RR 自己拟合）。所以对外接口应当就是 **v3 线格式**。
- `turn`（原地旋转）当前 `PathEngine` 没有 `Seg` 工厂；需要补 `Seg.turn(Pose2d end)` → RR `.turnTo(...)`（或 `turnTo` 对应方法），并在契约文档中给出。
- 不支持/未知字段策略：严格报错并给出行号；`reversed` 只允许在 `splineTo × tangent` 生效（其它组合给出警告或拒绝）。

### 3.2 加载器与转换器（真正缺的那一块）

```
外部工具导出 JSON（v3）
  → PathJsonLoader.load(...)      校验 schema/字段/单位 → 规范化 PathSpec
  → 队色/帧变换（pedro→field 或 field 直通；镜像）
  → List<PathEngine.Seg>（或直接 build）
  → PathEngine.build(maxWheelVel, endWaitSec, segs[, fixedStart]) → RR Action
```

- 只需在 `PathEngine` 旁新增一个 `PathJsonLoader`（约 150~250 行，零新依赖；JSON 解析可复用已恢复的 `AutoEditor.Json` 或 Android 自带 `org.json`）。同时 `auto-editor/web/src/model/path/*`（TypeScript 版 `segs.ts/builder.ts/pose2d.ts`）已有同语义的离线预演，可做同一份 JSON 的双端校验。
- v2（仓库现存 12 个 `.pp.json`）→ v3 的转换是更麻烦的部分：v2 用 `controlPoints/throughPoints + heading.piecewiseHeading` 描述曲线，转成 `route/headingMode` 会有信息损失（尤其分段 heading/非标准插值）。**建议**：新外部导出统一 v3；旧 v2 走现有 Visualizer 生成 Java 或一次性离线迁移，不把 v2 兼容做进机器人运行时。
- `RoutinePathDataBase.useGeneratedFrameAsIs`、`PathEngine.START_SNAP_TOLERANCE_IN`、`PARK_FIXED_START_TOLERANCE_IN` 等容差/开关不能藏在 `@Config` 里当魔法：导入器输出了什么坐标系（Pedro 原点 vs 场地中心），必须在 JSON 里用 `frame` 字段声明；`PathEngine` 只接收归一化后的场均系。

### 3.3 “直接导出正常自动程序”的双出口

| 出口 | 产物 | 现状 | 建议 |
|---|---|---|---|
| 运行时解释 | `AutoProgram` JSON（含 path 引用/内联路径） | `AutoProgramOpMode` 已能解释执行；未上真机 | 作为“立即测试”的真相源；节点参数可热改（见 §2） |
| 代码固化 | `@Autonomous` Java 类 | `JavaPrinter` 在 `1e48df2`，现在被合并删除；生成的是骨架、参数内联未验证 | 恢复并补全：①生成的类可直接放进 `Auto/AutoEditor/Generated/` 编译；②Action 引用改用 master 新包名；③内联 params（`ParsedParams` 已有 `defaultAsString`）；④生成文件名 = `className(program)`，避免 OpMode 重名 |

外部工具（Pedro/MeepMeep/RR Visualizer）不应直接生成 Java OpMode；它们只产出 **JSON（路径 + 可选 AutoProgram 节点）**，由团队的 `JavaPrinter` / 运行时统一出口生成 `@Autonomous` 类或直接解释执行。这样“导出的自动程序”始终符合队内 `ActionRunner`、遥测、停泊兜底与 `@Autonomous` 注册规范。

### 3.4 可行性

| 项 | 结论 | 说明 |
|---|---|---|
| v3 JSON → PathEngine.Seg 加载器 | ✅ 高可行、低风险 | 映射表已定，纯数据转换，可单测离线预算（`actionBuilder` 无硬件副作用） |
| v3 `turn` 等缺项补齐 | ✅ 可行 | 补 `Seg` 工厂 + RR 方法映射 |
| 仓库现有 v2 `.pp.json` 运行时直读 | ⚠️ 不建议 | v2 曲线/heading 语义无法无损映射到 RR builder；保持“旧文件走 Visualizer/离线迁移” |
| 把 Pedro Pathing 库直接加进 `build.gradle` 当第二执行器 | ❌ 不推荐 | 无现成依赖；需与 RR 共享底盘/定位会冲突；APK 体积与 Android 兼容性风险。**只需文件级契约，不需要库级集成** |
| JSON → 正常 `@Autonomous` Java | ✅ 可行（工作量中） | `JavaPrinter` 已存在，当前被删 + 只到骨架；恢复后以“生成→编译→真机跑通”为验收 |
| 运行时路径热改 | ⚠️ 限制 | 同 §2：修改只对下一次构建/下一个节点生效 |

---

## 4. 目标三（后续）：绕过 Driver Station 与手柄选点

与本轮接口统一的关系：`AutoProgramOpMode` 当前继承 `LinearOpMode`（`AutoProgramOpMode.java:55`），这正是后续 Dashboard/WebSocket 绕过 Driver Station 启动、注入虚拟手柄的合适载体；接口统一时只需保证：

- 启动/重启入口（`program.run`、`program.setMain`）与执行逻辑解耦，未来可由 `OpModeManagerImpl` 驱动，而不依赖 `gamepad1`/`OpMode` 生命周期外的东西；
- 手柄选点产生的是标准 `AutoProgram` JSON 的 `motion.*` 节点（`target` pose 参数），不引入私有格式；
- 运行状态通过现有 `auto.*` 遥测键与 `fieldOverlay` 发布，Dashboard/自研前端读取同一份数据。

这部分的具体协议与风险（FtcDashboard 0.5.1 的 Gamepad View、虚拟手柄注入限制等）见上一轮调研结论，不在此重复。

---

## 5. 统一接口总表（External Contract Summary）

| # | 契约 | 位置/载体 | 生产方 → 消费方 | 版本化 |
|---|---|---|---|---|
| 1 | Action 执行接口 | `com.acmerobotics.roadrunner.Action`（`run(TelemetryPacket):boolean`, `preview(Canvas)`） | 团队 Action 类 → `ActionRunner` | RR 1.0.1 |
| 2 | Action 元数据（函数接口） | `AutoActionRegistry.toJson()`：`{version:1, generatedAt, categories[], actions[]}` | 机器人端注册表 → 前端 Palette / 外部生成器 | `version:1` |
| 3 | 参数 schema | `ParamSpec.toJson()`：`{key,label,type,default,unit,min,max,group,required,...}` | Registry → 前端参数面板 / 外部工具 | 随 #2 |
| 4 | 参数值/表达式 | `params: Map<String,String>`；`=expr` 走 `Expr`；`ParsedParams.of(spec, raw, signals, prev)` | IR/外部工具 → 解释器/JavaPrinter | IR v1 |
| 5 | 程序 IR | `AutoProgram` JSON：`version,name,teamColor,notes,globals,nodes[],allyZones[]` | 编辑器/外部工具 → `AutoProgramOpMode`/`JavaPrinter` | `CURRENT_VERSION=1`（建议加 `schemaVersion`） |
| 6 | 流程边 | `Edge {to, kind: ON_DONE|TIMEOUT|GATE, ms?, guard?}`，OR 语义 | 同上 | IR v1 |
| 7 | 路径文件 | `team19725.path.v1`（即 v3 语义：`start + lines[{route, headingMode, endPoint{x,y,headingDeg}, endTangentDeg?, reversed?, waitBeforeMs?, waitAfterMs?}]`） | Pedro/MeepMeep/RR Visualizer/编辑器 → `PathJsonLoader` | `schema` 字段 |
| 8 | 路径执行 | `PathEngine.build(maxWheelVel, endWaitSec, List<Seg>[, Pose2d fixedStart])`；`Seg.splineTo/strafeTo`；`toFieldFrame` | `PathJsonLoader`/手写 `*PathJsonData` → `PathEngine` → RR Action | 代码内 |
| 9 | 机器人通信 | WS `auto-editor`（8081）：信封 `{namespace,type,payload}`；类型含 `hello/welcome/telemetry/program.save/load/list/run/setMain/exportJava`；静态页 8080 `/auto/` | 浏览器/工具 ↔ 机器人端 | 协议 v1 |
| 10 | 落盘程序 | `auto_program.json`（主程序）、`auto_programs/<name>.json` | `ProgramStore` ↔ `AutoProgramOpMode` | 同 #5 |
| 11 | Java 导出 | `program.exportJava` → `program.java {source}`；产物 `@Autonomous` `LinearOpMode` 骨架 | `JavaPrinter` → 开发者/脚本放入 `Auto/AutoEditor/Generated` | 生成器 |
| 12 | 全局标定量 | `@Config` 类静态字段（`HypParams`、`Shooter`、`Turret`、`YawController` 等） | FtcDashboard/`@Config` ↔ 控制回路 | 不作为节点 schema |

---

## 6. 风险与分阶段实施建议

| 阶段 | 内容 | 验收标准 | 粗估 |
|---|---|---|---|
| P0 | 从 `1e48df2` 恢复被合并删除的 13 个 AutoEditor 文件 + 62 个 auto-editor 文件；把 import 从 `AutoFullFeatured.AutoActions` 迁到 `Auto.Action.Move/Score` 等；修构造签名 | `:TeamCode:compileDebugJavaWithJavac` 通过；`AutoEditorRegistryTest` 通过 | 0.5~1 天 |
| P1 | 接口收口 v1：冻结 #2/#3/#5 的 JSON schema；补齐缺失 `ParamSpec`（如 `waypoints`、`maxWheelVel`）；把 `AutoCycleAction.includeAim` 等 static 参数实例化；加 `RuntimeParams`/`ParamSource` 契约与 `hot` 标记；导出 JSON schema 文档与示例到 `docs/` | 注册表 `toJson()` 输出可被独立校验器验证；前端/外部工具仅凭 JSON 能渲染全部参数；无 static 工厂副作用 | 2~3 天 |
| P2 | `PathJsonLoader`（v3 JSON → Seg → RR Action），补 `turn`；新增单测：同一 JSON 在 PC 端 TS 预演与 Java 端预算时长/轨迹一致 | 给定 3 条样例路径（直线/样条/转向+等待），Java 与 TS 产出段序列与坐标一致 | 2~3 天 |
| P3 | 路径/程序导出闭环：修 `JavaPrinter` 到可编译；提供 `exportJava → 写入 Generated → 编译` 脚本或说明；确保生成的 OpMode 可在 Driver Station/OpMode 列表出现 | 生成的 `@Autonomous` 类 `gradle compile` 通过，能在真机 init/run（先空跑/低速） | 1~2 天 |
| P4 | 热更新语义：`program.run` 热重启、`RuntimeParams` 每帧读取、发射调速参数化（`autoFireSpeedTrim`/`speedModel` 经 IR 暴露） | 运行中经 WS 修改控制回路参数，Telemetry 可见目标转速变化；修改轨迹参数不影响在途轨迹并明确提示 | 2~4 天 |
| P5 | （后续）DS 绕过、虚拟手柄选点 | 见上一轮报告 | — |

**主要风险**：①P0 合并丢失文件如不先修，后续一切改动都无基线；②`JavaPrinter` 一生成代码就要跟进 master 重构后的包名/构造，生成器与 Action 类存在耦合（用注册表 `impl` + 模板，加编译单测兜底）；③“v2 `.pp.json` 无损转 v3”做不到，必须明确对外只承诺 v3 子集；④热改参数的线程安全与“构造时固化”不可忽视，需在 `CONTRACT` 里写死生效时机。

---

## 7. 需拍板的 4 个问题（附建议）

1. **外部路径格式**：只承诺 v3 语义（新导出统一），还是必须兼容仓库现有 12 个 v2 `.pp.json`？→ 建议只承诺 v3，v2 走一次性离线迁移。
2. **坐标系**：外部导出是 Pedro 帧（左下原点）还是场地中心帧？→ 建议契约强制声明 `frame`，由 loader 归一化；机器人内部只认场地中心帧。
3. **热改生效语义**：控制回路参数（转速/trim）立即生效；轨迹/目标位姿/节点结构“下一个节点生效，必要时 `program.run` 重启”，是否接受？→ 建议接受并在 UI 明示。
4. **代码导出模板**：生成“完全内联的字面量直写 Action 序列”还是“内嵌 IR + 通用解释器”的 `@Autonomous`？→ 建议前者（真正的正常自动程序、脱离 AutoEditor 运行时），同时保留 IR JSON 作为编辑/测试真相源。
