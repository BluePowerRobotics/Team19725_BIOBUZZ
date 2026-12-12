# 初步实践计划（Auto Editor）

> 配套文档：[README.md](README.md)（设计草案）
> 分支：`auto-editor`（基点 `origin/yycsb` @ `54bcd34`）

---

## 0. 计划编制原则

1. **P0 先杀掉最大的不确定性。** R1（8081 原生 WebSocket 能否注册自定义 namespace）没验证，后面所有设计都可能作废。所以它必须排第一，工作量控制在半天。
2. **P1 先打通端到端最小闭环。** "一个 JSON 文件 → 机器人跑起来" 比任何 UI 都重要。UI 是放大器，闭环是引擎。引擎不通，UI 做得多漂亮都是空转。
3. **每一步都有"可验收物"**，不是"做了某事"，是"能演示某现象"。
4. **前端 UI 放在后面。** 理由：UI 的技术未知（时间轴选型，见 README §8.3）最多，而它又最不影响其它模块的正确性。先用最丑的界面（textarea 贴 JSON）验证语义，再换好界面。
5. **每阶段结束回写 `FTC_Format.md`。** 文档不是收尾工作，是阶段产物。

---

## 阶段表总览

| 阶段 | 目标 | 依赖 | 粗估 | 验收物 |
|---|---|---|---|---|
| **P0** | 通道可行性验证 | 无 | 0.5 天 | 浏览器能连上自定义 namespace 并回显 |
| **P1** | JSON IR → 机器人执行闭环 | P0 | 3~4 天 | 贴 JSON → 机器人跑完一条轨迹 |
| **P2** | Action Registry（元数据 + 参数） | P1 | 3~4 天 | 注册表能列出 22 个 action，且测试防漏 |
| **P3** | 时间轴/状态机编辑器 UI | P2 | 2~3 周 | 拖拽生成 IR，导出 JSON 能被执行 |
| **P4** | 标准遥测 + ftcformat 增补 | P1 | 2~3 天 | 10 键规范落地，现有 OpMode 全适配 |
| **P5** | 状态展示器（Field + 状态机 + trace 回放） | P4 | 1~1.5 周 | 实时显示状态与路径，可拖轴回放 |
| **P6** | 位姿标定器 | P1 | 3~4 天 | 摇杆跑一圈 → 导出 Pose2d 链 → 生成器可用 |
| **P7** | 队友泳道 + 防撞 | P4+P5 | 3~4 天 | ally 泳道与 `AutoParams.AllyZone` 双向同步 |
| **P8** | 复现 `AutoRed` 行为（回归） | P1~P5 | 3~4 天 | IR 版与手写版 trace 对比在阈值内 |

**关键路径**：P0 → P1 → P2 →（P3 与 P4/P5 并行）。

---

## P0 · 通道可行性验证（0.5 天，**最先做**）

**目的**：确认方案 A（8080 静态 + 8081 原生 WS）成立。若不成立，立刻切方案 B（自建 `NanoWSD(8010)`）。

**步骤**
1. 新建 `TeamCode/.../Auto/AutoEditor/Server/AutoEditorNamespaceHandler.java`，最小实现：namespace `"auto-editor"`，一个消息类型 `"echo"`，收到即 `broadcastToNamespace` 原样回送。
2. 新建 `Auto/AutoEditor/Server/AutoEditorAttachment.java`：
   ```java
   @WebHandlerRegistrar
   public static void attach(Context context, WebHandlerManager manager) {
       manager.getWebServer().getWebSocketManager()
              .registerNamespaceHandler(new AutoEditorNamespaceHandler("auto-editor"));
       manager.register("/auto", new StaticAssetHandler(..., "auto/index.html"));
   }
   ```
3. 在机器人上运行任意 OpMode（让钩子被调用），浏览器 console 直连 `ws://<robot-ip>:8081` 发 `echo`。
4. 同时验证 8080 `/auto` 能返回一个 hello 页面。

**验收**：浏览器收到回显 + `/auto` 返回页面。

**失败预案**：若 `registerNamespaceHandler` 抛 `IllegalArgumentException`（namespace 保留/已注册）或 SDK 未对外开放，改方案 B：`new NanoWSD(8010)`。`nanohttpd-websocket:2.3.1` 已在 classpath（dashboard 传递依赖），不需要改 Gradle。

**同时验证 R2**：`onMessage` 的调用线程。打一行 `Thread.currentThread().getName()`，确认是否主线程。这决定 P1 的线程模型。

---

## P1 · JSON IR → 机器人执行闭环（3~4 天）

**目的**：不做任何 UI，用文件 + 一个丑界面，打通"程序 → 执行"。

**步骤**
1. `AutoProgram.java`：IR 数据模型（README §3.2 的 schema），Gson 序列化。字段：`version / name / teamColor / nodes[] / globals`。节点 `id / action / params(Map) / t{start,dur} / out[]`。
2. `ParsedParams.java`：`Map<String,Object>` → 按 `ActionSpec` 定义解析为强类型（`Pose2d` / `double` / `boolean` / `Sweeper` 等）。第一版**只支持字面量**，表达式留到 P2。
3. `AutoProgramOpMode.java`：`@Autonomous(name="AutoProgram", group="AutoEditor")`，`init` 里从 `getSettingsFile("auto_program.json")` 读 IR，主循环：
   ```
   RobotPosition.getInstance().update();
   switch (当前节点) {
     case 投递: actionRunner.add(spec.factory(params)); 转到 等待
     case 等待: if (!actionRunner.isBusy()) 沿默认边跳下一节点;
   }
   actionRunner.update();
   ```
   **必须处理**：`remaining <= PARK_TIME_THRESHOLD_MS` 兜底 → 直接投 `ParkInZoneAction`（沿用 `AutoRed.startParking`）。
4. `AutoEditorServer`：WS 收 `{"type":"program.save","program":{...}}` → 写 `auto_program.json` + `sync()`；收 `{"type":"program.run"}` → 触发重载（下一局 init 生效）。
5. 前端第一版：一个 textarea + 保存/运行按钮（复用 `dashboard-client` 的 vite 脚手架，改 `base:'/auto/'`）。

**验收**：手工写一份 3 节点 IR（`shoot.autoAim` → `drive.gotoPose` → `park`），贴进去，按启动，机器人执行完毕。

**风险**：Action 构造依赖 `RobotPosition.getInstance()` 的**当前位姿**（`RoutineMoveAction` 构造时就 `getPose2d()` 取起点）。所以**节点投递必须发生在机器人已到达该节点起点之后**，不能在 init 里一次性全部构造。这正是 README §7 R7（每次投递都新建实例）的现实理由。若遇到"计划位姿与实际位姿不符"，用 `DeferredAction` 包装移动段。

---

## P2 · Action Registry（3~4 天）

**目的**：让 22 个现有 action 变成"可拖拽、可配参、可算时长"的元数据。

**步骤**
1. `ActionSpec`：`id / displayName / category / durationModel / params / factory / requiredSignals`。
2. `AutoActionRegistry`：先注册 `AutoActions` 20 个 + `AutoRoutine` 的 `RoutineMoveAction` / `SweepMoveAction`。**逐个登记真实构造签名**（README §3.1 样本）。这一步是纯体力活，但它是整个项目的"函数接口表"，值得花时间。
3. `DurationModel`：`FIXED(ms)` / `ESTIMATED(fn)` / `UNKNOWN`。`ESTIMATED` 的实现里用 `drive.actionBuilder(start, maxWheelVel)` 构造轨迹取 `duration()`（纯数学，不动硬件）——**注意用假起点**，真实的起点位姿只有轨道执行时才知道。
4. 参数类型：`number / bool / pose / enum / expression`。支持 `leadMs` / `settleMs` 两个标准参数（README §3.3a）。
5. `AutoActionRegistryTest`（JUnit）：用反射扫 `Auto/AutoFullFeatured/AutoActions/` 与 `Auto/AutoRoutine/` 下所有 `implements Action` 的类，断言每个都在注册表里有条目。**这是唯一能防"加了新 action 但编辑器看不到"的机制。**
6. 注册表 → JSON schema 导出：`GET /auto/actions.json` 或 WS `registry.list`，前端用它渲染调色板。

**验收**：前端能拉到 22 个 action 的完整元数据（名称、参数、默认值、时长模型），且新增一个未注册 action 时测试变红。

---

## P3 · 时间轴 / 状态机编辑器 UI（2~3 周，**前端最重**）

**目的**：把 IR 编辑变成可视化拖拽。

**先做技术选型实验（2 天，否则后面全白干）**：横向时间轴 + 跨泳道节点 + 拖拽改时长 + 连线（gate/timeout 边）+ 缩放。
- 候选 A：`dnd-kit` + CSS 定位（拖拽成熟，连线要自画 SVG）
- 候选 B：全 SVG/Canvas 自绘（连线自由，拖拽要自己写命中测试）
- 候选 C：`react-flow`（节点图直接支持，但时间轴对齐要额外约束）
**倾向 C 或 A+SVG 混合**：`react-flow` 的节点图语义天然匹配状态机，时间轴约束用"节点 x 坐标吸附到 grid"实现。**建议先花 2 天各做一个 30 行 demo 比较，不要凭感觉选。**

**功能顺序（每步可独立演示）**
1. 只读渲染：IR → 时间轴 + 泳道（无交互）。**这一步同时是 P8 的可视化基础。**
2. 拖入调色板（从 Registry 拉）。节点吸附网格，宽度 = `DurationModel`。
3. 参数面板（由 `ActionSpec.params` 驱动渲染，类型化控件）。
4. 拖拽改时长 / 拖拽排序 / 删除。
5. gate 边与 timeout 边（画弧 + 条件编辑器，信号白名单来自标准遥测键）。
6. 表达式求值器（`@prev.*` + 四则 + min/max/abs/clamp），带失败高亮。
7. 多程序管理（`auto_programs/*.json` 列表、重命名、复制、导入导出）。
8. "余量条"：`30000 - Σ nominal`，实时显示超时预警（红色）。

**验收**：全程鼠标操作生成一份与 `AutoRed` 等价的 IR，导出 JSON，交给 `AutoProgramOpMode` 能跑。

---

## P4 · 标准遥测 + ftcformat 增补（2~3 天，可与 P3 并行）

**步骤**
1. `utility/AutoTelemetryPublisher`：`publish(Telemetry, ...)` 一次写齐 README §3.6 的 10 个键。
2. 现有 12 个 AutoFullFeatured OpMode：在 `telemetry()` 末尾加一行调用。**只加一行，不动逻辑。**
3. 7 个 AutoRoutine + 8 个 AutoTest：同样处理（AutoTest 是"每帧只发一个 packet"的既有约束，注意别破坏）。
4. `FTC_Format.md` 新增 `### 10 自动阶段遥测与状态机显示规范`（README §3.6 的四小节）。
5. `Auto/README.md` 补状态表 + 维护约定加一条"新增自动 OpMode 必须调用 `AutoTelemetryPublisher`"。

**验收**：随便跑一个现有自动程序，展示器（此时还没做，用 dashboard 看一眼）能看到 10 个标准键。

---

## P5 · 状态展示器（1~1.5 周）

**步骤**
1. 抄 `dashboard-client/src/components/views/FieldView/FieldView.jsx` + `Field.js` + `AutoFitCanvas`。**核心只有三行**（`field.ops` 打底 + `fieldOverlay.ops` 叠加，空则跳过）。
2. 状态机视图：订阅 `auto.state` / `auto.node.id`，高亮当前节点、灰化已过节点、显示预算剩余。
3. **trace 录制与回放**（README §3.4-4）：新增 `Auto/utility/TraceRecorder`，每帧（可降到 20Hz）采样 `{ms, x, y, heading, nodeId}`，存 `auto_traces/<programHash>.json`。拖动时间轴 = 查表 + 线性插值。**明确这不是仿真，是回放。**
4. 队列可视化：`auto.queue` 显示待执行序列。
5. 防撞提示：`auto.inForbidden` 为真时 field 上高亮禁区 + 红色警告条。

**验收**：跑一次自动，回放时拖时间轴，机器人图标沿线移动，状态框跟着变。

---

## P6 · 位姿标定器（3~4 天）

**步骤**
1. `OpModes/Tuning/AutoCalibOpMode.java`：`LinearOpMode`，`init` 里 `RobotPosition.RobotPositioninit(...)` + `ResetPoseTo(基准点)`；主循环 `RobotPosition.update()` + `chassis.update(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x)` + `recorder.sample()`。
2. `utility/PoseRecorder`：50Hz 采样 `(t, x, y, heading)`；`exportRdp(tol=0.75in)` 用 Ramer–Douglas–Peucker 抽稀；输出 `Pose2d[]`。
3. 手柄按键：`A` 开始/暂停采样、`B` 打一个"锚点"、`X` 撤销上一个锚点、`Y` 导出。
4. **锚点模式**（README §3.5，唯一有真值的路径）：推到已知场地标记 → 按 `B` → 若 `VisionLocalizer` 当下有可信测量则 `ResetPoseTo(视觉值)`，否则记一条"需人工核对"的警告。
5. 导出直连生成器：WS 推 `{"type":"calib.result","poses":[...]}` → 前端一键变成 `drive.gotoPose` 链或一条自定义轨迹节点。

**验收**：摇杆跑一圈取球路线 → 导出 → 生成器里出现一条对应轨迹 → 执行后位置大致重合（误差标定出来，别写成"准确"）。

---

## P7 · 队友泳道 + 防撞（3~4 天）

**步骤**
1. ally 泳道渲染 `AutoParams.ALLY_ZONE_1..5`（5 个 `AllyZone`：`name / startMs / endMs / ConvexPolygon area`）。
2. 编辑时间窗 + 矩形 → WS 推回机器人 → 写 `ally_zones` 覆盖文件 → `AutoParams` 启动时读覆盖（**需要一个 `AutoParams` 的加载钩子，目前它是纯 static 常量**）。
3. 展示器画"队友推定位姿"：按 ally 泳道当前生效区域的中心/入口点插值，**UI 明确标注"推定"**。
4. 与 `AutoRed` 现有的 `firstConflictingZone` / `nearestSafePose` 逻辑对接验证。

**验收**：改 ally 时间窗后，`AutoRed` 的 `In Forbidden` 遥测按预期变化。

---

## P8 · 复现 AutoRed（回归验证，3~4 天）

**目的**：这是**设计是否正确的金标准**。IR 若能复现 `AutoRed`，说明表达力足够。

**步骤**
1. 手工用 IR 描述 `AutoRed` 的 8 状态 + `CYCLES` 循环 + 停车兜底。
2. 同场地分别跑手写 `AutoRed` 与 IR 版，各录 trace。
3. 对比：shots 数、cycles 数、关键时间点偏移、末端位姿偏差。
4. 把对比结果写成 `auto-editor/docs/parity.md`。**允许差异**（轨迹预算 vs 实测），但要列出差异来源。

**验收**：shots/cycles 一致，末端位姿偏差在可解释范围内。

---

## 里程碑与交付

| 里程碑 | 内容 | 可演示 |
|---|---|---|
| **M0** | P0 完成 | 浏览器连上机器人自定义 WS |
| **M1**（关键） | P1+P2 完成 | 贴 JSON 能跑；注册表 22 个 action |
| **M2** | P3 完成 | 拖拽生成程序 |
| **M3** | P4+P5 完成 | 实时状态 + 回放 |
| **M4** | P6+P7 完成 | 标定 + 防撞 |
| **M5** | P8 完成 | IR 版复现 AutoRed |

**如果时间极紧，只做 M0 + M1 + P4 的遥测部分**：这三块合起来就已经有实用价值（JSON 编排 + 标准遥测），UI 可以先用 textarea 顶着。

---

## 每阶段必须回写的文档

- `auto-editor/README.md`：设计变更同步（尤其 §5 的 Q1~Q8 有答案之后）
- `FTC_Format.md`：`### 10 自动阶段遥测与状态机显示规范`（P4）
- `Auto/README.md`：状态表 + 维护约定（P4）
- `Auto/AutoFullFeatured/AutoActions/Actions.md`：每个 action 的 `ActionSpec` 元数据列（P2 之后，构造参数列升级为 schema 引用）
- `auto-editor/docs/ir-schema.md`：IR 的权威 schema（P1 定稿，P3 可能修订）

---

## 立即可开始的三个动作

1. **验证 P0**（半天）：写 20 行 `AutoEditorNamespaceHandler` + `@WebHandlerRegistrar`，用浏览器 `new WebSocket('ws://<ip>:8081')` 试。**这一步结果决定方案 A/B。**
2. **拍板 README §5 的 Q1、Q2、Q7**。这三个定不下来，P1 无法开工（Q7 尤其：队友位姿口径影响 IR 是否要留 ally 字段）。
3. **P2 的体力活可以立刻并行开始**：把 22 个 action 的构造签名抄成 `ActionSpec`。它不依赖任何前置决策。
