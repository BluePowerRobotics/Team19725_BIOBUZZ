# AutoEditor 新项目实施计划书

| 项 | 内容 |
|---|---|
| 项目 | AutoEditor v2（AE2） |
| 文档版本 | v1.0（2026-12-30） |
| 文档状态 | 待评审；通过后作为排期、接口冻结与验收基线 |
| 制定依据 | [新项目目标书](./new-project-charter.md)、[接口统一可行性报告](./interface-unification-feasibility.md)、用户关于重构策略/路径契约/部署形态/首期范围的决策 |
| 计划周期 | 自 T0 起约 9 周（按 2 名开发者可并行估算；见 §2.3） |

## 1. 实施原则与总体路线

### 1.1 实施原则

1. **契约先行**：先冻结程序 JSON、参数语义、路径消费范围、通信协议与验收样例，再写实现；接口变更走变更记录。
2. **一条链、两出口**：同一份程序 IR 驱动 JSON 运行时与 Java 导出；同一份 Action 描述驱动前端、运行时和导出，不允许三处各写一份。
3. **黑盒嵌入、文件直通**：首期不修改可视化器内部；以它导出的 `.pp.json` 为唯一路径输入，网站负责导入、校验、打包进程序。
4. **先垂直切片、后横向扩充**：先用黄金路径所需的少量动作/面板打通“路径 → 程序 → 运行 → 调参 → 选点 → 导出”，再按同一模板增加动作和界面细节。
5. **高风险先做 spike**：Dashboard 0.6.0/手柄注入、iframe 资源路径、SDK 8081 WS 编码三件事在第一周用最小实验定论，不让它们到后期才爆雷。
6. **安全与真机分离**：所有直接测试先在 Mock/垫高/低速验证；任何在线修改都有明确生效边界和失效保护。

### 1.2 总体里程碑

| 里程碑 | 时间点 | 目标 | 退出条件（可演示/可复现） |
|---|---|---|---|
| M0 契约与基线 | 第 1 周末 | 新系统能独立编译；接口冻结；高风险 spike 有结论 | 构建绿；`AutoProgram v1`、`ParamSpec`、路径契约、WS 协议文本和样例入库；三项 spike 报告与结论；旧 AutoEditor 已从编译源集隔离 |
| M1 核心内核 | 第 4 周末 | JSON 程序能在 JVM/真机跑起来；路径能加载为 RR Action | IR 校验/执行测试通过；`PathJsonLoader` golden 样例通过；`AutoProgramOpMode` 可运行演示程序；`JavaPrinter` 生成代码编译通过 |
| M2 网站与双形态 | 第 6 周末 | 新网站可编辑、可导入路径、可离线/联机切换；可视化器已嵌入 | 离线 Mock 下完成程序 CRUD 与路径导入；浏览器打开可视化器并导入其 `.pp.json`；机器人 8080 `/auto/` 页面可加载、8081 WS 可连通 |
| M3 直接测试闭环 | 第 8 周末 | 免 DS 控制、手柄输入、调参、选点全部打通 | 无 DS 列出/启停 OpMode；手柄驱动测试 OpMode 且断流归零；`@Config` 与 `RuntimeParams` 调参生效时机符合声明；手柄选点写回程序 |
| M4 真机硬化与验收 | 第 9 周末 | 黄金路径真机跑通，文档与交付完成 | S1–S8 验收全部有记录；已知限制与回退方案成文；代码/文档/样例交付 |

### 1.3 排期与工作量估算

| 工作包 | 主要产出 | 估算人日 |
|---|---|---|
| W1 契约、基线与 spike | schema/协议/样例、编译基线、spike 报告 | 4–6 |
| W2 核心运行时与动作适配 | IR 校验/执行、参数、Action 注册与运行时 | 10–13 |
| W3 路径接入 | `PathJsonLoader`、RR 构建、golden 样例 | 4–6 |
| W4 Java 导出 | `JavaPrinter`、编译门禁、一致性测试 | 4–5 |
| W5 网站前端重写 | 新 Web 应用、状态模型、Mock/真机传输、各面板 | 12–16 |
| W6 可视化器嵌入与部署 | iframe 路由、资源路径、文件导入流程、构建/托管脚本 | 3–5 |
| W7 直接测试与热调参 | OpMode 控制面板、手柄注入、参数面板、PickPoseOpMode | 8–11 |
| W8 测试、验收与文档 | 测试矩阵、真机验证、使用/排障文档、验收记录 | 5–7 |
| **合计** | | **50–69 人日** |

**排期假设**：2 名开发者并行（后端/运行时 1 名、前端/集成 1 名，可互相支援），约 9 周达到 M4；若只有 1 人，日历工期约为表中 1.6–1.9 倍。估算在 M0 结束后按 spike 结果校准一次；M0 未通过不进入 W2 的大规模实现。上面的周次是相对 T0 的建议节奏，不是对外承诺日期。

## 2. 工作分解（WBS）

### W1 契约、基线与高风险 spike（第 1 周，4–6 人日）

**任务**

1. **建立可编译基线**：确认新分支；把当前不能编译的旧 `AutoEditor` 入口（含仍在 import 已移走 `AutoFullFeatured.*` 的注册表/OpMode）移出编译源集或暂时隔离；旧代码如需参考仅从历史提交只读查用，新包禁止 import 旧 AutoEditor。保留 master 的 Road Runner Action、底盘/硬件和路径引擎。
2. **建立新包骨架**：建议新代码放独立命名空间（如 `Auto/Studio/` 下分 `ir/`、`params/`、`registry/`、`runtime/`、`path/`、`codegen/`、`server/`），并添加最小构建与测试入口。命名可在评审时调整，但必须与旧 AutoEditor 边界清晰。
3. **冻结程序契约文档**：写 `AutoProgram` JSON `v1`、`ParamSpec`、`ActionDescriptor`、`Edge/表达式子集`、`poses` 说明；准备 3 份合法样例（最小程序、带路径与参数程序、带条件/超时边程序）和等价非法样例（缺字段、坏引用、越界、未声明参数、循环边、未知 action）。
4. **冻结路径消费契约**：按 §4.4 列表确定哪些 `.pp.json` 字段进入执行语义、哪些忽略、坐标/单位边界及拒绝规则；制作覆盖各路线/heading/`reversed`/切线/等待/复合段的 fixture 清单。
5. **冻结 WS 协议 v1**：明确 `/auto/` 静态资源挂载方式、8081 `auto-editor` 命名空间消息类别与 payload 版本；明确与 FtcDashboard 8000 通道的分工。
6. **Spike A — Dashboard 直接测试**：在分支验证升级 `com.acmerobotics.dashboard:dashboard:0.6.0` 与当前工程/SDK 的兼容性；用最小 LinearOpMode 验证无 DS 时 `INIT_OP_MODE/START_OP_MODE/STOP_OP_MODE`、`RECEIVE_OP_MODE_LIST/ROBOT_STATUS`、`RECEIVE_GAMEPAD_STATE` 心跳与 500 ms 看门狗、Gamepad View 虚拟手柄/键盘输入。若 0.6.0 不可用或注入不稳定，验证自建客户端直发同一协议的兜底路径并形成结论。
7. **Spike B — iframe 挂载**：在机器人 `/auto/` 与 PC 本地分别验证现有 `RR-Visualizer-Standalone` 的加载；确认根绝对资源路径（如 `/fields/*`）、相对 `./assets`、manifest、`sw.js` 行为；确定最终托管路径/映射策略，并验证“导出 `.pp.json` → 宿主选择文件”链路。
8. **Spike C — 8081 原生 WS**：注册 echo/最小命名空间，浏览器与机器人端互发一条消息，确认 `FtcWebSocketMessage` 线上 payload 编码（是否 Base64/转义）与线程回调模型，锁定唯一前端实现，不再保留猜测式双路兼容。若 SDK WebSocket 不可用，启用备选：自建 NanoWSD 8010（与 Dashboard 8000、SDK 8080 分离）。

**输出与 DoD**：编译绿；契约文档、样例文件、fixture 清单、spike 结论与选型决定；新包空实现可构建；W2/W3/W5 可据此开工。

### W2 核心运行时与动作适配（第 2–4 周，10–13 人日）

**任务**

1. **IR 模型、解析与校验**：实现 `AutoProgramV1` 解析与语义校验；错误携带 JSON 路径/节点 ID/参数名；未知 schema/action 必须有明确错误。
2. **表达式与参数解析**：实现字面量、`$param` 引用、算术/比较/布尔子集（最终语法见 W1）；提供共享求值语义，供运行时与 `JavaPrinter` 各自实现但用同一组测试用例校核。
3. **参数系统**：`ParamSpec`、`ParamValues`、`RuntimeParams`；支持 `live`、`nextNode`、`restart` 三种生效时机；参数越界、未知参数、类型错误给出明确错误或拒绝。
4. **Action 描述与注册表**：重写注册表，以 `ActionDescriptor` 表达 id/标题/分类/参数/事件；禁止 Action 通过未声明 static 字段改变参与自动程序的行为；需要可调必须提升为 `ParamSpec`。
5. **Action 适配层**：将黄金路径所需现有 Road Runner Action（移动/路径、发射相关、吸取、对齐/姿态等）包装为新接口；工厂只负责在节点开始/构建时读取已解析参数并生成 RR `Action`，不得写 static 副作用；长时机构动作通过 `RuntimeParams` 每周期读 `live` 参数。
6. **程序执行器与 OpMode**：实现确定性的节点调度（顺序、`ON_DONE`、`ON_TIMEOUT`、条件边），支持循环/跳转但校验必须允许且无非法回边；驱动 RR `Action`、处理超时/异常/取消、结束或异常时确保机构进入安全态；`AutoProgramOpMode` 继承 `LinearOpMode`，负责 Init/Running/完成与结构化状态上报；收到新程序版本时先完整校验，失败保留旧程序并报错，成功按重启语义切换。
7. **测试**：JVM 单测覆盖校验、表达式、参数应用时机、分支/超时/取消、热切换拒绝非法版本；用假 Action 验证调度，再以轻量集成测试验证真实 Action 工厂。

**输出与 DoD**：一个演示程序 JSON 可被解析并在真机/台架执行；单元测试覆盖上述语义；新代码不依赖旧 AutoEditor。

### W3 路径接入（第 2–4 周，4–6 人日）

**任务**

1. **`PathJsonLoader`**：解析 `.pp.json` 顶层文档，按版本、`startPoint`、`lines`/`sequence`、`route`、`headingMode`、`endPoint`、`beginTangentDeg`/`endTangentDeg`、`reversed`、等待字段、`compound` 规则校验和归一化；错误带字段/段索引。
2. **语义对齐**：以可视化器 v3.0.0 实际导出实现为权威，保证同一文档生成的 RR 路径构建动作序列与可视化器导出的 RR Java 等价；路线类型覆盖 `strafeTo`、`splineTo`、`lineToX`、`lineToY`、`turn`，heading 模式覆盖 `tangent`、`constant`、`linear`、`spline` 及已知可选修饰。
3. **坐标与单位边界**：x/y 采用可视化器契约单位（in），角度为 deg；与机器人定位/底盘坐标系的换算只发生在 loader 边界一次，方向/角度规范化与场地中心/角落原点差异用单元测试锁定；不允许在动作或前端重复转换。
4. **执行顺序与等待**：按可视化器对 `waitBeforeMs`/`waitAfterMs`、`sequence`、`compound` 的语义生成等待与路径动作；对 `shapes`、`fieldPoints`、`robot` 预览参数等非执行字段忽略并记录在契约中。
5. **错误策略**：v2 文件、未知主版本、未知 route/headingMode、缺失/NaN/非法位姿、无法解析的复合/顺序结构必须拒绝并给出可读错误；不得静默降级为近似路径。
6. **Golden 测试**：为每类语义准备手工确认的 `.pp.json` fixture，断言 loader 生成的 RR 调用/轨迹参数与可视化器导出的 RR Java 行为一致；至少 3 份有代表性的完整路径进入验收样例集。

**输出与 DoD**：`PathJsonLoader` 单测与 golden 测试通过；程序 IR 可内嵌路径文档并解析；前端可展示校验错误；样例路径可在台架/低速执行。

### W4 Java 导出（第 3–4 周，4–5 人日）

**任务**

1. 实现基于 `AutoProgramV1` 的 `JavaPrinter`：生成独立、可编译、可读的 `@Autonomous` OpMode 类；类名/包名/团队名/article 可配置。
2. 将节点图编译为 Java 控制流（顺序、`ON_DONE`、`ON_TIMEOUT`、条件表达式）；将 `ParamValues`/默认值内联为常量；将内嵌路径通过 RR 路径构建代码内联，不依赖机器人端 JSON 文件。
3. 与解释运行时共用同一 Action 目录与参数语义说明；导出口不包含 `live`/`nextNode`/`restart` 热改能力（生成后参数固定，改值需重新生成并安装）。
4. **编译门禁**：提供本地脚本/测试：把生成的 Java 放入指定生成源码目录后执行工程编译任务，必须通过；样例至少覆盖最小程序、带参数/路径程序、带条件/超时程序。生成文件命名与存放位置不覆盖手写文件，便于删除重建。
5. 说明导出代码与手写 `@Autonomous` 的差异和限制（例如表达式支持子集、生成代码只读等）。

**输出与 DoD**：黄金路径程序能导出 Java 并通过编译；生成类出现在 OpMode 列表；与解释执行有一致性验证样例。

### W5 网站前端重写（第 3–6 周，12–16 人日）

**任务**

1. **前端架构**：沿用团队熟悉的 React + TypeScript + Vite 方向重写，不迁移旧 UI 代码；单一状态模型（程序 IR、选中节点、参数覆盖、校验结果、连接状态），界面不直接拼接协议帧。
2. **传输抽象**：同一套界面支持 `MockTransport`（完全离线、内置演示数据）与 `RobotTransport`（8081 `auto-editor` WS）；FtcDashboard 8000 控制通道单独封装为 `DirectTestClient`。切换连接不影响编辑状态。
3. **核心编辑界面**：动作面板（由 ActionDescriptor 自动生成列表，不在前端硬编码参数表单）、程序节点列表/图形与选中态、参数检查器（按 ParamSpec 渲染 number/boolean/string/enum，显示范围/单位/默认值/生效时机）、校验错误定位、保存/另存/导入/导出 `.autoprogram.json`。
4. **路径与位姿**：路径导入/查看摘要（来源文件名、版本、段数、校验通过/错误）、嵌入路径管理、已选位姿库（`poses`）的查看/名称/使用；路径本体编辑由内嵌可视化器负责。
5. **测试与调参面板**：测试控制台的 OpMode 列表/初始化/启动/停止/状态与手柄开关引导；程序参数在线面板按 `live/nextNode/restart` 分区并明确显示“已生效/待下一节点/需重启”；`@Config` 面板按接口读写并显示全局标定量；手柄选点面板显示实时位姿、记录/放弃、写入位置。
6. **离线/在线体验**：离线可完整编辑、导入校验与 Mock 运行；在线保存到机器人端并加载列表；掉线时保留本地草稿、禁止误发运行指令、有明确重连提示。
7. **质量**：关键状态机/校验/参数应用逻辑的 TS 单测；离线端到端脚本（Playwright 或等价）覆盖创建→导入路径→保存→导出→Mock 运行（最终工具在 W1 确定）。

**输出与 DoD**：离线 Mock 下黄金路径全部操作可完成；机器人端 8080 静态页访问时能用 8081 WS 实时联机；界面所有参数控件由元数据/ParamSpec 生成。

### W6 可视化器嵌入与双形态部署（第 5–6 周，3–5 人日）

**任务**

1. 按 W1 spike B 结论把 `RR-Visualizer-Standalone` 以同源 iframe 嵌入新网站指定页面；不改其内部代码；地址栏/文档说明清楚“路径在可视化器编辑并导出，网站负责导入”。
2. 处理其静态资源：`/fields/*` 等根绝对路径、`./assets`、manifest 与 Service Worker scope；若无法在不改源码前提下从子路径正常加载，采用 spike 选定的根路径托管/映射方案并在部署脚本固化。
3. 实现引导式导入流程：从 iframe 内导出 `.pp.json` 下载文件 → 网站路径库“导入 `.pp.json`”选择/拖拽 → 校验 → 嵌入程序；错误显示明确。首期不承诺自动捕获下载或一键保存（无宿主桥）。
4. 部署：构建脚本把新前端产物复制到机器人端静态资产目录（`/auto/` 路由）；PC 提供本地静态服务/开发脚本（离线运行不依赖机器人）；8081 WS 注册与前端连接参数文档化；核对与 FtcDashboard `/dash` 在 8080 的共存互不影响。
5. 版本与缓存：静态资源缓存策略、SW 冲突处理、构建版本/时间显示，避免浏览器混用旧资源。

**输出与 DoD**：PC 与机器人端两种访问方式都能打开新网站和可视化器；从可视化器导出的至少 2 份真实 `.pp.json` 能经网站导入并校验；部署脚本可重复执行。

### W7 直接测试、热调参与手柄选点（第 5–8 周，8–11 人日）

**任务**

1. **OpMode 控制**：根据 spike A 结论采用 FtcDashboard 0.6.0 或自建桥；创建/复用无需 DS 的 OpMode 控制面板：读取列表、INIT、START、STOP、实时显示 `RECEIVE_ROBOT_STATUS`（enabled、activeOpMode、状态、warning/error、电量）；所有测试用 OpMode 为 `LinearOpMode`。启动编排：由控制通道负责 INIT/START 运行宿主 OpMode；`program.run` 通过数据通道指定程序并触发运行中热重启，避免两个通道各自声称“启动”。
2. **手柄输入**：虚拟手柄面板/键盘映射由 0.6.0 Gamepad View 提供或由我们的桥按协议每 100–150 ms 发 `RECEIVE_GAMEPAD_STATE`；验证摇杆/按钮/扳机映射、Gamepad1/2、500 ms 看门狗清零；编写最小测试 OpMode 验证读取。注意物理手柄在非安全上下文 http 页面可能不可用，首期以虚拟/键盘手柄与协议直发为主。
3. **热调参**：
   - 全局 `@Config`：通过 8000 的 `GET_CONFIG`/`SAVE_CONFIG`/`RECEIVE_CONFIG` 展示并在线修改公开 static 非 final 字段；若协议细节在 0.6.0 有差异先用 `/dash` 自带 Config 页作兜底入口；
   - 程序参数：网页通过 8081 发参数更新，运行时按 `live`（每控制周期读取，立即生效）/`nextNode`（下一节点启动快照）/`restart`（显式重启后生效）执行，状态回报区分 `applied/pending/needsRestart`；
   - 程序 JSON：另存不打断运行；`program.run` 先校验新程序，失败保留旧程序并报错，成功则安全终止当前节点/重启；结构、路径几何、heading 等属 `restart`，禁止运行中热替换。
4. **手柄选点**：新增 `PickPoseOpMode`（LinearOpMode），复用现有底盘驱动/定位：手柄左摇杆控制移动、右摇杆/按钮控制转向与确认（具体映射在 W1 定）；主循环读 `gamepad1`；确认时冻结并发布结构化 `pick.state{x,y,headingDeg,valid}` 到 AutoEditor WS（8081）；网站显示实时位姿并可“记录为位姿”（写入程序 `poses`，并可选择替换嵌入路径的 `startPoint`）；再次确认/取消。安全：低速限幅、仅在 active 且定位有效时发布、OpMode 停止时停止驱动并零输出、WS 断流或超过约定时间无心跳时停止驱动/退出、网站与 Dashboard 都有 STOP 入口。
5. **测试**：台架（轮子垫高/机构卸载）验证控制、注入、看门狗、调参各生效时机、选点；再做低速真机验证。

**输出与 DoD**：无 DS 可完成 INIT/START/STOP；虚拟/键盘手柄能驱动测试 OpMode 且断流归零；三类参数生效时机有测试证据；手柄选点可记录位姿并写入程序。

### W8 测试、验收与文档（第 8–9 周，5–7 人日）

**任务**

1. 汇总执行 §5 验收项与测试矩阵；缺陷分级、修复阻断项；记录非阻断已知限制。
2. 编写使用文档：环境与构建、离线/在线启动、内嵌可视化器导出导入、程序 JSON 示例、直接测试、`@Config` 与程序参数、手柄选点、常见故障（WS 编码、端口、资源 404、Dashboard 版本、手柄不动/被清零、路径校验报错）。
3. 完成一次干净环境复核：按文档从构建到跑黄金路径；归档验收记录和回退说明（如何停用直接测试、如何回到纯手动/原 OpMode）。

**输出与 DoD**：S1–S8 验收通过并留痕；文档交付；遗留问题有负责项/计划。

## 3. 接口与契约汇总（W1 冻结，M0 后受变更控制）

> 下表中的字段/消息是当前计划的冻结目标；W1 产出正式 schema 与样例后以该文档为准。路径契约由可视化器 v3.0.0 导出格式定义，本系统只做消费者。

### 3.1 程序 JSON `AutoProgram v1`（示意）

```json
{
  "schema": "team19725.auto-program.v1",
  "name": "demo-chamber-cycle",
  "teamColor": "RED",
  "params": [
    { "name": "shootTrim", "type": "number", "default": 0, "min": -50, "max": 50, "unit": "rpm", "apply": "live" }
  ],
  "paramValues": { "shootTrim": 0 },
  "poses": {
    "start": { "x": 0, "y": 0, "headingDeg": 0 }
  },
  "paths": {
    "chamber": { "version": "3.0.0", "startPoint": { "x": 56, "y": 8, "headingDeg": 90 }, "lines": [] }
  },
  "entry": "n_start",
  "nodes": [
    { "id": "n_start", "action": "motion.followPath", "args": { "path": "chamber", "maxWheelVel": 40 } },
    { "id": "n_shoot", "action": "score.cycle", "args": { "rpmTrim": { "$param": "shootTrim" } }, "timeoutMs": 4000 }
  ],
  "edges": [
    { "from": "n_start", "when": "ON_DONE", "to": "n_shoot" }
  ]
}
```

| 字段 | 规则 |
|---|---|
| `schema` | 必填常量 `team19725.auto-program.v1`；不兼容变更升主版本 |
| `name` / `teamColor` | 元数据；`teamColor` 枚举 `RED`/`BLUE` |
| `params[]` | `ParamSpec` 声明列表；名称唯一；动作声明的可调项必须在此或动作默认中间可解析 |
| `paramValues` | 当前生效值覆写（缺省用默认值）；保存/导出时使用；运行时在线修改可另存 |
| `poses` | 具名位姿库（`x`,`y`,`headingDeg`），用于手柄选点与动作引用；坐标系在 W1 明确标注并转换一次 |
| `paths` | `id → 可视化器 .pp.json 文档`（原样嵌入，后端只读）；程序 JSON 单文件可移植 |
| `entry` | 入口节点 id，必须存在 |
| `nodes[]` | `id` 唯一、`action` 必须在注册表、`args` 必须通过参数校验；`timeoutMs` 可选；`args` 值支持字面量、`$param` 引用及 W1 定义的表达式子集 |
| `edges[]` | `from`/`to` 必须存在；`when` 为 `ON_DONE`、`ON_TIMEOUT` 或带表达式的 `GATE`；W1 规定缺省边、条件边优先级与环路校验 |
| 未知字段 | 顶层未知字段默认忽略并告警（前向兼容），保留原始值不丢；**未知语义枚举（action/路由/事件/版本）必须报错，不静默忽略** |

### 3.2 `ParamSpec` 与生效语义

| 字段 | 说明 |
|---|---|
| `name` / `type` | 名称唯一；类型 `number`、`integer`、`boolean`、`string`、`enum` |
| `default` / `min` / `max` / `step` / `unit` / `options` | 默认值、数值范围/步进/单位、枚举选项；前端据此生成控件与校验 |
| `apply` | `live`：动作在每个控制周期读取最新值（如发射转速微调、供料速率）；`nextNode`：节点启动时快照，修改在下一个节点生效（如移动速度）；`restart`：仅重启/重建后生效（如路径几何、节点结构） |
| `description` | 界面提示 |

规则：动作只能通过声明的参数与 `@Config`/注入依赖改变行为，**禁止隐藏 static 可变开关**；运行时和 `JavaPrinter` 对同一 `ParamSpec.apply` 的解释由共享测试保证；界面必须显示参数当前是“已生效 / 待下一节点 / 需重启”。

### 3.3 `ActionDescriptor`（注册表元数据）

```json
{
  "id": "score.cycle",
  "title": "发射一组",
  "category": "Score",
  "params": [
    { "name": "rpmTrim", "type": "number", "default": 0, "apply": "live" }
  ],
  "events": ["ON_DONE", "ON_TIMEOUT"],
  "description": "完成一个发射循环"
}
```

- 描述符纯数据、无运行时状态；`ActionFactory` 按 id 构建 Road Runner `Action`。
- 工厂只允许设置实例状态；构建时读取 `nextNode`/常量参数并固化几何，长时动作通过 `RuntimeParams` 句柄读取 `live` 参数。
- 前端面板/表单、校验器、运行时和 Java 导出都读同一套参数声明。
- 首期实现黄金路径必需动作，其余按模板增量：一个动作的 DoD = 描述符 + 工厂适配 + 单测 + 前端可自动出现 + 导出可编译。

### 3.4 路径 `.pp.json` v3.0.0 消费契约

**权威来源**：`auto-editor/RR-Visualizer-Standalone` 导出的项目 JSON（`version:"3.0.0"`，文件名习惯 `<name>.pp.json`）。可视化器只负责产出；新系统只读消费；路径的原样副本嵌入程序 `paths`，宿主不重写该文档的结构。

| 分组 / 字段 | 可视化器导出中的含义 | `PathJsonLoader` 的处理 |
|---|---|---|
| `version` | 导出格式主版本 `"3.0.0"` | 接受 3.x（或精确 3.0.0，W1 定）；v2/未知主版本拒绝并提示“请在可视化器中重新导出 v3” |
| `startPoint{x,y,headingDeg}` | 路径起始位姿；画布默认 `(56,8,90°)` | 必填、有限数校验；x/y 单位 in、角度 deg；与机器人定位坐标系的换算仅在 loader 边界做一次 |
| `lines[]` 原子段 | `kind:"atomic"`，含 `route`、`headingMode`、`endPoint{x,y,headingDeg}`，可选 `beginTangentDeg`、`endTangentDeg`、`reversed`、等待字段 | 按可视化器 RR 语义映射为 Road Runner 路径构建调用；字段缺失/取值非法报错 |
| `route` | `strafeTo`、`splineTo`、`lineToX`、`lineToY`、`turn`（导入时旧字段会被归一化） | 五种全部映射；未知值拒绝 |
| `headingMode` | `tangent`、`constant`、`linear`、`spline` | 四种全部映射；未知值拒绝 |
| `waitBeforeMs` / `waitAfterMs` | 段前/段后等待（以及可视化器导出中的等待语义） | 按可视化器导出/预测的语义转为 RR 等待动作；作用点与 0 值省略规则用 golden fixture 固化；显示用名称字段忽略 |
| `compound`（`segments[]`） | 复合组 | 按可视化器语义展开/组合；无法解析拒绝 |
| `sequence` | 执行顺序（存在时覆盖默认 `lines` 顺序） | 按可视化器语义决定路径/等待执行顺序；未知项拒绝 |
| `id`、`name`、`color`、`locked`、`*Name` | 编辑/显示元数据 | 忽略（不进入执行） |
| `shapes`、`fieldPoints`、`robot`、`activePaths`、`timestamp` | 障碍/自定义点/预览与运动学参数/活跃路径/导出时间 | 不进入执行语义（仅预览元数据）；不得误当作运行时约束或机器人配置 |
| 其他未知字段 | v3 编辑器扩展 | 默认忽略并告警；若字段影响动作语义（未知 route/headingMode/结构 kind）则拒绝 |

**必须固化的语义**：`lineToX`/`lineToY` 只约束一个轴时另一轴的保持方式；`turn` 的终点/heading 处理；`splineTo` 的起止切线；`reversed` 与 `beginTangentDeg` 的优先级；wait 的作用点；`sequence`/`compound` 与 `lines` 的关系；in/deg 与机器人位姿弧度/英寸坐标的转换。以上全部以可视化器 v3.0.0 的 **Java 导出实际行为**为权威，并在 W3 用 golden fixture 固定，不做“看起来差不多”的猜测实现。

### 3.5 通信、托管与存储接口

| 通道 | 地址/路径 | 方向与内容 | 用途 |
|---|---|---|---|
| 静态站点（机器人） | `http://<robot-ip>:8080/auto/`（SDK `CoreRobotWebServer` 8080，与 `/dash` 并列） | 机器人 → 浏览器：新网站构建产物 | 在线使用主入口 |
| 静态站点（PC 离线） | 本地开发/静态服务（端口 W1 定） | 浏览器本地 | 离线编辑、Mock 演示 |
| 内嵌可视化器 | 同源 iframe 路由（如 `/auto/visualizer/` 或 spike 结论的根路径/映射方案） | 浏览器内独立子应用 | 路径编辑与 `.pp.json` 导出 |
| AutoEditor 数据 WS | `ws://<robot-ip>:8081`，SDK 原生 WebSocket，命名空间 `auto-editor` | 双向，帧 `{namespace,type,payload}`；payload 为业务 JSON 字符串（线上是否需要 Base64 以 W1 spike 为准，只留一种实现） | 程序 CRUD、运行状态/遥测、参数更新、选点位姿；payload 内含 `apiVersion:1` |
| FtcDashboard 控制/调参服务 | 机器人 8000 端口（HTTP+WS 同一 NanoWSD，团队已有 0.5.1，目标 0.6.0）；其网页在 `http://<robot-ip>:8080/dash` | 浏览器 ↔ 机器人 WS | OpMode 列表/初始化/启停/状态、`@Config` 读取保存、手柄状态注入 |
| 离线存储 | 浏览器本地存储 | 浏览器内 | 离线草稿、当前程序 |
| 机器人端存储 | 程序 JSON 文件（机器人端目录由 W1 定） | 机器人文件系统 | 在线程序列表/保存/加载 |
| 程序交换文件 | `*.autoprogram.json`（schema `team19725.auto-program.v1`，内嵌路径与位姿） | 文件导入/导出 | 离线↔在线、备份、分享 |
| 路径交换文件 | `*.pp.json`（v3.0.0） | 可视化器导出 → 网站导入 | 首期唯一路径入口 |
| 导出 Java | `@Autonomous` 源文件（浏览器下载；开发机放入工程编译） | 网站 → 文件系统 | 静态可独立运行自动程序；机器人端不负责在线编译 |

**AutoEditor WS v1 消息类别（名称 W1 定稿）**：会话 `hello/welcome`；程序 `program.list/save/load/delete`；运行 `program.run/stop`（运行中重启/停止请求）与 `program.state`/`telemetry` 事件；参数 `params.set` 与 `params.state`；选点 `pick.state`（OpMode 上报）与记录动作（手柄确认或网页 `pick.record`）。每类载荷带接口版本；连接断开后前端进入只读/离线态，禁止继续发送运行类指令。

**FtcDashboard 控制通道消息（沿用其协议）**：`INIT_OP_MODE{opModeName}`→初始化；`START_OP_MODE`→启动；`STOP_OP_MODE`→停止；`RECEIVE_OP_MODE_LIST{opModeInfoList:[{name,group}]}`；`RECEIVE_ROBOT_STATUS{enabled,available,activeOpMode,activeOpModeStatus,warningMessage,errorMessage,batteryVoltage}`；`RECEIVE_GAMEPAD_STATE{gamepad1,gamepad2}`（手柄字段 `left_stick_x/y`、`right_stick_x/y`、`left_trigger/right_trigger` 为 float，`dpad_*`、`a,b,x,y,guide,start,back,left/right_bumper,left/right_stick_button,touchpad` 为 bool，每 100–150 ms 发）；`GET_CONFIG`/`SAVE_CONFIG{configDiff,configRoot}`/`RECEIVE_CONFIG`。

### 3.6 直接测试与热更新的运行语义

| 场景 | 约定 |
|---|---|
| 启动测试 OpMode | 网页→控制通道发 `INIT_OP_MODE`/`START_OP_MODE`/`STOP_OP_MODE`；数据通道只通知运行宿主选哪份程序与是否重启；不依赖 DS，不提供比赛 Autonomous 时段计时 |
| 手柄注入 | 仅依赖 `LinearOpMode` 的 `gamepad1/2`；约 500 ms 无新包归零；发送端保持 100–150 ms 心跳；OpMode 内任何停止/异常退出都必须让机构安全停止 |
| 运行中改程序 | 新 JSON 先校验；失败拒绝并保留旧程序；成功则安全终止当前节点、按新程序重建并重启；导出 Java 不参与热更新 |
| 运行中改参数 | 按 `ParamSpec.apply` 生效并上报状态；前端明确显示生效类别；机构/安全相关参数变更频率与上下限做限幅 |
| 手柄选点 | 仅 `PickPoseOpMode` 激活且定位有效时驱动/记录；确认后位姿写入 `poses`（可选替换路径 `startPoint`）；停止、取消、WS 断流/超时均停止底盘驱动并零输出 |
| 断连/异常 | 手柄看门狗清零；WS 断流时网页不可发运行指令；运行时节点异常/超时进入安全态并按程序边处理；所有测试有网页 STOP 与 Dashboard 自带 STOP 兜底 |

## 4. 可行性清单并入映射

| 可行性报告要点 | 在新系统中的落点 |
|---|---|
| P0：合并丢失导致不能编译 | W1 任务 1：隔离旧 AutoEditor、新包独立编译；不靠恢复旧文件才能开工 |
| JSON 唯一外部契约、IR 统一 | W1 契约 + W2 IR/校验/运行时 + W4 JavaPrinter（同源双出口） |
| 参数来源统一、消除 static 副作用 | W1 `ParamSpec`/`apply` + W2 参数与 Action 适配 + W5 元数据生成控件 + W7 生效语义验证 |
| 外部路径 `.pp.json` 直接导入、PathJsonLoader | W1 契约 + W3 loader/golden + W6 导入流程；只承诺 v3，不迁移 v2 |
| 代码导出（JavaPrinter 可编译） | W4 生成器与编译门禁；路径与参数内联 |
| 热修改程序不靠 `@Config`，继续 WS 推 JSON+重启 | W1 WS 协议 + W2 热切换语义 + W7 `program.run`/`params.set`；`@Config` 仅管全局标定 |
| 8080 静态 + 8081 原生 WS + 8000 Dashboard 三端口关系 | W1 端口/路由核对与 spike；W6 部署；W7 控制通道 |
| Dashboard 手柄注入只对 LinearOpMode、500 ms 看门狗、0.6.0 虚拟手柄 | W1 spike A + W7 手柄注入/看门狗验证；测试 OpMode 一律继承 `LinearOpMode` |
| 旧报告 P2 之后的动作/界面扩展 | 首期按黄金路径最小集合实现，其余按 W2 Action 模板与 W5 元数据机制增量纳入，不进入首期承诺 |

## 5. 验收与测试计划

### 5.1 验收清单

| 编号 | 验收项 | 验证方式 | 对应目标 |
|---|---|---|---|
| AC-01 | 新包独立编译通过，不引用旧 AutoEditor；构建脚本在干净 checkout 可复现 | 构建命令 + grep/import 检查 | O6 / S1 |
| AC-02 | `AutoProgram v1` 样例合法通过、非法样例（缺字段/坏引用/越界/未声明参数/未知 action/非法边）被拒并定位 | JVM 单测 + 前端校验展示 | O1 |
| AC-03 | 路径契约各类路线（5）、heading 模式（4）、`reversed`、起止切线、wait、compound/sequence 代表性 fixture 与可视化器导出 RR Java 语义一致；v2 与非法值被拒 | `PathJsonLoader` golden 测试 + 样例导入 | O3 |
| AC-04 | 网站嵌入可视化器可加载（PC 与机器人端）；从可视化器导出的 `.pp.json` 能经网站导入并被程序引用 | 浏览器实测（含 `/fields/*`、SW 检查） | O3 / O4 |
| AC-05 | 最小程序、带路径+参数程序、带条件/超时边程序导出 Java 均编译通过，生成类可被识别为 `@Autonomous` | 编译门禁脚本 + 工程构建 | O2 |
| AC-06 | 解释执行与导出 Java 对同一程序在台架上节点顺序/最终结果一致（在约定容差内） | 台架对比运行 + 遥测记录 | O2 |
| AC-07 | 无 DS 可从网页列出 OpMode、INIT、START、STOP，状态/错误实时显示 | 机器人台架实测（FtcDashboard 0.6.0 或自建桥） | O5 |
| AC-08 | 虚拟/键盘或协议直发手柄输入被 LinearOpMode 正确读取；停止发送约 500 ms 后输入归零；Gamepad1/2 均验证 | 台架测试 + 日志/遥测 | O5 |
| AC-09 | `@Config` 修改即时被控制回路读取；程序参数 `live` 运行中生效、`nextNode` 下一节点生效、`restart` 需重启；非法新程序被拒且旧程序保留 | 台架 + 运行时状态断言 | O1 / O5 |
| AC-10 | 手柄选点 OpMode 可控制底盘并把位姿写入 `poses`（可选替换路径起点）；停止/取消/断流后无持续输出 | 垫高低速 + 断流测试 | O5 / O7 |
| AC-11 | 黄金路径端到端演示完成并留存记录 | 真机低速验收演示 | 总体目标 |
| AC-12 | 使用/排障/安全文档与回退说明交付；已知限制清单评审通过 | 文档评审 + 按文档复跑 | O6 / O7 |

### 5.2 测试分层

| 层级 | 内容 | 执行时机 |
|---|---|---|
| T1 单元（JVM） | IR 解析/校验、表达式、Param 应用时机（假 Action 时钟）、调度/超时/取消、`PathJsonLoader` golden、`JavaPrinter` 输出快照/编译 | 每次提交；W1 起持续 |
| T2 离线端到端 | Mock 传输下新建程序、动作面板/参数表单、导入 `.pp.json`、校验错误、保存/导出/导入、模拟运行与调参状态、选点 UI 模拟 | W5 起每次前端合并 |
| T3 台架集成（轮子垫高/机构卸载） | 真实 OpMode 执行演示程序；无 DS 控制；手柄注入与看门狗；热调参三类语义；PickPose 驱动与停止；断流/超时/异常安全态 | M3/M4 前各至少一轮 |
| T4 真机低速 | 黄金路径全链路；路径/参数与机构低频次动作；急停与恢复演练 | W8–W9（M4） |
| T5 验收 | 按 §5.1 清单逐项演示、记录证据与结论 | M4 评审 |

### 5.3 测试数据与工具

- 路径 fixture：可视化器真实导出的 `.pp.json` 文件 + 人工审阅的期望 RR 调用序列/Java 导出对照；覆盖 5 种 route × 4 种 headingMode 的高频组合、带 `beginTangentDeg`/`endTangentDeg`/`reversed`、waitBefore/After、compound、sequence、空/坏文档。
- 程序样例：`minimal`、`path-and-params`、`branch-timeout`、`invalid-*`。
- 参数测试：用可观测的假 Action 记录每周期读取值，验证 `live/nextNode/restart`；再用真实机构动作验证至少一个 live 参数。
- 生成 Java 编译：把生成文件放到单独 `generated` 源码目录（不覆盖手写文件），运行 Gradle 编译任务作为门禁。
- 台架记录表：日期、构建提交、APK 版本、OpMode、现象、结果、异常/截图/日志位置。

## 6. 风险登记与缓解

| 编号 | 风险 | 概率/影响 | 触发信号 | 缓解/应急 |
|---|---|---|---|---|
| R1 | 旧基线编译断裂阻碍开工 | 高/高 | 新包加入后仍编译失败 | W1 立即隔离旧 AutoEditor 入口；新包零依赖旧包；把旧代码仅当只读参考 |
| R2 | 重写范围膨胀、交付拖延 | 高/高 | 非黄金路径动作/UI 占用大量时间 | 首期范围清单化；新增需求进待办池；每里程碑可演示；M0 后锁定范围 |
| R3 | FtcDashboard 0.6.0 与当前工程不兼容或 Gamepad View 不符合预期 | 中/高 | spike A 升级失败/注入不通 | 保留 0.5.1；自建 WS 客户端直发同协议 `RECEIVE_GAMEPAD_STATE`，自建虚拟手柄 UI 兜底；测试 OpMode 只用 LinearOpMode |
| R4 | 手柄注入对迭代式/其他路径无效导致操控异常 | 中/中 | 游戏手柄值被覆盖/丢失 | 所有测试与节目运行 OpMode 只继承 LinearOpMode；代码审查/CI 检查禁止新增迭代式测试 OpMode；不做 PR #237 依赖 |
| R5 | 看门狗 500 ms/心跳/浏览器安全上下文导致手柄“不动”或“松手仍动” | 中/高 | 输入无响应或超时不清零 | W1 实测心跳与看门狗；固定 100–150 ms 发送；每周期发送不只在变化时发；0.6.0 修复版优先；台架断流测试 |
| R6 | 可视化器黑盒无源码、无 postMessage、绝对资源路径/SW 冲突 | 高/中 | iframe 资源 404、无法一键写入路径 | 首期文件流（导出→选择导入）；W1 spike B 定路由/映射；关键资源由宿主同源提供；需要一键联动则待源码后用 postMessage，不阻塞首期 |
| R7 | 路径语义/坐标系/单位理解偏差导致跑错 | 中/高 | 台架上路径方向/终点/角度不对；fixture 不一致 | 以可视化器 v3.0.0 Java 导出为权威；逐字段契约；转换只做一次；golden 覆盖再台架低速验证 |
| R8 | 路径/包接口编码（Base64/双路兼容）不确定 | 中/中 | 8081 消息乱码/解析失败 | W1 spike C 实测锁定；只保留一种编码实现；失败走备选自建服务；接口 tests 覆盖 |
| R9 | 热改参数/程序造成运行中失控或旧程序被破坏 | 中/高 | 节点状态异常、机构动作异常 | 先校验后切换；非法保留旧版本；apply 语义强制声明；结构/几何仅重启生效；状态上报；急停/零输出/恢复演练 |
| R10 | 生成 Java 编译失败或与解释执行行为漂移 | 中/中 | 编译门禁失败；台架结果不一致 | 共享 Action 目录与参数语义测试；生成器单一来源；编译门禁纳入每次提交；限制首期表达式/节点子集 |
| R11 | 旧程序/旧路径迁移预期引发返工 | 中/低 | 团队要求兼容旧 JSON | 目标书已明确 v2 路径不迁移、旧程序不自动迁移；如有硬需求另立转换器任务并评估工期 |
| R12 | 机器人端静态资源缓存/SW 导致新旧版本混用 | 中/低 | 页面行为与构建不一致 | 版本号/构建时间显示；资产 hash 名；SW scope 隔离/清理；部署脚本校验产物 |

## 7. 资源、治理与变更控制

- **人员**：按目标书 §8 的角色帽子分配；建议后端/前端各一名主责，测试操作手参与 T3–T5；无专职测试时由开发交叉测试并记录。
- **硬件/环境**：一台开发电脑（Gradle 工程、浏览器）、机器人及安全测试场地（垫高/低速）、FTC Driver Station 仅用于 Apk 安装/比赛备份，不作为首期直接测试依赖；备用 WLAN 环境用于断流测试。
- **节奏**：每个工作包以小提交推进；每个里程碑结束做 15–30 分钟演示评审（对照退出条件），通过后进入下一里程碑；M0 评审同时冻结接口。
- **分支**：建议在新分支开发新包，旧自动程序/旧 AutoEditor 行为保留在历史提交中可查；不把旧 AutoEditor 代码继续作为新系统依赖。
- **Definition of Done（通用）**：代码 + 对应测试 + 必要文档/样例更新；编译门禁通过；无未声明 static 副作用；涉及机器人的变更完成台架验证并记录；接口变更已更新文档/版本。
- **变更控制**：M0 冻结后，`AutoProgram v1`、`ParamSpec.apply`、路径消费范围、WS/控制通道消息若需修改，须写明原因、影响面、兼容/迁移方案和额外工期，经评审后更新本计划书版本。可选字段新增（消费者忽略未知字段）可作为 v1 兼容变更；语义或必填字段变化升版本。可视化器路径契约由外部 v3.0.0 拥有：其格式升级时本系统需新增 fixture 并显式升级支持版本，不静默跟随。

## 8. 启动后的前五个动作（评审通过后）

1. 开新分支；隔离不能编译的旧 AutoEditor 入口，建立可复现的绿色编译基线。
2. 做 Spike A/B/C（Dashboard 0.6.0 与手柄注入、iframe 挂载、8081 原生 WS 编码），各形成一页结论与选型。
3. 落盘 `AutoProgram v1`、`ParamSpec`、路径契约、WS v1 文档与合法/非法样例；M0 评审冻结。
4. 先打通垂直切片：最小程序（等待/移动）→ `PathJsonLoader` 导入 1 份真实路径 → 运行时台架执行 → `JavaPrinter` 编译。
5. 前端先实现离线 Mock 的程序编辑/导入/保存与测试面板骨架；并行接入内嵌可视化器文件流，随后进入 W7 直接测试闭环。
