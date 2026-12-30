# Auto Studio v2（AutoEditor 重写版）

> 分支：`auto-editor` · 机器人端新包：`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/Studio/`
> 设计依据：`docs/new-project-charter.md`、`docs/new-project-plan.md`、`docs/HANDOFF-2026-12-30.md`、`docs/RESEARCH-NOTES-2026-12-30.md`
> 旧版设计草案已归档到 `docs/archive/README-v0.1.md`，旧 `Auto/AutoEditor/` 代码不参与编译、新代码不引用它。

Auto Studio v2 用一份 **`AutoProgram v1` JSON** 描述自动阶段的节点图：网站上可视化编辑（带路径泳道时间轴），
通过机器人 8080 静态页 + 8081 WebSocket 下发到机器人，由解释执行器以 Road Runner Action 驱动真实底盘/机构；
也可以把同一份 JSON 通过 `JavaPrinter` 导出为独立的 `@Autonomous` Java OpMode（离线编译固化）。
所有测试/运行用的 OpMode 都继承 `LinearOpMode`，FtcDashboard（8000 端口）负责无 Driver Station 的
INIT/START/STOP、虚拟手柄注入与 `@Config` 实时标定。

## 1. 目录结构

| 路径 | 内容 |
|---|---|
| `TeamCode/src/main/java/.../Auto/Studio/` | 机器人端全部新代码（IR、解析、表达式、参数、动作、路径、运行器、服务器、OpMode、Java 导出） |
| `TeamCode/src/main/java/.../Auto/Studio/ir/` | `AutoProgram`/`ProgramParser`/`NodeSpec`/`EdgeSpec`/`ParamSpec`/`PoseSpec`/`ArgRef`/`Expr` |
| `.../Auto/Studio/params/RuntimeParams.java` | 参数运行时（live / nextNode / restart 三类生效语义） |
| `.../Auto/Studio/actions/BuiltinActions.java` | 内置动作注册表（`wait`、`motion.followPath`、`motion.goTo`、`score.cycle`、`intake.eat`、`intake.shovelDown/Up`、`system.stop`） |
| `.../Auto/Studio/path/` | `PathJsonLoader`（`.pp.json` v3/v4 → 规范化 `PathPlan`，含坐标系只转换一次） |
| `.../Auto/Studio/runtime/` | `ProgramRunner`（节点调度/超时/事件边/时间窗）与 `AutoHostOpMode`、`PickPoseOpMode`、`GamepadTestOpMode` |
| `.../Auto/Studio/server/` | `AutoEditorServer`（8081 WS `auto-editor` 命名空间 + 8080 `/auto` 静态资源）与 `ProgramStore` |
| `.../Auto/Studio/codegen/JavaPrinter.java` | 节点图 → 独立 `@Autonomous` Java 源码 |
| `auto-editor/web/` | React + TypeScript + Vite 前端（离线 Mock / 在线机器人两种传输） |
| `auto-editor/scripts/` | 生成 Java 编译门禁脚本（`compile-gate.ps1` / `.sh`）与浏览器冒烟脚本（`browser-smoke.mjs`） |
| `auto-editor/RR-Visualizer-Standalone/` | 团队 RR 可视化器（作为 iframe 嵌入）+ `auto-studio-bridge.js` postMessage 桥 |
| `auto-editor/docs/` | 目标书、计划书、交接文档、研究笔记、测试矩阵与验收记录 |
| `TeamCode/src/test/resources/auto-studio/` | 路径/程序 fixture（golden 测试数据） |

## 2. 环境与构建

- **JDK 20**（`C:\Program Files\Java\jdk-20`）。Gradle 8.9 不兼容 JDK 25（unsupported class file major 69），
  构建前设置 `JAVA_HOME`。下文以 PowerShell 为例。
- Node.js 20.19+ / 22+（Vite 7 要求）；前端用 npm 安装依赖。

```powershell
# 机器人端编译（提交前必跑）
$env:JAVA_HOME = "C:\Program Files\Java\jdk-20"
.\gradlew.bat :TeamCode:compileDebugJavaWithJavac --console=plain

# Auto Studio 单元测试
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.Auto.Studio.*" --console=plain

# 生成 Java 编译门禁（导出最小/带路径参数/条件超时 3 个 OpMode 并真实 javac 编译）
powershell -NoProfile -ExecutionPolicy Bypass -File auto-editor\scripts\compile-gate.ps1
#   Linux/macOS：bash auto-editor/scripts/compile-gate.sh
```

> 注：Windows 上 Gradle 常因 stderr 警告打印 `exit code 1`，只要输出 `BUILD SUCCESSFUL` 即成功（脚本已按此判定）。

## 3. 前端与部署

```powershell
cd auto-editor\web
npm install
npm run dev        # 开发：http://localhost:5173/auto/
npm run test       # Vitest（IR/表达式/参数语义/时间轴/协议/校验/导出）
npm run build      # tsc --noEmit + vite build → dist/
npm run serve      # 离线预览 dist：http://127.0.0.1:4173/auto/
npm run deploy     # 同步 dist/ → TeamCode/src/main/assets/auto/（可重复执行）
```

离线浏览器冒烟（headless Edge/Chrome + CDP，需先 `npm run build` 且 `npm run serve` 正在运行）：

```powershell
node auto-editor\scripts\browser-smoke.mjs            # 默认 http://127.0.0.1:4173/auto/
node auto-editor\scripts\browser-smoke.mjs --page http://127.0.0.1:4173/auto/ --out .\smoke-out
```

覆盖：动作面板、时间轴路径块拖动与保存/刷新保持、可视化器 iframe 桥接、2 份真实 v3 `.pp.json` 经导出桥导入 v4、
8000 面板渲染、Mock 运行；全部通过才退出 0（截图在 `--out`，默认系统临时目录）。

- `npm run dev/build/deploy` 前会自动运行 `scripts/sync-visualizer.mjs`，把 `RR-Visualizer-Standalone/`
  与根级别名资源（`fields/`、`robot.png`、`logo-duck.svg`、`gif.worker.js` 等）同步到 `web/public/`。
  `sw.js` 不复制到 `auto/` 根，避免与 8080 `/dash` 的 Service Worker scope 冲突。
- 部署后需重新构建并安装 APK：`.\gradlew.bat :TeamCode:assembleDebug`。
- 机器人端页面：`http://<robot-ip>:8080/auto/`；同源 iframe 可视化器：`/auto/visualizer/`。
  离线 Mock 模式无需机器人，完全在浏览器内运行。

## 4. 端口、协议与 OpMode

| 端口 | 归属 | 用途 |
|---|---|---|
| 8080 | RobotController 网页服务（SDK） | `/auto/` 静态前端与 `/fields/*` 等根别名、`/dash` 共存 |
| 8081 | SDK 原生 WebSocket | 命名空间 `auto-editor`：程序 CRUD、校验、运行/停止、参数、选点、心跳 |
| 8000 | FtcDashboard 0.5.1（NanoWSD） | 无 DS 的 INIT/START/STOP、`RECEIVE_GAMEPAD_STATE` 虚拟手柄注入、`@Config` 读写 |

签名/命令（详细契约见 `docs/new-project-plan.md` §3 与 `web/src/transport/protocol.ts`）：

- 连接 8081 后必须先发送订阅帧 `{"namespace":"system","type":"subscribeToNamespace","payload":"auto-editor"}`，
  机器人回 `welcome`（含 `hostActive`、`state`、`programs`、`registry`、`pick`/`pickActive`/`pickValid`/`pickConfirmed`）。
- 业务请求外层 `namespace=auto-editor`，`payload` 为 JSON 字符串 `{rid, payload:{apiVersion:1, ...}}`；
  响应 `outer.type` 与请求同名（如 `program.save` → `program.saved` 等见代码），广播包括
  `program.state`、`telemetry`、`params.state`、`pick.state`。
- 运行链路：`program.run`（带 `program` 或 `name`、`params`）→ `program.started`；
  `program.stop` → `program.stopped`；非法程序 → `error`（`PROGRAM_INVALID`，旧程序保留）。
- 选点：`pick.heartbeat`（任意入站消息都会刷新链路活跃时间，2 s 无入站/无订阅即断链）→ `pick.ack`；
  `pick.record` → `pick.recorded`；`pick.state` 负载
  `{apiVersion:1, pose:{x,y,headingDeg}|null, valid, confirmed, active, link}`。

OpMode（全部 `LinearOpMode`）：

| OpMode 名称 | 类型 | 用途 |
|---|---|---|
| `Auto Studio` | `@Autonomous(group="Auto Studio")` | 解释执行宿主：等待 `program.run`，执行程序并广播状态/遥测；无 DS 时由 8000 面板 INIT/START |
| `Auto Studio Pick Pose` | `@TeleOp(group="Auto Studio")` | 手柄移动底盘选点：左摇杆 x/y、右摇杆 X 转向、A 冻结确认、B 取消；需页面在线（心跳） |
| `Auto Studio Gamepad Test` | `@TeleOp(group="Auto Studio")` | 虚拟/手柄输入台架测试（低速驱动 + 遥测回显 gp1/gp2） |

8000 控制通道（前端直连 FtcDashboard，0.5.1 实测行为）：`INIT_OP_MODE` / `START_OP_MODE` / `STOP_OP_MODE`、
`GET_ROBOT_STATUS` → `RECEIVE_ROBOT_STATUS`、`RECEIVE_GAMEPAD_STATE`（每 100–150 ms 发送两套手柄全部字段，
停止发送后约 500 ms 看门狗清零，只对 `LinearOpMode` 生效）、`GET_CONFIG` → `RECEIVE_CONFIG {configRoot}`、
`SAVE_CONFIG {configDiff}`。`@Config` 修改即时被静态字段读取（Sweeper/Turret/MecanumDrive/AutoParams 等类）。

## 5. 程序 JSON 示例

```json
{
  "schema": "team19725.auto-program.v1",
  "name": "demo-chamber-cycle",
  "teamColor": "RED",
  "params": [
    { "name": "shootTrim", "type": "number", "default": 0, "min": -50, "max": 50, "unit": "rpm", "apply": "live" }
  ],
  "paramValues": { "shootTrim": 0 },
  "poses": { "start": { "x": 0, "y": 0, "headingDeg": 0 } },
  "paths": {
    "chamber": { "version": "3.0.0", "startPoint": { "x": 56, "y": 8, "headingDeg": 90 }, "lines": [] }
  },
  "entry": "n_start",
  "nodes": [
    { "id": "n_start", "action": "motion.followPath", "args": { "path": "chamber", "maxWheelVel": 40 } },
    { "id": "n_shoot", "action": "score.cycle", "args": { "rpmTrim": { "$param": "shootTrim" } }, "timeoutMs": 4000 }
  ],
  "edges": [ { "from": "n_start", "when": "ON_DONE", "to": "n_shoot" } ]
}
```

- 边事件：`ON_DONE`、`ON_TIMEOUT`、`GATE`（`expr` 布尔表达式，`$param`/`$pose` 引用，算术/比较/布尔/集合运算符）。
- 参数 `apply`：`live` 下一控制周期生效；`nextNode` 下一节点创建时生效；`restart` 需重启程序。
  程序参数走 8081 `params.set`，`@Config` 静态标定量走 8000。
- 节点可选 `startMs`/`endMs`（时间轴窗口，0–30 s）：到 `startMs` 才开始执行，超时按 `endMs - startMs` 计。
  `motion.followPath` 的窗口在时间轴上显示为“路径”泳道中的可拖动分段块（顺序由节点声明顺序保持）。
- 路径文档 `.pp.json` 支持 `version` 3.x 与 4.x（可视化器 v4 导出 `coordinateSystem:"roadrunner"`），
  坐标系在导入时**只转换一次**；不支持 v2 与非法枚举值，错误带字段定位。

## 6. 可视化器与路径导入

- 可视化器以同源 iframe 嵌入 `/auto/visualizer/`，其内部资源（`./assets`、`/fields/*` 根别名、manifest、SW）
  由网站与机器人 8080 服务器提供；首期也可沿用可视化器自身的导出/导入文件流程。
- 一键导入桥：`RR-Visualizer-Standalone/auto-studio-bridge.js` 在 iframe 内注入「导入到 Auto Studio」按钮与
  `postMessage` 协议（`auto-studio` / `rr-visualizer`：`ping`、`load-path`、`request-export`、`ready`、`loaded`、
  `path-exported`），网站收到路径后写入路径库并校验。为此需要两处补丁：`index.html` 末尾一行桥脚本引用；压缩 bundle
  `assets/index-B0_9XJw-.js` 在锚点 `},y=Uf(v);function b()` 处插入 `window.__autoStudioRRV={app:v,parse:jf,serialize:Nf};`。
  补丁必须用 Node 按 UTF-8 写入（bundle 含 U+FEFF，PowerShell 改写会损坏它）；可视化器升级后需对新 bundle 重新打补丁并通过
  `node --check` 与 `browser-smoke.mjs` 复核。
- 路径在可视化器中编辑并导出，网站负责导入、校验、版本/段数摘要与预览；程序引用路径名即可。
- 测试调参面板：OpMode 控制台（8000）、程序参数 live/nextNode/restart 状态分区、`@Config` 面板、选点面板
  （实时位姿、记录、写入 poses、可选替换路径起点）。

## 7. 测试与验收

- T1 JVM 单测：`TeamCode/src/test/java/.../Auto/Studio/` 6 个测试套件覆盖 IR/表达式/参数时机/调度/路径 golden/
  Java 导出；fixtures 在 `TeamCode/src/test/resources/auto-studio/`。
- T2 离线前端：`cd auto-editor\web && npm run test`（Vitest，6 文件 41 用例）；`node auto-editor\scripts\browser-smoke.mjs`
  覆盖动作面板→时间轴拖动/保存/刷新保持→可视化器桥接与真实路径导入→保存校验→Mock 运行（9/9，需先 build + serve）。
- T3 台架 / T4 真机 / T5 验收：见 `docs/test-matrix.md` 与 `docs/acceptance-record.md`。
- 注意：仓库既有 `Chassis.ChassisCompensationTest#headingIntegralAccumulatesSteadyError` 与
  `Chassis.ChassisPowerLimitTest#limitedScaleFallsBackOnNaN` 两项测试当前失败，与 Auto Studio 无关，待硬件组处理。

## 8. 常见故障

| 现象 | 排查 |
|---|---|
| 页面 404 / 资源 404 | 是否执行过 `npm run deploy` 并重装 APK；机器人地址须为 `http://<ip>:8080/auto/`；`/fields/*` 由 8080 根别名提供 |
| 8081 连不上/连接立即断开 | SDK WebSocket 端口为 8080+1；连接后必须先发 `subscribeToNamespace` 订阅帧；确认 OpMode 的 8080 网页服务已启动 |
| WS 消息乱码/解析失败 | 本协议 payload 为 JSON 字符串，非 Base64；外层 `namespace` 必须是 `auto-editor`，`apiVersion` 必须为 1 |
| 程序无法运行 | 看 `error` 返回的 code/message（`PROGRAM_INVALID` 带字段路径）；确认宿主 `Auto Studio` 已运行且 `hostActive` 为 true |
| 路径方向/终点不对 | 检查 `.pp.json` 的 `version` 与 `coordinateSystem`；v4 的 roadrunner 坐标不再平移 -70.75，v3(pedro) 平移；导入只转换一次 |
| 可视化器空白/样式丢失 | 检查 `/auto/visualizer/` 与根别名资源是否部署；同源 iframe 下 SW 仅 `window.self===window.top` 时注册；强刷清缓存 |
| 虚拟手柄/键盘不动 | 8000 通道确认 OpMode 为 `LinearOpMode` 且已 START；每 100–150 ms 发送两套完整手柄字段；FtcDashboard `autoEnable` 默认 true；串口日志确认收到 `RECEIVE_GAMEPAD_STATE` |
| 手柄松手后仍动 | 停止发送约 500 ms 后看门狗应清零；确认使用 0.5.1 且测试 OpMode 不是迭代式 |
| PickPose 不动/断流 | 页面需保持 8081 连接并每秒发送 `pick.heartbeat`；2 s 无心跳即自动零输出并退出；检查 `pick.state` 的 `link/active/valid` 标志 |
| 参数不生效 | `live` 在下周期生效、`nextNode` 下一节点创建时生效、`restart` 需重启程序；越界/类型错误会被拒绝 |
| Java 导出编译失败 | 运行 `auto-editor\scripts\compile-gate.ps1`；生成源码在 `TeamCode/build/generated/auto-studio/java/`，不会覆盖手写文件 |
| Dashboard 冲突 | 8080 `/dash` 与 `/auto` 共存；8000 为 FtcDashboard 独立 NanoWSD，不依赖 8081 |

## 9. 已知限制与回退

- 可视化器内部为压缩产物，仅通过 `window.__autoStudioRRV` 暴露的 `app/parse/serialize` 做桥接；可视化器升级后需复核桥脚本。
- 表达式为约定子集（见 `Expr.java` / `web/src/ir/expr.ts` 同一组用例），不支持任意 Java 代码。
- 硬件端指标（台架/真机：无 DS 控制、手柄看门狗、PickPose、真机黄金路径等）需要实机验证，结果记录在
  `docs/test-matrix.md` / `docs/acceptance-record.md`。
- 回退：
  1. 停用直接测试：不运行/不使用 8000 控制面板即可；`Auto Studio Pick Pose`/`Auto Studio Gamepad Test` 不启动即无影响；
     它们不修改任何持久化标定。
  2. 回退到手动/旧自动流程：停止使用 `Auto Studio` OpMode，改用现有手写 `@Autonomous`（如 `Auto/OpModes` 下的例程）；
     新包 `Auto/Studio` 与旧 `Auto/AutoEditor`（已从源码集排除）互不引用。
  3. 代码回退：`git revert` 对应提交（见 `git log --oneline`），或切回分支基点；机器人端 `assets/auto/` 可由旧提交重新部署。
     删除 `TeamCode/src/main/assets/auto/*` 即移除网页（不影响手动 OpMode）。

## 10. 提交记录（节选）

- `2aa6ff60` 时间轴时间窗（`startMs/endMs`）与可视化器桥接
- `575588c2` 服务器/宿主 OpMode/程序存储
- `50f6f2bc` IR/表达式/参数/调度测试与 `ParamSpec` 校验修正
- `eeee6e07` 路径 golden / 程序 fixtures / 调度测试
- `1805146e` Java 导出编译门禁（golden fixture + 生成源码独立目录）
- `3cf9220a` W7：PickPose/GamepadTest OpMode、链路心跳/订阅计数、LinearOpMode 宿主
- `46d100e9` 前端重写（React + TS + Vite，Mock/机器人传输、时间轴路径泳道、可视化器 iframe、8000 面板）
- `cdf06856` 时间轴布局修复、可视化器桥 bundle 修复与部署产物更新
- 其他提交见 `git log --oneline`（文档、冒烟脚本等）。
