# AutoEditor 技术调研底稿（2026-12-30）

> 这些是写入目标书/计划书前的原始调研要点，供新电脑实现时查证。涉及版本与 PR 状态以 2026-12-30 的查询结果为准，落地前需再次核对最新 release。

## 1. FtcDashboard：端口、控制协议、虚拟手柄、@Config

### 1.1 网络与端口

- 结构化通信走 **WebSocket / 8000 端口**（FtcDashboard 自带的 NanoWSD HTTP + WS 服务）。
- 控制面板 UI：`http://<机器人IP>:8080/dash`。
- 机器人端 SDK 自带 CoreRobotWebServer：**8080** 用于静态页面/管理（`/dash` 与计划中的 `/auto/`），**8081** 是原生 WebSocket，计划使用命名空间 `auto-editor`。
- 当前团队依赖：`TeamCode/build.gradle` 第 55 行 `com.acmerobotics.dashboard:dashboard:0.5.1`。FtcDashboard 0.6.0（检索时为 2026-05-16 左右的 release）新增 **Gamepad View**（PR #214 已合并）。

### 1.2 直接控制 OpMode（不接 Driver Station）

Dashboard 通过 WebSocket 文本/JSON 消息控制 OpModeManager：

| 方向 | type | payload / 行为 |
| --- | --- | --- |
| 客户端 → 机器人 | `INIT_OP_MODE` | `{ opModeName }` → `opModeManager.initOpMode(name)` |
| 客户端 → 机器人 | `START_OP_MODE` | `startActiveOpMode()` |
| 客户端 → 机器人 | `STOP_OP_MODE` | `requestOpModeStop()` |
| 机器人 → 客户端 | `RECEIVE_ROBOT_STATUS` | 含 `enabled`、`available`、`activeOpMode`、`activeOpModeStatus`、`warningMessage`、`errorMessage`、`batteryVoltage` 等状态字段 |
| 机器人 → 客户端 | `RECEIVE_OP_MODE_LIST` | `{ opModeInfoList: [{ name, group }, ...] }` |
| 客户端 → 机器人 | `GET_CONFIG` / `SAVE_CONFIG` | `SAVE_CONFIG { configDiff, configRoot }`；机器人回 `RECEIVE_CONFIG` |
| 客户端 → 机器人 | `RECEIVE_GAMEPAD_STATE` | 见 1.3 |

- Dashboard 需开启 **autoEnable** 才接受 `START_OP_MODE` 等控制类消息；未开启时只接受 `GET_ROBOT_STATUS` 之类的查询。计划书要求直接测试前显式检查该开关状态。
- 该路径能在没有 Driver Station 连接的情况下完成 OpMode 的 init/start/stop；**没有比赛计时器、没有 Autonomous 阶段选择**，不属于比赛合法流程，只能用于调试。
- 团队 `TeleOpMainBase`（`TeamCode/.../base/TeleOpMainBase.java` 约第 94 行）继承 `LinearOpMode`，`AutoProgramOpMode` 同样继承 `LinearOpMode`，符合注入前提。

### 1.3 手柄注入

- 设置当前 dashboard 版本 `0.5.1` 中，`FtcDashboard.updateGamepads` 只在满足 `opMode.gamepad1.getGamepadId() == Hardware.Gamepad.ID_UNASSOCIATED (-1)`（gamepad2 同理）时，才把 dashboard 收到的手柄状态写进 `opMode.gamepad1/gamepad2`。
- 看门狗：约 **500 ms** 没收到新的手柄状态就把手柄归零；客户端需以约 **100–150 ms** 周期持续发送心跳（0.6.0 Gamepad View 已内置持续心跳）。
- 0.5.1 的 `sendGamepadState` 只在状态变化时发送——若坚持发送变化值，看门狗会在 500 ms 后把手柄清零；这是 0.6.0 修复的相关问题之一（反写/节流 bug）。
- 注入只对 **LinearOpMode** 生效：迭代式 OpMode 的 `internalPreUserCode` 每轮会从 SDK 的 `latestGamepad` 覆盖回去（已在本机缓存的 SDK 11.0.0 源码核对；PR #237 “Deliver dashboard gamepads to iterative op modes” 尚未合并）。项目声明的 SDK 版本为 12.0.0。
- 0.5.1 的 Dashboard 网页只转发浏览器物理手柄（Gamepad API `navigator.getGamepads`，要求安全上下文/浏览器支持，通常用 Start+A / Start+B 映射到 gamepad1/2），**没有虚拟屏幕手柄**。
- **0.6.0 的 Gamepad View**：网页上提供可点击按钮、可拖动摇杆、扳机滑条；选择 gamepad1/gamepad2 或两者；支持配置键盘映射；检测到物理手柄连接后自动禁用虚拟输入；持续发送心跳。这满足“手柄选取位置（PickPose）”的直接测试需求。
- 自定义 WebSocket 客户端也可以直接发送 `RECEIVE_GAMEPAD_STATE` 驱动，适合脚本化测试。

`RECEIVE_GAMEPAD_STATE` 的 JSON 字段（写入/读取时的形态）：

```json
{
  "type": "RECEIVE_GAMEPAD_STATE",
  "gamepad1": {
    "left_stick_x": 0.0, "left_stick_y": 0.0,
    "right_stick_x": 0.0, "right_stick_y": 0.0,
    "left_trigger": 0.0, "right_trigger": 0.0,
    "dpad_up": false, "dpad_down": false, "dpad_left": false, "dpad_right": false,
    "a": false, "b": false, "x": false, "y": false,
    "guide": false, "start": false, "back": false,
    "left_bumper": false, "right_bumper": false,
    "left_stick_button": false, "right_stick_button": false,
    "touchpad": false
  },
  "gamepad2": { }
}
```

### 1.4 @Config 热调参机制

- FtcDashboard 用反射收集 `@Config` 标注类中的 **public static 非 final 字段**，支持基本类型、String、枚举、数组及嵌套配置对象。
- 网页读取/修改字段值后，通过 8000 端口的 `GET_CONFIG` / `SAVE_CONFIG { configDiff, configRoot }` 回写机器人；浏览器端也有 `@Config` 面板，不依赖 Driver Station。
- 团队代码中约 200 个类带 `@Config`，`gamepad1` 相关引用约 291 处；这些多为全局标定/调试参数，**不适合**承载“每个自动程序/每个动作节点”的可变参数。
- 新系统分层：`@Config` 管全局标定；`ParamSpec`/`RuntimeParams` 管程序参数。`ParamSpec.apply` 三种生效时机：`live`（运行中下周期生效）、`nextNode`（下一个动作节点生效）、`restart`（重跑当前程序生效）。

## 2. 现有代码与接口统一调研（摘要）

### 2.1 仓库状态与合并丢失

- 当前 `auto-editor` @ `2ed342b`。对比此前提交 `1e48df2`，合并后丢失了 13 个旧 AutoEditor core 文件及约 62 个 auto-editor 相关文件；旧 AutoEditor 的 import 已断，当前基线无法编译。
- 团队 `TeamCode` 中已有约 200 个 `@Config` 类（多为调参类），新系统按 D1 重写，不依赖恢复旧实现。

### 2.2 统一接口的输入/输出与 `.pp.json`

- 外部路径工具：`auto-editor/RR-Visualizer-Standalone/` 可视化器（Pedro Pathing Visualizer 的 Road Runner 适配构建）。
- 可视化器导出的 `.pp.json`（v3.0.0）经新 `PathJsonLoader` 直接消费；当前只有其构建产物，没有源码（README 声称源码在独立仓库 `tools/pedro-visualizer` 的 `rr-paths` 分支，本工作区 `tools/` 下只有调参相关内容，不存在该源码）。
- 目标同源双出口：同一 IR 供 JSON 解释执行与 Java 导出；动作注册表与参数语义共享。

### 2.3 计划中的接口契约

- 程序 JSON：`AutoProgram v1`，schema 常量 `team19725.auto-program.v1`；顶层含 `name`、`teamColor`、`params[]`、`paramValues`、`poses`、`paths`（id→原样 `.pp.json` 文档）、`entry`、`nodes[{id,action,args,timeoutMs?}]`、`edges[{from,when: ON_DONE|ON_TIMEOUT|GATE,to}]` 等。未知顶层字段忽略并告警、保留原值；未知语义枚举报错。
- `ParamSpec`：`name`、`type`（number/integer/boolean/string/enum）、`default`、`min`/`max`/`step`、`unit`、`options`、`apply`（live/nextNode/restart）、`description`。
- `ActionDescriptor`：`id`、`title`、`category`、`params`、`events`、`description`；纯数据。`ActionFactory` 生成 Road Runner `Action`，live 参数通过 `RuntimeParams` 每周期读取。
- 通道：机器人 8080 `/auto/` 静态页、PC 离线本地服务、同源 iframe 可视化器、8081 原生 WS namespace `auto-editor` 帧 `{namespace,type,payload}`（`apiVersion:1`）、FtcDashboard 8000 控制/调参/手柄、机器人端程序存储、`.autoprogram.json` 交换、`.pp.json` 导入、导出 Java 下载后在开发机编译。
- 直接测试语义：控制通道 INIT/START/STOP；数据通道 `program.run` 仅指定程序/热重启；手柄心跳/看门狗仅 LinearOpMode；运行中更新程序先校验、失败保留旧程序；参数按 apply 上报；`PickPoseOpMode` 为 LinearOpMode，低速/断流有安全处理；导出 Java 不参与热更新。

## 3. 可视化器构建产物分析（RR-Visualizer-Standalone）

### 3.1 文件与运行方式

- 28 个文件、约 1.19 MB；入口 `index.html` 引用 `./assets/index-B0_9XJw-.js`（约 359 KB）和 `./assets/index-CjN5Z_k-.css`；`assets/` 下另有 core/engine-javascript/java/kotlin 等 chunk；`fields/` 下有场地图片（decode.webp 等）；包含 `manifest.webmanifest`、`sw.js`（Service Worker）、`serve.ps1`、`Start-RR-Visualizer.cmd`。
- 技术栈为编译后的 Svelte 应用（标题 Pedro Pathing Visualizer）；`README.txt` 声称支持 Road Runner 语义的路由（`strafeTo`/`splineTo`/`lineToX`/`lineToY`/`turn` 等），位姿含 X/Y/HEADING，heading 模式 Tangent/Constant/Linear/Spline，`reversed`→`setReversed`，可导出 RR Java/points/JSON/图片/GIF；README 还称版本与 Auto Editor 顶栏按钮内嵌版本一致，但当前 `auto-editor/web` 中没有可视化器引用。
- 当前 `auto-editor/web` 是 React/TS 前端（App.tsx、components、model、store、transport mock 等，约 23 个文件），尚未接入可视化器。`TeamCode/assets/auto` 下目前只有旧构建 `index.html` + `assets/index-CD54BREh.js`（约 292 KB）+ CSS。

### 3.2 导出 JSON（`.pp.json`）格式要点

- bundle 内版本常量 `Af="3.0.0"`；导出函数 `Nf` 生成 `JSON.stringify({version: Af, timestamp: new Date().toISOString(), ...e}, null, pretty ? 2 : undefined)`，下载文件名为 `${name}.pp.json`。
- 文档主要字段：`startPoint`、`lines`、`shapes`、`sequence`、`fieldPoints`、`robot`、`activePaths`。
- `startPoint`：`{x, y, headingDeg, name?, locked?}`，默认约 `{x: 56, y: 8, headingDeg: 90, locked: false}`。
- 原子线（`kind:"atomic"`）基础字段：`id`、`color`、`name`、`locked`、`waitBefore`、`waitAfter`、`waitBeforeMs`、`waitAfterMs`、`waitBeforeName`、`waitAfterName`（新版等待以 ms 计）；路径字段 `kind:"atomic"`、`route`、`headingMode`、`endPoint{x,y,headingDeg}`、`endTangentDeg?`、`beginTangentDeg?`、`reversed:true?`。
- 复合线 `kind:"compound"` 含递归 `segments`。
- `sequence` 条目：`{kind:"path", lineId}` 及等待条目；默认由 lines 推导。
- `robot` 字段：`forwardVelocity`、`strafeVelocity`、`aVelocity`、`kFriction`、`rLength`、`rWidth`、`drivetrainOffsetX`、`drivetrainOffsetY`、`safetyMargin`、`maxAcceleration`、`maxDeceleration`。另有 `shapes`/`fieldPoints`/`activePaths` 等场地标注。
- 导出动作：`export.java`、`export.points`（Road Runner 航点）、`export.json`（`.pp.json`）。文件管理使用浏览器 `localStorage`：键 `pp_files`、会话恢复键 `pedro_session_recovery_v1` 等。
- 现有代码生成函数链：`Xv(e,t,n='class',r=false,i='AutoPath')`、`Zv(e,t,n=false)`、`Lv(e,t,n)`、`Yv(...)`；`Fv` 决定是否先插入 `setTangent`（当 `beginTangentDeg` 为数字）或 `setReversed`（reversed 时）。计划书接口冻结前仍需抽取并核对最终 Java 生成逻辑与坐标变换（特别是 heading 的单位/参考系、机器人初始位姿与应用点）。

### 3.3 嵌入约束（决定性）

- 全 bundle 搜索未发现宿主 `postMessage` 桥接/`addEventListener("message")`（仅打包进来的第三方代码里有无关 `postMessage`）；因此黑盒 iframe 无法直接与父页面通信，首期采用“下载 `.pp.json` → 网站文件选择导入”（D8）。
- 资源含根绝对路径 `/fields/...`、相对 `./assets`、`manifest.webmanifest`、`sw.js`；Service Worker 注册与作用域在子路径部署时需要专门规划（`/auto/visualizer/` 等）。若后续要一键联动，需要拿可视化器源码添加宿主桥。
- 以上嵌入与坐标语义均列入 W1 待验证项，不应在未验证前写成既定事实。

## 4. 目标书 / 计划书关键数字

- 估算：约 **50–69 人日**；2 名开发者并行约 **9 周**，单人约 1.6–1.9 倍。
- 里程碑：M0 第 1 周末；M1 第 4 周末；M2 第 6 周末；M3 第 8 周末；M4 第 9 周末（M4 为真机硬化与验收）。
- 验收：AC-01–AC-12；测试分层 T1–T5；风险 R1–R12；WBS W1–W8（工作量见计划书 §2）。
- 启动后前五个动作见计划书 §8；首个动作即 W1 的契约冻结、编译基线处理与三个 spike。

## 5. 待验证项（未在今晚执行）

1. FtcDashboard 0.6.0 与现有项目/Android Studio 环境的兼容性、是否必须升级 SDK 或 Gradle 依赖；若不可用，评估自建 WS 桥接成本（R3）。
2. 0.6.0 Gamepad View 与团队现有 `TeleOpMainBase`、新 `AutoProgramOpMode`/`PickPoseOpMode` 的实际注入与看门狗行为。
3. 机器人 8081 原生 WebSocket 的帧编码细节（项目声明 SDK 12.0.0，需实测 payload 是否 Base64 编码、namespace 握手/广播格式）。
4. iframe 子路径部署（`/auto/visualizer/`）下绝对 `/fields/*` 资源、相对 `./assets`、manifest 与 Service Worker 的作用域处理。
5. `.pp.json` 与机器人定位坐标系（场地坐标 vs 机器人局部坐标、in/deg 与 RR 内部单位）的转换，仅允许在 loader 边界做一次权威转换。
6. 旧 AutoEditor 基线的隔离/删除方案及其对构建脚本、依赖的影响（当前提交编译不过，先建立可重复的构建基线）。
