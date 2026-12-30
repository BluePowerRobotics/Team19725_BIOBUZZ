# Auto Studio v2 测试矩阵与运行记录

> 依据 `new-project-plan.md` §5。状态随时间更新；提交前以 `git log` 为准。
> 最近更新：2026-12-31（收尾：前端交付 + 浏览器端到端复验）

## T1 JVM 单元测试（每次提交，已自动化）

运行：

```powershell
$env:JAVA_HOME = "C:\Program Files\Java\jdk-20"
.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.Auto.Studio.*" --console=plain
```

| 测试类 | 用例数 | 覆盖 | 状态 |
|---|---|---|---|
| `StudioCoreTest` | 11 | JSON 解析/序列化、表达式运算与错误、Schema/引用/枚举校验、Node/Edge/Param 规范化 | 通过 |
| `StudioProgramParserTest` | 11 | 根字段校验、未声明参数/未知动作/坏引用/非法边、时间窗 `startMs/endMs`、循环/不可达告警 | 通过 |
| `StudioRuntimeParamsTest` | 10 | 默认值/类型范围/枚举、`live`/`nextNode`/`restart` 生效边界、覆盖值合法性 | 通过 |
| `StudioProgramRunnerTest` | 15 | 顺序/事件边/GATE/超时/取消、非法切换保留旧程序、状态序列、超时重试、假时钟 | 通过 |
| `StudioPathJsonLoaderTest` | 34 | `.pp.json` v3/v4、5 条 route × 4 种 headingMode、切线、reversed、wait、sequence/compound、v2/非法值拒绝、坐标系单次转换、3 份真实 v3 导出（HiveDown / PushGroundBall / ParkAfterHiveDown） | 通过 |
| `StudioJavaPrinterTest` | 7 | 最小/带参数/带路径/条件超时程序导出源码快照与关键片段、命名/包名清洗、生成文件独立目录 | 通过 |

**Java 导出真实编译门禁**（`auto-editor/scripts/compile-gate.ps1` / `.sh`）：

- 使用 `TeamCode/src/test/resources/auto-studio/programs/` 的 golden 程序（最小、带路径+参数、条件/超时）导出 3 个 `@Autonomous` 类；
- 输出到 `TeamCode/build/generated/auto-studio/java/`（独立源码集，不覆盖手写文件），随后运行
  `compileDebugJavaWithJavac`；校验 3 个 `.class` 产物与 `@Autonomous` 注解；
- 2026-12-30 结果：PASS（3 文件 → 3 类）。脚本通过 `-ExecutionPolicy Bypass` 运行。

**仓库既有测试**：全量 `testDebugUnitTest` 运行 187 用例中 2 个与 Auto Studio 无关的既有用例失败：
`Chassis.ChassisCompensationTest#headingIntegralAccumulatesSteadyError`（expected -0.05 but was -0.051）、
`Chassis.ChassisPowerLimitTest#limitedScaleFallsBackOnNaN`（expected 0.4 but was 0.7）。非阻断项，已记录。

## T2 离线前端 / 端到端（web 重写完成后）

| 项 | 命令/方式 | 状态 |
|---|---|---|
| TS 单元（IR 校验、表达式、参数语义、时间轴 lane、协议编解码、导出） | `npm run test`（Vitest，node 环境） | 通过：6 测试文件 41 用例（2026-12-31，web-dev 交付后复核） |
| 离线端到端（MockTransport）：创建程序 → 动作面板/参数表单 → 导入 `.pp.json` → 校验错误 → 保存/导出/导入 → Mock 运行 → 调参状态 → 选点 UI 模拟 | `node auto-editor/scripts/browser-smoke.mjs`（headless Edge/CDP，需先 `npm run build` + `npm run serve`） | 通过 9/9（2026-12-31）：动作面板；时间轴路径块右柄拖动 1.5→12.1 s、保存后刷新仍为 1.50/12.10 s；可视化器桥就绪（`__autoStudioRRV.app/parse/serialize`）；2 份真实 v3 路径（hivedown / pushgroundball）经导出桥导入 v4.0.0，程序校验通过并保存；8000 面板渲染；Mock 运行 RUNNING→DONE |
| 构建与静态预览 | `npm run build`、`npm run serve`（`http://127.0.0.1:4173/auto/`） | 通过：`tsc --noEmit` + Vite 产出 `dist/`，`/auto/`、桥与可视化器资源 200 |
| 机器人端静态部署 | `npm run deploy` → `TeamCode/src/main/assets/auto/`（45 文件），APK 重装后 `http://<ip>:8080/auto/` | 产物已同步（离线预览验证通过）；重装 APK 后 8080 实机访问待台架 |
| 可视化器 iframe 资源 | `/auto/visualizer/`、`/fields/*` 根别名、`./assets`、SW scope、manifest | 通过（离线同源 iframe）：修复压缩 bundle 补丁编码/语法错误后桥接就绪，真实路径导入成功 |

## T3 台架集成（轮子垫高/机构卸载）— 需实机，待填写

| 项目 | 期望 | 结果/证据 |
|---|---|---|
| 无 DS：8000 列表/INIT/START/STOP、状态与错误实时显示 | AC-07 | 未执行（需机器人） |
| 虚拟手柄注入 100–150 ms 连续发送，两套手柄字段完整；停发约 500 ms 归零 | AC-08 | 未执行 |
| 热调参：程序 `live` 下周期生效 / `nextNode` 下一节点 / `restart` 需重启；非法新程序保留旧程序 | AC-09 | JVM 已验证语义；实机待执行 |
| `@Config` 修改即时被控制回路读取（8000 GET_CONFIG/SAVE_CONFIG，0.5.1 仅 configDiff） | AC-09 | 未执行 |
| PickPose 驱动底盘、记录位姿写入 poses（可选替换路径起点）、停止/取消/断流后零输出 | AC-10 | 未执行 |
| 断流/超时/异常安全态（零输出、炮台收拢、集球停止） | W2/W7 | 未执行 |

## T4 真机低速 / 黄金路径演示 — 需实机，待填写

| 项目 | 期望 | 结果/证据 |
|---|---|---|
| 黄金路径端到端（导入真实 `.pp.json` → 运行 → 停靠/动作） | AC-11 | 未执行 |
| 生成 Java 与解释执行节点顺序/最终结果一致性（约定容差） | AC-06 | 未执行（需台架对比） |
| 急停与恢复演练 | AC-12 | 未执行 |

台架记录表字段：日期、构建提交、APK 版本、OpMode、现象、结果、异常/截图/日志位置。

## T5 验收清单状态

| 编号 | 验收项 | 状态 | 说明 |
|---|---|---|---|
| AC-01 | 新包独立编译通过，不引用旧 AutoEditor；干净 checkout 可复现 | 基本通过（待干净环境复核） | `JAVA_HOME=jdk-20` 编译成功；新包无旧 `AutoEditor` 引用；旧 `Auto/AutoEditor`、旧 `AutoRoutine` 已从源码集排除 |
| AC-02 | 合法样例通过、非法样例（缺字段/坏引用/越界/未声明参数/未知 action/非法边）被拒并定位 | 通过（JVM + 前端 T2） | `StudioProgramParserTest`/`StudioCoreTest`；前端 `validator` 对齐后端并用于 Mock 保存拒绝，`browser-smoke` 校验通过 |
| AC-03 | 路径 5 route × 4 headingMode、reversed、切线、wait、compound/sequence fixture 与可视化器 RR Java 语义一致；v2/非法值拒绝 | 基本通过（loader golden + 前端桥导入） | `StudioPathJsonLoaderTest` 34 用例（含 3 份真实 v3 导出）；fixtures 在 `TeamCode/src/test/resources/auto-studio/paths/`；`browser-smoke` 2 份真实路径经导出桥导入 v4.0.0 |
| AC-04 | 网站嵌入可视化器 PC/机器人端可加载；其导出的 `.pp.json` 可经网站导入并被程序引用 | 基本通过（开发机离线） | 离线同源 iframe 加载、桥接就绪，2 份真实路径经导出入库并保存；机器人端 8080 页面部署产物已同步，待重装 APK 后复核 |
| AC-05 | 最小/带路径+参数/条件超时程序导出 Java 编译通过，生成类为 `@Autonomous` | 通过 | compile-gate 3/3 PASS |
| AC-06 | 解释执行与导出 Java 在台架上节点顺序/最终结果一致 | 待实机 | 需台架对比 |
| AC-07 | 无 DS 可列出 OpMode、INIT/START/STOP，状态/错误实时显示 | 待实机 | 8000 通道已由前端实现，待验证 |
| AC-08 | 虚拟/键盘或协议手柄输入被 LinearOpMode 正确读取；停发约 500 ms 归零；Gamepad1/2 验证 | 待实机 | 三个 OpMode 均为 LinearOpMode |
| AC-09 | `@Config` 即时生效；参数 live/nextNode/restart 生效；非法新程序被拒且旧程序保留 | 部分通过（JVM 语义）；实机待执行 | `StudioRuntimeParamsTest`/`StudioProgramRunnerTest` |
| AC-10 | 手柄选点 OpMode 控制底盘并写 poses（可选替换路径起点）；停止/取消/断流零输出 | 待实机 | `PickPoseOpMode` 已实现 2 s 链路心跳与零输出 |
| AC-11 | 黄金路径端到端演示并留存记录 | 待实机 | 需真机低速 |
| AC-12 | 使用/排障/安全文档与回退说明交付；已知限制评审 | 通过（文档已交付并补全限制/回退） | 见 `README.md`、本文件、`acceptance-record.md`；真机项仍未执行并如实标注 |

## 已知非阻断限制

- 可视化器为压缩产物，桥接依赖 `window.__autoStudioRRV`（`app/parse/serialize`）；其内部升级后需复核。
- 表达式为约定子集，不支持任意 Java 代码/副作用。
- 以上实机项需要场地与机器人，未在开发机上伪造结果。
