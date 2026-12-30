# Auto Studio v2 验收记录（归档）

> 分支 `auto-editor`；本轮记录时间 2026-12-30 ~ 2026-12-31（开发机，Windows）。
> 真机/台架项（AC-06/07/08/10/11 及 AC-09 的实机部分）尚未执行，不在此记为通过。

## 1. 本轮可验证证据（开发机）

| 命令 | 结果 |
|---|---|
| `$env:JAVA_HOME='C:\Program Files\Java\jdk-20'; .\gradlew.bat :TeamCode:compileDebugJavaWithJavac --console=plain` | `BUILD SUCCESSFUL`（PowerShell 因 stderr 警告报 exit 1，属已知现象） |
| `.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.Auto.Studio.*"` | 6 个套件 88 用例全部通过（Core 11 / Parser 11 / RuntimeParams 10 / Runner 15 / PathJsonLoader 34 / JavaPrinter 7） |
| 全量 `testDebugUnitTest` | 187 用例，2 个既有 Chassis 用例失败（非本功能；见 `test-matrix.md`） |
| `powershell -NoProfile -ExecutionPolicy Bypass -File auto-editor\scripts\compile-gate.ps1` | PASS：3 个 golden 程序导出 3 个 `@Autonomous` 类并编译出 `.class` |
| `npm run test`（前端 Vitest） | 通过：6 测试文件 41 用例（2026-12-31，web-dev 交付后复核） |
| `npm run build`（`tsc --noEmit` + Vite） | 通过：`dist/index.html` 0.58 kB、css 28.94 kB、js 396.80 kB（gzip 6.39 / 118.86 kB） |
| `npm run serve`（`http://127.0.0.1:4173/auto/`） | 通过：`/auto/`、可视化器、桥脚本、`/fields/*`、根别名资源返回 200 |
| `npm run deploy` | 通过：45 个文件写入 `TeamCode/src/main/assets/auto/`（未复制 `sw.js` 到根） |
| `node auto-editor\scripts\browser-smoke.mjs`（headless Edge/CDP） | 通过 9/9：动作面板；时间轴路径块右柄拖动 1.5→12.1 s 且保存后刷新保持 1.50/12.10 s；可视化器桥就绪；2 份真实 v3 路径（hivedown / pushgroundball）经导出桥导入 v4.0.0、校验通过并保存；8000 面板渲染；Mock 运行 RUNNING→DONE |

## 2. 前端/集成验收

- [x] `auto-editor/web` `npm run test` 通过（6 文件 41 用例）
- [x] `npm run build` 生成 `dist/`，`npm run serve` 下 `http://127.0.0.1:4173/auto/` 离线 Mock 全流程（`browser-smoke.mjs` 9/9 通过）
- [x] `npm run deploy` 同步 45 个文件到 `TeamCode/src/main/assets/auto/`（离线预览验证资源与页面可加载）
- [ ] 重装 APK 后 `http://<robot-ip>:8080/auto/` 实机访问（部署产物已就绪，待台架）
- [x] 可视化器 iframe（`/auto/visualizer/`）加载、资源 `/fields/*` 200、同源 SW 不自注册于 iframe（离线预览实测）
- [x] 从可视化器导出真实 `.pp.json`（2 份真实 v3 经可视化器桥导出为 v4.0.0）→ 网站导入校验 → 被程序引用（`demo-path`）并保存
- [x] 时间轴「路径」泳道：`motion.followPath` 路径块右柄拖动调整终点 1.50 s → 12.10 s（100 ms 吸附），时间写入 `startMs`/`endMs`，保存后刷新页面仍为 1.50/12.10 s
- [ ] 8000 控制：无 DS 列表/INIT/START/STOP、状态实时、虚拟手柄（gp1/gp2）与看门狗（前端面板已实现并在离线 Mock 渲染通过；实机联调待台架）
- [ ] PickPose：手柄移动、A 记录、B 取消、2 s 断流零输出、写入 poses（可选替换路径起点）（OpMode 已实现；实机待台架）
- [ ] 台架 + 真机：黄金路径演示、生成 Java 与解释执行一致性、急停与恢复

## 3. 已知限制

- 可视化器为压缩产物，桥接依赖注入的 `window.__autoStudioRRV`（`app/parse/serialize`）；桥补丁打在 `index-B0_9XJw-.js` 的锚点
  `},y=Uf(v);function b()` 处，并用 Node 按 UTF-8 写入（PowerShell 改写会损坏 bundle 中的 U+FEFF）。可视化器升级后需重新打补丁并复核 `__autoStudioRRV`。
- 浏览器端到端仅覆盖开发机离线 Mock（headless Edge/CDP）；机器人端 8080 页面、8000 控制回路、PickPose、台架/真机项均未执行，不记为通过。
- 表达式为约定子集（`Expr.java` / `web/src/ir/expr.ts` 共用用例），不支持任意 Java。
- 仓库既有 2 个 Chassis 单测失败与本项目无关，未修复（避免越界改动）。
- Gradle 8.9 + JDK 20 为当前环境约束；JDK 25 无法运行 Gradle 8.9。

## 4. 回退说明

1. **停用直接测试**：不启动 `Auto Studio Pick Pose`、`Auto Studio Gamepad Test`，不连接 8000 控制面板即可；它们无持久化副作用。
2. **停用新自动**：不运行 `Auto Studio` OpMode，改用手写 `@Autonomous`（`Auto/OpModes` 等）。
3. **代码回退**：按 `git log --oneline` 用 `git revert <commit>` 撤销对应提交；旧 `Auto/AutoEditor` 已在 `TeamCode/build.gradle`
   的 `sourceSets` 中排除，从未恢复引用。
4. **机器人端网页回退**：还原 `TeamCode/src/main/assets/auto/` 到上一提交，或删除其中新前端产物；APK 重装后生效。

## 5. 测试数据位置

- 路径 fixtures：`TeamCode/src/test/resources/auto-studio/paths/`
- 程序 fixtures：`TeamCode/src/test/resources/auto-studio/programs/`
- 生成 Java 门禁产物：`TeamCode/build/generated/auto-studio/java/`（不提交）
- 本文件与 `test-matrix.md` 随迭代更新。
