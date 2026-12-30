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
| `npm run test`（前端 Vitest） | 待 web-dev 交付后运行（见 §2） |
| `npm run build` / `npm run serve` / `npm run deploy` | 待运行（见 §2） |

## 2. 前端/集成验收（待补全）

- [ ] `auto-editor/web` `npm run test` 通过
- [ ] `npm run build` 生成 `dist/`，`npm run serve` 下 `http://127.0.0.1:4173/auto/` 离线 Mock 全流程
- [ ] `npm run deploy` 同步到 `TeamCode/src/main/assets/auto/`，重装 APK 后 `http://<robot-ip>:8080/auto/` 可访问
- [ ] 可视化器 iframe（`/auto/visualizer/`）加载、资源 `/fields/*` 200、SW scope 无冲突
- [ ] 从可视化器导出真实 `.pp.json`（至少 2 份）→ 网站导入校验 → 被程序引用并保存
- [ ] 时间轴「路径」泳道：`motion.followPath` 分段块可拖动/调起止，时间写入 `startMs`/`endMs`，保存/重新载入不丢
- [ ] 8000 控制：无 DS 列表/INIT/START/STOP、状态实时、虚拟手柄（gp1/gp2）与看门狗
- [ ] PickPose：手柄移动、A 记录、B 取消、2 s 断流零输出、写入 poses（可选替换路径起点）
- [ ] 台架 + 真机：黄金路径演示、生成 Java 与解释执行一致性、急停与恢复

## 3. 已知限制

- 可视化器为压缩产物，桥接依赖注入的 `window.__autoStudioRRV`；可视化器升级后需复核 `index.html` 补丁点。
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
