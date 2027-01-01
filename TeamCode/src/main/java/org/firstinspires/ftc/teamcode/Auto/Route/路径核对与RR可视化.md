# 现有 Auto 固定路径 · 对照程序核对 + RR-Visualizer 可视化

> 依据：`Auto/Route/<组>/path*.java`（Road Runner 可视化器生成文件）、同组 `*PathJsonData.java`、
> `PathEngine.java`、`RoutinePathDataBase.java`、`RouteKey.java`、`AutoRoutes.java`、`Auto/OpModes/**`。
> 坐标一律是 `path*.java` 原始值（生成文件帧 = Pedro 帧 − 70.75）；下发前经 `RoutinePathDataBase.toFieldFrame()`。
> 图：用 RR-Visualizer-Standalone 1 实际渲染（`index.html` → 注入工程快照 → 截图 SVG 场地），红/蓝各一张，左红右蓝。

## 1. 逐条核对结论（对用户列表的校对）

| # | 路径 | 表格里的几何/段构成 | 表格速度 | 代码实际 | 结论 |
|---|---|---|---|---|---|
| 1 | ParkMirrorY | ✓ 2 段 | 47 | `PARK_MAX_VEL=47` ✓ | 几何✓；生成文件段1后的 `waitSeconds(2.5)` 被丢弃（JSON 类显式忽略） |
| 2 | ShootAndParkMirrorY | ✓ 1 段 | 47 | ✓ | ✓（起点精确值 x=-37.822041） |
| 3 | HiveDown | ✓ 3 段 | **26 in/s** | `HIVE_DOWN_MAX_VEL = LONG_PATH_MAX_VEL = 54`；生成文件里的 `MinVelConstraint(26)` **不下发** | **需修正：实际 54** |
| 4 | ParkAfterHiveDown | ✓ 3 段 | — | `…MAX_VEL = LONG_PATH_MAX_VEL = 54` | 补 54 |
| 5 | PushGroundBall | ✓ 3 段 + reversed | 54 | 54 ✓；seg1/2 的 `MinVelConstraint(26)` 不下发；`waitSeconds(2.5)` 忽略 | ✓ |
| 6 | TakeGroundBall | ✓ 4 点 + turnTo(40°) + reversed | 54 | 54 ✓；`waitSeconds(3.0)` 忽略；`-909090°` 保留原样 | ✓（见 2-3 条说明） |
| 7 | Routine / path1 | ✓ 5 点 + turnTo(10°) + reversed | 54 / 47 | toSecond=54、continue=47、parking=54 ✓ | ✓ |
| 8 | Routine / Path3new | ✓ 2 段 + `segs3Back()` | 54 | 54 ✓（生成文件的 26 约束丢弃）；返程 2 段 ✓ | ✓（返程航向描述需修正，见 2-4） |
| 9 | RoutinePushGroundBall | ✓ 7 点 + 2×turnTo + 3×reversed | 54 | toSecond/3ToFirst/3Back=54，continue/parking=**47** | **补 47（分段两种速度）** |

### 1.1 RouteKey 数量

代码实际是 **32 个键**（不是 38）：ParkMirrorY 4（PARK_SEG1/SEG2/LAST_SEG/FULL）+ ShootAndParkMirrorY 1 +
HiveDown 3 + ParkAfterHiveDown 1 + SP_PUSH 5 + SP_TAKE 3 + Routine 6 + RoutinePushGroundBall 9
（`ROUTINE_PUSH_TO_SECOND_SHOOT`、`..._TANGENTIAL`、`CONTINUE`、`PARKING`、`PARKING_SMART`、`3_TO_FIRST`、
`3_BACK_TO_SECOND`、`SEG_ONLY`、`AFTER`）。

### 1.2 其它核对结果

- 「`PathOnly` 51 个」✓（`Auto/OpModes/PathOnly/` 下 51 个 `.java`）。
- 「每组各段 fixedStart 写在 `p1()[2] / p1()[4] / p3()[2]`」✓ 方向正确，但实现是 **1 in 吸附**：
  `PathEngine.build(...)` 只在「当前位姿距离 fixedStart < 1 in」时用固定起点，否则用当前位姿；
  只有 `PushGroundBallPathJsonData.buildParkSeg` 在 6 in 内用 `PathEngine.buildFrom`（强制设计起点）。
- 蓝方：`PathEngine.mirror()` 对段列表做 `(x,y)→(−x,−y)`、`heading/tangent + 180°`，`reversed/wait` 保留 ✓；起点用各组 `startPoseBlue()` ✓。

## 2. 需要注意 / 建议改的点

1. **HiveDown 的 26 in/s 只是生成文件里的约束**：`HiveDownPathJsonData` 注释明确写「生成文件的 MinVelConstraint 参数（26 in/s 平移 / π 角速度）不下发」，
   实际按 54 in/s 跑。如果本意就是要 26 in/s 过 Hive 下方，现在代码没生效；`PathEngine.append()` 也不支持段级 vel override。
2. **`waitSeconds` 不只是 PushGroundBall 有**：ParkMirrorY（2.5 s）、TakeGroundBall（3.0 s）、RoutinePushGroundBall（2.5/3.0/2.5/3.0 s）、
   Routine 里也都被统一忽略（各 JsonData 注释「一律忽略，不产生停顿段」）。调 `postShootDelaySec` 时要对照这些段。
3. **`-909090°` 并没有被 `toFieldFrameAngle` 归一**：该方法只做 `rad + π/2`（或原样），没有取模；
   `-909090° ≈ -15866.86 rad` 直接进 RR，靠 `cos/sin` 的周期性等价于 −90°，结果正确但不是"归一"的结果；
   另外 `-909090 mod 360 = 270 ≡ -90`，即便改成取模 360 也不会错。建议仍是直接把常量写成 `-90.0`。
4. **Path3new 返程的航向**：`segs3Back()` 的终点用 `p[0].heading = -70°`（与去程起点航向相同），并非"差 180°"；
   末段的 `.reversed()` 在 `strafeToSplineHeading`（显式航向）上只影响切线语义，不会把终点航向翻 180°。
5. **起点位姿不一致（Routine path1）**：`path1.POINTS[0]` 经 `toFieldFrame` 为 RR (63.18, −20.0, 180°)，
   而 `HypParams.startPoseRed` = (63.18, −13, 180°)（差 7 in）；`RoutineBase.startPose()` 取的是 `AutoRoutes.startPose(ROUTINE_TO_SECOND_SHOOT)` = path1 起点。
   其余组起点与 `HypParams` 一致：如 Push/Take 起点 → RR (63.18, −13, 180°) = `startPoseRed`；
   ParkMirrorY 起点 → RR (−60.6, −39.07, 0°) = `startPoseRedMirrorY`。请确认 Routine 的起点是否要更新为 −20（或重新生成路径）。
6. 文档小笔误：`ParkMirrorYRoutes` 注释写「→ (-61.91, 47.25)」，代码 `POINTS[2]` 是 `(-55.91, 47.25)`。

## 3. 可视化（RR-Visualizer-Standalone 1）

做法：把 9 条 `path*.java` 的段逐段转成 visualizer 的工程格式
（`startPoint` + `lines{route,headingMode,endPoint,endTangentDeg,reversed}` + `sequence`，
`coordinateSystem:"roadrunner"`，坐标原样用 path 文件值，读入时 +70.75 到编辑帧），
以 `pedro_session_recovery_v1` 快照注入无头 Chrome，加载后截 SVG 场地（746×746）。
渲染图：`Route/tools/RRVisualizer/combo/`（红｜蓝）、`shots/`（单张）、工程 JSON：`tools/RRVisualizer/docs.json`。

![ParkMirrorY](tools/RRVisualizer/combo/ParkMirrorY.png)

![ShootAndParkMirrorY](tools/RRVisualizer/combo/ShootAndParkMirrorY.png)

![HiveDown](tools/RRVisualizer/combo/HiveDown.png)

![ParkAfterHiveDown](tools/RRVisualizer/combo/ParkAfterHiveDown.png)

![PushGroundBall](tools/RRVisualizer/combo/PushGroundBall.png)

![TakeGroundBall](tools/RRVisualizer/combo/TakeGroundBall.png)

![Routine/path1](tools/RRVisualizer/combo/Routine_path1.png)

![Routine/Path3new](tools/RRVisualizer/combo/Routine_Path3new.png)

![RoutinePushGroundBall](tools/RRVisualizer/combo/RoutinePushGroundBall.png)

### 3.1 复现

1. `cd RR-Visualizer-Standalone(1)\RR-Visualizer-Standalone`，运行 `Start-RR-Visualizer.cmd`（或 `python -m http.server 8123`）；
2. 浏览器打开 `http://localhost:8000/`；
3. 导入 `Route/tools/RRVisualizer/docs.json` 里的任意一条（visualizer 原生支持 `version 4.0.0 / coordinateSystem roadrunner` 的工程 JSON），或让页面从 `pedro_session_recovery_v1` 恢复；
4. 图上的 1..N 是 visualizer 里的 line 序号（`turnTo` 也占一个 line，但 `POINTS` 里不占点），可见路径、切线、reversed 与坐标与代码一致。
