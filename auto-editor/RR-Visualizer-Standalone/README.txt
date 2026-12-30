RR Visualizer（Road Runner 版 Pedro Pathing Visualizer）—— 免安装运行包
=====================================================================

这是 Team 19725 把 Pedro Pathing Visualizer 的路径模型改写为 Road Runner 语义后的版本：
  - 路线类型：Line to pose (strafeTo) / Spline to pose (splineTo) / Line to X (lineToX) /
              Line to Y (lineToY) / In-place turn (turn)
  - 点：Pose2d（X, Y, HEADING）航点；heading 模式：Tangent / Constant / Linear / Spline
  - 仍保留：biobuzz 场地、障碍、时间轴播放、导出 Road Runner Java 代码 / 路径点 / JSON / 图片 / GIF

怎么运行（Windows 电脑，无需安装 Node/Python/任何东西）
--------------------------------------------------------
1. 解压整个文件夹到任意位置。
2. 双击 Start-RR-Visualizer.cmd。
3. 浏览器会自动打开；窗口里也会显示地址（默认 http://localhost:8000/）。
   如果没有自动打开，手动把窗口里的地址复制到 Chrome/Edge 地址栏即可。
4. 使用期间保持那个黑色命令行窗口开着；关掉窗口或按 Ctrl+C 即停止。

注意：不要直接双击 index.html（浏览器会因 ES Module 安全策略拒绝加载）；
必须通过 Start-RR-Visualizer.cmd 提供的本地 HTTP 地址打开。

怎么用
------
- 左侧 PATHS 选择路径；双击场地空白处添加航点；拖航点 / 航向箭头调整位姿。
- 右侧 Inspector：
    Road Runner route  -> 选 strafeTo / splineTo / lineToX / lineToY / turn
    Waypoint pose      -> 该段终点位姿 X / Y / HEADING
    Heading mode       -> Tangent（沿路径切线）/ Constant / Linear / Spline
    Reversed           -> 对应 RR setReversed
- 顶部 Export 可导出 Road Runner Java 代码（drive.actionBuilder ...）、点数组、JSON 等。

源码与存档
----------
源码在仓库 tools/pedro-visualizer/（独立 git 仓库，分支 rr-paths），存档 tag：
  checkpoint-0-baseline / checkpoint-1-rr-model / checkpoint-2-tests-build / checkpoint-3-embed
完整改写过程见 tools/pedro-visualizer/CHANGES.md。
同版本也嵌入在 Auto Editor 中（顶栏「路径可视化」按钮）。
