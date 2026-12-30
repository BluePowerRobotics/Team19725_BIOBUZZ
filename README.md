# Team19725\_BIOBUZZ 赛季

FTC 19725 的 BIOBUZZ 赛季代码
FTC BIOBUZZ, team code for 19725, BluePowerRobotics

## 程序框架

**主程序**

- `OpModes/`：程序初始化与主循环（含比赛 TeleOp、调参、测试）
- `Parameter/HypParams`：超参配置与管理（点位、阈值、速度）
- `Parameter/TeamColor`：队伍颜色配置与管理

**基本要素**

- `Controllers/Chassis`：底盘运动控制
- `Controllers/Sweeper`：吸球 / 扫球 / 铲控制
- `Controllers/Turret`：双炮台平转与俯仰
- `Controllers/Shooter`：发射机构
- `utility/PID`、`PIDSVAController`：PID / SVA 控制器实现

**自动要素（`Auto/`）**

| 包 | 作用 |
|---|---|
| `Auto/OpModes/FullFeatured` | 全功能战术：就近选发射区域 + 途中改道 + 抬升侧二次检查 |
| `Auto/OpModes/Conservative` | 保守战术：单段直达，不做途中改道 |
| `Auto/OpModes/Routine` | 固定点位 / 固定路线（含 ShootAndPark、ParkOnly、Push / TakeGroundBall） |
| `Auto/Route` | 由 Pedro `.pp.json` 导出的路径数据 + `PathEngine`（段声明 → Road Runner Action） |
| `Auto/OpModes/PathOnly` | 上述比赛程序的一一对应 **PathOnly** 版（只跑底盘，用于路径调试） |
| `Auto/Action` | 底层 Action（`Move` / `Score` / `Avoid`） |
| `Auto/OpModes/Test` | 底盘测试、路径类型测试与视觉测试（非比赛） |
| `Auto/AutoEditor` | 自动程序图形化编辑器（离线工具） |

`PathEngine` 把 JSON 每条 line 的 `route × headingMode` **1:1 直译**成 Road Runner 原语
（`splineTo*` / `strafeTo*`），不做贝塞尔复刻或采样插点；蓝方路径统一由 `mirror()` 中心对称生成。

**工具要素**

- `utility/`：工具函数（滤波、几何、代数、状态存储等）
- `Processors/`：定位、视觉、传感器处理

## 文档入口

| 文档 | 内容 |
|---|---|
| [Auto/README.md](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/README.md) | **自动阶段总览**：四层架构目录树、117 个 OpMode 清单、路径系统、Dashboard 参数与行为约定 |
| [Auto/PedroPaths.md](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/PedroPaths.md) | Pedro 坐标换算、历史采样点基准表、`route × headingMode → RR 调用` 映射表、与 Pedro 的具体差异 |
| [Auto/Action/Actions-Routine.md](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/Action/Actions-Routine.md) | 固定路线 7/10 状态机、点位表、Route 路径版说明 |
| [Auto/Action/Actions-FullFeatured.md](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/Action/Actions-FullFeatured.md) | 全功能版 Action 清单、状态机、改道与抬铲 |
| [Auto/Action/Actions-Conservative.md](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/Action/Actions-Conservative.md) | 保守版实现与差异 |
| [Auto/OpModes/Test/测试说明-AutoTest.md](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/OpModes/Test/测试说明-AutoTest.md) | 底盘测试路径、视觉校准、遥测判读 |
| [Auto/OpModes/Test/测试说明-PathTest.md](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/OpModes/Test/测试说明-PathTest.md) | 路径方法覆盖矩阵、起点任意、可视化自检 |
| `RoadRunner/时间最优运动.md` | 时间最优梯形速度曲线推导 |

Road Runner 官方文档：<https://rr.brott.dev/docs/v1-0/tuning/>
