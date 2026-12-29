# 比赛 TeleOp 键位表

> 适用 OpMode：`TeleOpRed`、`TeleOpBlue`、`TeleOpRedCalibrated`（公共逻辑在 `TeleOpMainBase`）。
> 所有「按住」类按键均为电平语义；「按下」类按键取上升沿。

## 一、主控 GP1（底盘 / 吃球 / 复位）

| 键 | 作用 |
|---|---|
| 左摇杆 | 底盘平移（前后 + 左右） |
| 右摇杆 X | 底盘旋转（自动瞄准按住 A 刹车时被停用） |
| LT（按住） | 车头对准「本方 AudienceDown」球门（红 LT = Red Down，蓝 LT = Blue Up）；松开恢复常规驾驶；**不改炮台球门** |
| RT（按住） | 车头对准「本方 AudienceUp」球门（红 RT = Red Up，蓝 RT = Blue Down） |
| X | 切换无头模式（no-head） |
| A（按住） | 底盘静止并采集 MT1 有效视觉位姿 |
| A（松开） | 用采集样本的均值重设定位（位置算术平均 / 朝向圆周平均） |
| A（松开且无有效视觉） | `TeleOpRedCalibrated` 保持当前定位；`TeleOpRed/Blue` 回退到本方 `ResetPoseRed/Blue` |
| LB（按住） | 吃球（intake）；发射送球联动期间被屏蔽 |
| RB（按住） | 吐出；优先级高于 LB |
| B（按下） | 清空球道计数（在满球停吸判定之后生效） |

## 二、副控 GP2 —— 通用

| 键 | 作用 |
|---|---|
| B（按下） | 切换 自动瞄准 ⇄ 手动瞄准（启动默认手动；切换后必须松开 A 再按才允许发射） |
| LT / RT（按住） | 手动选择球门：红 LT = Down、RT = Up；蓝 LT = Up、RT = Down（MT1 非 MIDDLE 读数优先，无有效读数时保持本选择） |
| Y（自动，按下） | 切换预载开关 |
| Y（手动，按住） | 持续复制自动瞄准的平转 / 俯仰 / 转速；松开后保持，直到再次动摇杆或方向键 |

## 三、副控 GP2 —— 自动瞄准

| 键 | 作用 |
|---|---|
| 十字键 上 / 下 | 大球射速微调 +/− `autoSpeedTrimStep`（默认 25 tick/s，恒定叠加在模型解算转速上） |
| 十字键 左 / 右 | 小球射速微调 −/+ `autoSpeedTrimStep` |
| 左摇杆 Y / 右摇杆 Y | 小球 / 大球仰角微调（速率 `autoPitchTrimRatePerSec`，默认 0.2 行程/s，回中即保持，恒定叠加在模型解算俯仰上） |
| LB（按下） | 清空全部微调偏置（射速与仰角归零） |
| A（按住） | 允许发射（两侧扳机各自锁存，一次打开即保持到松开 A），同时持续刹车并停住底盘 |
| RB（按住） | 仅在 A 发射会话内且已武装时生效：强制打开两个扳机并立即送球，无视就绪、平转到位、受撞扣留与开扳机延迟；但仍要求该侧指向可达、射程在模型有效区间内（中间区该侧一律不释放） |

## 四、副控 GP2 —— 手动瞄准

| 键 | 作用 |
|---|---|
| 左摇杆 Y | 小球仰角**速率**（回中即停在当前角度） |
| 右摇杆 Y | 大球仰角**速率**（回中即停） |
| 左摇杆 X | **小球**平转角速度（满偏 = `maxYawRateDegPerSec`，默认 120°/s；回中停住） |
| 右摇杆 X | **大球**平转角速度（满偏 = `maxYawRateDegPerSec`，默认 120°/s；回中停住） |
| 十字键 上 / 下 | 大球转速 +/− `speedStep`（默认 100 tick/s，长按按 `repeatPeriodMs` 连发） |
| 十字键 左 / 右 | 小球转速 −/+ `speedStep` |
| X（按下） | 循环手动平转模式 RELATIVE → ABSOLUTE → GOAL |
| A（按住，已武装） | 同时释放大球与小球扳机 |

## 五、启动校准（仅 `TeleOpRedCalibrated`）

| 键 | 作用 |
|---|---|
| GP2 左摇杆 X | 校准阶段手动平转**小球**炮台（推右 = 顺时针，回中停住） |
| GP2 右摇杆 X | 校准阶段手动平转**大球**炮台（推右 = 顺时针，回中停住） |
| GP1 A（按下） | 炮台就地零位（当前指向设为 yaw = 0）+ 采集 `CALIB_DURATION_MS`（默认 2000 ms）视觉均值并重设定位；无有效帧则提示重按 |

## 六、三个 OpMode 的差异

| OpMode | 默认停车位姿 | 球门映射 | 无视觉复位 |
|---|---|---|---|
| `TeleOpRed` | `HypParams.StopPoseRed` | LT → `RedAudienceDown`，RT → `RedAudienceUp` | 回退 `ResetPoseRed` |
| `TeleOpRedCalibrated` | `HypParams.StopPoseRed` | 同上 + 启动校准 | 保持当前定位 |
| `TeleOpBlue` | `HypParams.StopPoseBlue` | LT → `BlueAudienceUp`，RT → `BlueAudienceDown` | 回退 `ResetPoseBlue` |
| `TeleOpBlueCalibrated` | `HypParams.StopPoseBlue` | 同上 + 启动校准 | 保持当前定位 |

## 七、联动与保护规则（无独立按键）

- **送球联动**（自动瞄准）：扳机锁存打开后，等 `fireFeedDelaySec` 与两侧就绪成立即开始送球，并**一次成立即保持** `setGiveBallWithIntake()`（intake 与 transfer 同时转）；送球开始后只有**底盘移动（受撞）**或松开 A 才停止，发射期间忽略 GP1 的 LB/RB；受撞恢复（静止 `impactRecoverSec`）后需**已锁存侧重新就绪（达速、俯仰到位）**才恢复送球，且不重复等 `fireFeedDelaySec`；发射停止后恢复 `RB 吐出 > LB 吃球 > 停转`。
- **扳机武装**：启动时及每次 B 切模式后，A 必须先松开一次，避免飞轮未起转、俯仰未到位时空气打。
- **自动瞄准刹车**：自动模式下按住 A 会持续 `chassis.stop(true)`，直到松开。
- **球道计数**：由 Sweeper 依据实际电机指令方向自动设置（滞后 1 帧）；满球自动停吸，GP1 B 手动清零。
- **定位复位顺序**：GP1 A 的采样在 `RobotPosition.update()` 之后进行，使用当帧最新 MT1 位姿。
