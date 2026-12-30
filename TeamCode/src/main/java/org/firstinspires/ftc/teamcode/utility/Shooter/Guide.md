# Shooter 工具库目录说明（第五代：小飞轮独立）

> 现行状态（2026-12-18 定稿）：默认算法为第五代——大飞轮保持第 4 代基线，小飞轮独立启用掉速应对状态机
> （默认模式二，锁占空比）。自适应 PI 暂不启用。完整参数与状态机说明见
> `doc/飞轮系统当前定稿_第五代.md`。

## 概述

本目录存放**发射机构（飞轮）**相关的纯计算类。这些类不持有任何硬件引用、不读遥测、不依赖
`Controllers/`（遵守 `FTC_Format.md` 的分层要求），只做「输入 → 输出」的数值计算，
因此可以离线复算与单独验证。

| 文件 | 功能说明 |
|---|---|
| `FlywheelCalculator.java` | 飞轮速度环计算器：`(ω*, ω, V_bus, dt) → duty`。第 4 代基线 + 第五代掉速应对状态机（由上层启用） |
| `FlywheelParams.java` | 速度环参数容器：**一套机器一套完整参数**，内置 `BIG`（大球）与 `SMALL`（小球）两个实例；`applyTo(calculator)` 每帧同步 |
| `FlywheelDropParams.java` | 小飞轮掉速应对参数（`@Config`，`public static`）：模式、掉速门槛、锁定占空比/时长等 |
| `TeamCode/src/test/.../utility/Shooter/FlywheelDropModeTest.java` | 掉速状态机回归测试（含模式一逐位对照） |

控制器（电机、硬件初始化、遥测、参数面板）位于
- `Controllers/Shooter/PrototypeShooter/PrototypeShooter.java`（单飞轮原型，默认 `FlywheelParams.BIG`）
- `Controllers/Turret/Shooter.java`（炮台内的两个飞轮：大球 `BIG_PARAMS` + 小球 `SMALL_PARAMS`）

## 控制律

### 第 4 代基线（大飞轮现行默认，也是小飞轮的基础）

```text
e_raw = ω* − ω
ωf    = EMA(ω, τ(|e_raw|))            // τ 在 tauVMax ↔ tauVMin 之间按误差调度
e_f   = ω* − ωf
s     = clamp(V_nom/V_busFilt, 0.85, 1.25)        // 只乘前馈
duty  = sat( s·(kS·sgn(ω*) + kff·ω*) + kp·e_f + ki·∫e_f dt , dutyMin, dutyMax )
```

**与第 3 代（含 boost）的差别**：`boost`、`dropThreshold`、`dropRateThreshold`、`iZone` 全部删除。
发射瞬间 `ff + kp·e` 本来就会饱和到 1，boost 在饱和段贡献恒为 0；它还会推迟退饱和点，
造成 +50~90 tick/s 过冲（详见 `doc/现在的控制系统.md` §2）。

### 第五代：小飞轮独立（2026-12-18 定稿）

**默认运行分工**

| 发射器 | 控制核心 | 掉速状态机 | 当前默认 |
|---|---|---|---|
| 大飞轮 `BIG_PARAMS` | 第 4 代基线 | 关闭，每帧强制 `MODE1_ORIGINAL` | 第 4 代 |
| 小飞轮 `SMALL_PARAMS` | 第 4 代基线 | 开启，默认 `MODE2_LOCK_DUTY` | **第五代（默认）** |

为什么小飞轮独立：`notes/2027上海4工程笔记_修订版` 记录，实测小球 3 球 1 s 连发时第一发与
第三发出膛速度差 212 tick/s（约 14%）；针对掉速比较了三种算法，实测模式二最合适。
因此第五代只在**小飞轮**上启用掉速应对，大飞轮不变。模式三/四为保留的实验模式，不参与默认。

**状态机规则**（仅 `mode != MODE1_ORIGINAL` 时推进）

- 布防：误差先进到 `max(dropArmAbs, eBand)` 内；起转、换目标不触发。
- 触发：`ω* − ω > dropMinDepth`，单帧即触发。
- 二次掉速：回速段误差自最近低点回升超过 `dropReviveDepth`，且重新超过 `dropMinDepth`。
- 完全回速：误差回到 `eBand` 内。
- 复位：目标改变、停机（目标 0）或在线切换模式时清空状态机并重新布防。
- 状态编码 `getDropStateCode()`：0 = 未掉速，1 = 掉速中，2 = 回速中。

**模式二（现行默认，`MODE2_LOCK_DUTY`）**：触发后占空比锁定为 `dropLockDuty=1.0`，持续
`dropLockHoldSec=0.35 s`；期内再次判定掉速会刷新计时。遥测：
`getDropStateCode()`、`isDropTriggered()`、`getDropDepth()`、`getDropEventCount()`、
`isLockDutyActive()`、`getDropLockRemainSec()`。

> `FlywheelCalculator.mode` 的低层初值仍是 `MODE1_ORIGINAL`（离线复算/裸计算器默认走第 4 代）；
> 实机默认由 `Shooter` 设置：小球灌入 `FlywheelDropParams`，大球每帧钉回模式一。

**自适应 PI：暂不启用。** `FlywheelParams` 中的 `kp/ki` 是唯一生效的使用值；
`InertiaEstimator`、`InertiaTuner` 等惯量辨识与建议增益工具只保留为研究与观测资产，
不接入生产控制链。

## 要点

- **量纲**：转速 tick/s（`DcMotorEx#getVelocity()`），电压 V，全部增益量纲为「占空比」。
- **`kS·sgn(ω*)`**：静摩擦、同步带预紧、齿槽转矩对应的那份占空比（对抗摩擦、不产生转速）。
  `sgn` 不可省——`ω*=0` 时必须为 0，否则停转指令下飞轮会自己转起来。
- **电压只归一化前馈**：乘到整条输出上会把环路增益绑到电池状态，且电压滤波延迟会跑进反馈通道。
- **电压采样必须冻结**：误差出带（`|e| ≥ eBand`）期间不吸收读数，否则单发 0.4 s 跌落会被
  当成「电池没电」，在恢复期末把前馈放大，人造一次过冲。该冻结由无状态误差带判据实现
  （`updateBusVoltage`），不依赖旧 inDrop 状态机。
- **积分冻结而非清零**：误差出带期间不累加也不清零，误差回到 `eBand` 内才继续累加；
  这样恢复过程不攒积分，稳态残差又由原有积分立刻接上。
- **量化台阶**：实测 20 tick/s（`quantStep`）。`kp × 一个台阶` 作为整定参考，
  遥测里的 `kp*step` 行会自动告警。
- **到位判据**：`isSettled()` = `|e_raw| ≤ eBand` 连续 10 帧（`eBand = max(2%·ω*, 2·台阶)`）。
  发射流程必须等它，不要用固定延时。
- **停转语义**：`targetVelocity=0` 时前馈为 0、积分清零、占空比收到 `dutyMin`，飞轮靠 `FLOAT` 滑行。
- **自适应 PI 暂不启用**：不要在生产控制路径里写回辨识出的增益。

## 现行定稿参数

### 速度环参数（`FlywheelParams`）

| 参数 | BIG（大飞轮） | SMALL（小飞轮） |
|---|---:|---:|
| `kS` | 0.03945 | 0.07645 |
| `kff` | 3.8307e-4 | 3.5346e-4 |
| `kp` | 1.9095e-3 | 5.739e-3 |
| `ki` | 2.59224e-3 | 2.30771e-3 |
| `maxI` | 0.3 | 0.3 |
| `dutyMin` / `dutyMax` | 0.0 / 1.0 | 0.0 / 1.0 |
| `quantStep` | 20.0 | 20.0 |
| `settleFrac` / `settleFrames` | 0.02 / 10 | 0.02 / 10 |
| `tauVMax` / `tauVMin` | 0.055 / 0.012 | 0.055 / 0.012 |
| `eLoFrac` / `eHiFrac` | 0.50 / 1.50 | 0.50 / 1.50 |
| `iFreezeTimeoutSec` | 1.5 | 1.5 |
| `useVoltageNorm` | true | true |
| `vBusNominal` | 12.0 | 12.0 |
| `vScaleMin` / `vScaleMax` | 0.85 / 1.25 | 0.85 / 1.25 |
| `tauBus` / `tauBusFast` | 1.0 / 0.08 | 1.0 / 0.08 |
| `busHandoffSec` | 0.0 | 0.0 |
| `motorReversed` | true | true |
| `speedMax` | 2000 | 2000 |

- 前馈与 PI 的最近实测定稿：2026-12-13（提交 `ecad63db`）。
- 要改正式参数：只改 `FlywheelParams.java` 末尾 `BIG` / `SMALL` 两个 `static { }` 块。
- `FlywheelDropParams`（小飞轮掉速应对）全部是 `public static`，可在 Dashboard 的 config 中在线调整：

| 参数 | 现行值 | 状态 |
|---|---:|---|
| `mode` | `MODE2_LOCK_DUTY` | 默认（第五代） |
| `dropMinDepth` | 50.0 | 触发门槛 (tick/s) |
| `dropReviveDepth` | 15.0 | 二次掉速门槛 (tick/s) |
| `dropArmAbs` | 60.0 | 布防门槛 (tick/s) |
| `dropLockDuty` | 1.0 | 模式二锁定占空比 |
| `dropLockHoldSec` | 0.35 | 模式二锁定时间 (s) |
| `dropBoostAmount` | 50.0 | 模式三实验参数 |
| `boostReleaseFrac` | 1.0 | 模式三实验参数 |
| `kpAccel` | 2.4e-3 | 模式四实验参数 |
| `kpDecel` | 1.2e-3 | 模式四实验参数 |
| `recoverFrac` | 3.0 | 模式四实验参数 |

## 使用方式

### 1. 由控制器调用（常规）

```java
PrototypeShooter shooter = new PrototypeShooter(hardwareMap, telemetry); // 用 FlywheelParams.BIG
shooter.setTargetVelocity(1700);
shooter.update();          // 每帧一次：params.applyTo(calculator) + calculate(target, ω, V_bus) + setPower
```

参数**只在 `FlywheelParams` 里维护**：上半是字段声明（只有含义、没有数值），文件末尾是
「大球飞轮参数块」与「小球飞轮参数块」两个 `static { }`，两套数值分开各写一遍——要改参数只改那两块。
`FlywheelCalculator` 的参数字段不带工程默认值，必须先 `applyTo(...)` 再 `calculate(...)`，
`Controllers/Turret/Shooter.Params` 也不再重复定义任何控制量。

### 1.1 选大球 / 小球那一套参数

构造函数有两个：

```java
new PrototypeShooter(hardwareMap, telemetry);                       // = (…, "shooter", FlywheelParams.BIG)
new PrototypeShooter(hardwareMap, telemetry, "smallFlywheel", FlywheelParams.SMALL);
```

第二个参数是 **Robot Config 里的电机名**，第四个是要用的参数实例。`PrototypeShooter` 持有的是
**引用**（不是拷贝），所以 Dashboard 改 `FlywheelParams.SMALL.*` 同样下一帧生效。
测试程序里 `OpModes/FlywheelRun.java` 已经把这个选择做成 Dashboard 开关：
`paramsSet` 填 `BIG` / `SMALL`、`motorName` 填电机名；其余程序（`PrototypeShooterTest`、
`ShooterTuningTester`、`OpModes/Tuning/` 下 5 个 Tuner）目前都硬编码 `new PrototypeShooter(hardwareMap, telemetry)`，
**只跑 BIG**。要标小球，照 `FlywheelRun` 的写法把这两行换掉即可：

```java
FlywheelParams chosen = "SMALL".equalsIgnoreCase(paramsSet) ? FlywheelParams.SMALL : FlywheelParams.BIG;
shooter = new PrototypeShooter(hardwareMap, telemetry, motorName, chosen);
```

`SMALL` 已于 2026-12-13 实测定稿（`kS 0.07645` / `kff 3.5346e-4` / `kp 5.739e-3` / `ki 2.30771e-3`）。
换机构时 `motorReversed` / `speedMax` / `quantStep` 仍需按实际重测。

### 2. 离线复算（显式 dt）

```java
FlywheelCalculator calc = new FlywheelCalculator();
FlywheelParams.BIG.applyTo(calc);
calc.reset(velocity[0]);
for (int i = 0; i < n; i++) {
    double duty = calc.calculate(target[i], velocity[i], vbus[i], dt[i]); // 与实机逐项一致
}
```

- 四参数版本 `calculate(t, ω, V_bus, dt)`：含电压、显式步长，**实机主入口 / 离线复算入口**。
- 三参数 `calculate(t, ω, V_bus)`：显式电压、内部用 `System.nanoTime()` 推进 dt（实机常用）。
- 两参数 `calculate(t, ω)`：无电压（等价于 `useVoltageNorm` 关闭），dt 内部推进。
- **没有** `calculate(t, ω, dt)` 这个版本：Java 不能用「第三参数含义」区分重载。
  回放**无电压列**的旧日志请用 `calculate(t, ω, Double.NaN, dt)`（`NaN` → `s=1`）。
- dt 异常（≤0 或 >1 s）时用 `DEFAULT_DT = 0.02 s` 兜底。
- 离线复现小飞轮第五代默认：再调用 `FlywheelDropParams.applyTo(calc)`；
  离线复现大飞轮/第 4 代基线：只调用 `FlywheelParams.applyTo(calc)`（`mode` 保持低层默认模式一）。

### 3. 重置

从开环标定切回闭环前调用 `reset()` / `reset(currentVelocity)`：清积分与全部瞬态状态，
并用实测转速**播种**滤波器（否则滤波器从 0 爬升会造出一个假的大误差冲击）。

## 注意事项

1. **每帧只调用一次** `calculate(...)`：它依赖内部计时器推进 dt、维护滤波器与积分状态。
2. **调度只能用原始误差**：用滤波后的误差去算 τ 会形成自反馈（误差→τ→误差），出现滞回与慢极限环。
3. **逐帧 `dV/dt` 不能做掉速判据**：恢复加速度 497~1146 tick/s² × 8.7 ms 每次采样只差 6~10 tick/s，
   小于量化台阶 20，逐帧差分全是噪声。现行掉速判据由第五代状态机的误差门槛与回速拐点给出。
4. **`useVoltageNorm` 现行开启**（BIG/SMALL 均为 `true`，2026-10-27 实测确认）。

## 相关实验目录（都不参与正式控制）

| 目录 | 内容 | 自己的说明 |
|---|---|---|
| `OpModes/VoltageSweep/` | 不同母线电压下的适配性测试（负载电机做电气负载、母线电压闭环、四档扫描、分段遥测） | `VoltageSweep/GUIDE.md` |
| `utility/pastcalculater/` | 多代计算器对比实验（Gen1/2 · Gen3 · Gen4）+ 分代整定程序 + 离线回放 | `pastcalculater/GUIDE.md` |

为什么参数分两套：

- **正式参数**只认本目录 `FlywheelParams.java` 末尾两个 `static { }` 块（大球 `BIG` / 小球 `SMALL`），
  它用的是**实例**字段；实验用的 `Gen1Params` / `Gen3Params` / `Gen4Params` 是**全 `static`** 的镜像容器，
  Dashboard 能实时改；`Gen4Params.applyTo(FlywheelCalculator)` 与 `FlywheelParams.applyTo(...)` 同签名，
  实验结论要落到正式程序时，仍须手抄回 `FlywheelParams` 的 `static { }` 块。
- 小飞轮掉速应对的在线参数在 `FlywheelDropParams.java`（`public static`，Dashboard 可改），
  它不改变大飞轮：大飞轮由 `Shooter` 每帧钉回 `MODE1_ORIGINAL`。
