# MeepMeepTesting —— 自动路径离线预演台

用 [MeepMeep](https://github.com/NoahBres/MeepMeep) 在**电脑上**把 Road Runner 的自动路径画出来，
不连机器人、不烧 APK、不上场。写路径的时候用它筛形状，跑真车的时候用 Dashboard 看位姿。

![MeepMeep 预演 DECODE 场地](docs/meepmeep-screenshot.png)

## 怎么跑

在仓库根目录（`Biobuzz/`）执行：

```bash
gradlew -p MeepMeepTesting run
```

- MeepMeep 的 jar 已随仓库放在 `libs/MeepMeep-0.1.7.jar`（14.5 MB，sha256
  `C3E894441460B0BBA6F4F171845E7FE926408A02CBEA7115183AF637ECEE5C0B`），
  所以**不需要连 maven.brott.dev**、也不用等 15 MB 下载。
- 它的传递依赖 `com.acmerobotics.roadrunner:core:1.0.1` / `actions:1.0.1` 与 TeamCode 同版本，
  本机 Gradle 缓存里已有；万一缓存被清且网络不稳，可加 `--offline` 直接跑缓存版：
  `gradlew -p MeepMeepTesting run --offline`
- 关窗口 = 结束程序。底部两条彩条是每个车头的动作进度（当前秒数 / 总秒数），
  拖动可以倒放、快进；鼠标在场上移动会显示当前坐标。

> 为什么不直接 `gradlew run`：本模块刻意**不被 root `settings.gradle` include**，
> 免得给 `TeamCode` / `FtcRobotController` 的 APK 构建和 Android Studio 的 Gradle Sync
> 多背一个仓库和一堆依赖。`-p` 让它以独立工程跑，`MeepMeepTesting/settings.gradle`
> 就是为此存在的。

## 和 Dashboard 的分工

| | MeepMeep（本模块） | Dashboard（`dashboard-client/` + `dashboard-server/`） |
|---|---|---|
| 是否需要机器人 | 不需要 | 需要（真机 / 控制板） |
| 看什么 | 轨迹的**几何形状**、动作总时长 | 真实位姿、遥测、Field View 里 `Action.preview()` 的路径 |
| 什么时候用 | 写/改路径，先筛掉"看起来对、跑起来撞" | 上路调试、调 PID、看超时 |
| 形态 | 独立 AWT 桌面窗口 | 浏览器里的 dashboard 页面 |

MeepMeep **不是** dashboard 的插件或视图；两者可以同时开着，互不干扰。

## 文件

```
MeepMeepTesting/
├── build.gradle                 # java + application 插件；MeepMeep 用本地 jar
├── settings.gradle              # 独立工程（不被 root include）的原因写在注释里
├── libs/MeepMeep-0.1.7.jar      # 离线用，来源与 sha256 见 build.gradle 注释
├── docs/meepmeep-screenshot.png
└── src/main/java/org/firstinspires/ftc/teamcode/meepmeep/
    └── MeepMeepTesting.java     # 入口：红/蓝两方各一条起步路径
```

## 换成自己的路径

`MeepMeepTesting.java` 里 `buildRedAuto` / `buildBlueAuto` 就是两条示例，写法与
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/AutoPathTest/PathTestPaths.java`
完全一致。把那边的 `line / strafe / spline / turn / combo` 搬过来时只需要改一处：

```java
// TeamCode 侧
StrafePaths.combo(MecanumDrive::actionBuilder, startPose);
// 桌面侧：把方法引用换成 MeepMeep 的 DriveShim
combo(bot.getDrive()::actionBuilder, startPose);
```

几何部分（`strafeTo...` / `splineTo...` / `turnTo...` / `setTangent...`）一个字都不用改，
因为 MeepMeep 0.1.7 用的就是同一个 Road Runner 1.0.1 `TrajectoryActionBuilder`。

## 实测踩坑（0.1.7 + RR 1.0.1 + JDK 17.0.21.1 + Windows 200% 缩放）

1. **建完 bot 必须 `meepMeep.addEntity(bot)`**。`DefaultBotBuilder.build()` 只 `new` 出实体、
   **不注册**；漏了这一步，车头、轨迹线、底部进度条**全都不显示**，只剩转弯指示的小弧线
   —— 第一次试跑就是这么被坑的，很容易误判成"MeepMeep 不支持 DECODE 场地"。
2. **轨迹线是浅蓝色细线**：深色底图（`FIELD_DECODE_JUICE_DARK` + `setDarkMode(true)`）上最清楚；
   浅色底图（`FIELD_DECODE_OFFICIAL` + `setBackgroundAlpha(0.5f)`）也能看，但更淡。
3. **`lineToY()` 之前必须先 `setTangent()`**，否则 Road Runner 直接抛
   `IllegalArgumentException: Path tangent orthogonal to the y-axis, try using lineToX() instead`
   （`PathTestPaths.turn()` 的 javadoc 里也记了这一条）。
4. **屏幕缩放 200% 时窗口会被系统放大 2 倍**（Java AWT 未做 DPI 感知），`new MeepMeep(560)`
   会变成 1120 像素。窗口顶出屏幕就调小 `WINDOW_SIZE`，或给 JVM 加 `-Dsun.java2d.uiScale=1`。
5. `MeepMeep(int)` 的参数是**画布边长**，窗口会比它略大（含标题栏）。

## 已验证环境

- JDK 17.0.21.1（`%LOCALAPPDATA%\Programs\Java\jdk-17.0.21.1+2`）
- Gradle 8.9（仓库自带 wrapper）
- MeepMeep 0.1.7，传递依赖 `com.acmerobotics.roadrunner:core:1.0.1` + `actions:1.0.1`
- DECODE（2025-26）场地底图 5 张齐全：`FIELD_DECODE_OFFICIAL` 与
  `FIELD_DECODE_JUICE_{DARK,LIGHT,BLACK,PAPER}`
- 空载 57–60 FPS；窗口 560 px 在 200% 缩放屏上合适
