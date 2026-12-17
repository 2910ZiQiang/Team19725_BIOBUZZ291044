# Auto 目录总览

本目录包含 BIOBUZZ 的全部自动阶段代码：**三套比赛程序族**、**底盘测试程序**、
**底盘自动标定程序**，以及对应的说明文档。

> 所有点位（起始位姿、发射区域、取球点、停靠位）统一存放在
> [`Parameter/HypParams.java`](../Parameter/HypParams.java)，赛前标定一次即可。

---

## 1. 目录结构

```
Auto/
├── AutoFullFeatured/          全功能版（12 个比赛 OpMode）
│   ├── AutoOpModes/           状态机 / Cycle / Continuous
│   ├── AutoActions/           单段 Action 与组合 Action
│   ├── AutomaticCalibration/  底盘 SVA / PID 自动标定
│   └── AutoActions/Actions.md
├── AutoConservative/          保守版（12 个比赛 OpMode，单段直达）
│   ├── AutoOpModes/
│   ├── AutoActions/
│   └── AutoActions/Actions.md
├── AutoRoutine/               固定路线版（4 个 OpMode）
│   ├── RoutineMoveAction / SweepMoveAction
│   └── Actions.md
├── AutoTest/                  底盘测试（8 个 OpMode + 3 个辅助类 + 路径图）
│   ├── AutoTestBase / AutoTestPaths / AutoTestConfig
│   └── 测试说明.md
├── AutoPathTest/              路径类型测试（6 个 OpMode + 基类 + 路径库）
│   ├── PathTestBase / PathTestPaths
│   └── 测试说明.md
├── 工程笔记.md / .docx         面向评委的两页工程笔记
└── README.md                  本文件
```

---

## 2. 三套比赛程序族

| 程序族 | 核心特点 | 适用场景 |
|---|---|---|
| **AutoFullFeatured** | 状态机 + 就近选发射区域 + 途中按实时球门改道（`ShootAreaApproachAction` 三等分点判定）+ 抬升侧二次检查（`LiftedSideAimShootAction`） | 常规比赛，追求单周期时间最短 |
| **AutoConservative** | 单段直达、不做途中改道；仅保留到达后的抬升侧检查 | 场地不确定性大、调试时间紧 |
| **AutoRoutine** | 全部点位固定（`HypParams`），不使用就近选点/记账；7 状态（另 4 个含地面吸球为 10 状态） | 点位高度固定、追求可复现 |

### OpMode 清单

**AutoFullFeatured / AutoConservative（两包同名，各 12 个）**

| 名称 | 走位 | 瞄准方式 |
|---|---|---|
| `AutoRed` / `AutoBlue` | 绕开 Hive | 原地转向瞄准（底盘随动） |
| `AutoRedViaHive` / `AutoBlueViaHive` | 经 Hive 通道 | 原地转向瞄准 |
| `AutoRedChassisAim` / `AutoBlueChassisAim` | 绕开 Hive | 底盘参与瞄准（`ChassisAim`） |
| `AutoRedChassisAimViaHive` / `AutoBlueChassisAimViaHive` | 经 Hive 通道 | 底盘参与瞄准 |
| `AutoRedCycle` / `AutoBlueCycle` | 取球点停车吃球（`AutoCycleAction`） | 同状态机 |
| `AutoRedContinuous` / `AutoBlueContinuous` | 单条轨迹不停车（`ContinuousRouteAction`） | 同状态机 |

**AutoRoutine（4 个）**

| 名称 | 状态数 | 说明 |
|---|---|---|
| `AutoRedRoutine` / `AutoBlueRoutine` | 7 | 起点发射 → 取球 1 → 吃球 → 第二发射区域 → 瞄准 → 回取球 2 → 停靠 |
| `AutoRedTakeGroundball` / `AutoBlueTakeGroundball` | 10 | 在上面基础上追加：拿地面球 → 前往吸球起点 → 边吸边走到终点 |

**AutoTest（8 个，非比赛）**：`Test: Slalom / HighSpeed / HiveLoop / FigureEight`
与 `TestVision:` 同名四条 —— 纯 Pinpoint 与「融合 + AprilTag 即时校准」两组。
四条路径合计包络 84 × 28 in，完全落在 **3 × 4 块标准地垫（96 × 72 in）** 内，不需要整块场地；
公共基类按 `Action.run()` 的正确语义持续执行（`true`=运行中，`false`=完成）。
详见 [AutoTest/测试说明.md](AutoTest/测试说明.md)。

**AutoPathTest（6 个，非比赛）**：`PathTest: All / Line / Strafe / Spline / Turn / Combo`
—— **只测路径**，只用 Pinpoint，起点任意（Dashboard 面板可改 `START_X_IN/Y_IN/HEADING_DEG`）。
逐项覆盖 Road Runner 1.0.1 的全部 16 个 `lineToX/Y`、`strafeTo`、`splineTo` 航向变体，
加 `setTangent` / `setReversed` / `turn` / `turnTo`，以及经典组合（正方形平移、来回往返）。
六条路径总包络 41.5 × 28 in（含机身 59.5 × 46 in），同样落在 3 × 4 块地垫内。
每帧只发**一个** TelemetryPacket，同时画出规划路径与当前位置，`check` 键输出 `PLAN+POSE OK` 自检。
详见 [AutoPathTest/测试说明.md](AutoPathTest/测试说明.md)。

**标定**：`Cal: Chassis SVA/PID`（`AutoFullFeatured/AutomaticCalibration`），
详见 [标定操作指南](AutoFullFeatured/AutomaticCalibration/标定操作指南.md)。

---

## 3. 全局开关（waitForStart 前）

由 [`utility/AutoStartOptions`](../utility/AutoStartOptions.java) 统一管理，
在 init 阶段按**按下沿**切换，遥测实时显示：

| 按键 | 开关 | 默认 | 作用 |
|---|---|---|---|
| `X` | `startShoot` | `true` | 自动一开始是否先发射预载 |
| `Y` | `SECOND_CYCLE_FIRST_AREA` | `false` | 第二次起改为去第一发射区域 |
| `A` | `AREA_CYCLE_MODE` | `0(OFF)` | 按循环数轮换发射区域：`0=OFF / 1=EVEN / 2=ODD / 3=EVERY` |

每个 OpMode 另有同名 `public static` 字段（`@Config`），可在 FtcDashboard 实时修改；
运行时取值为「OpMode 字段 **或** 全局按键」。

**发射区域选择优先级**：`AREA_CYCLE_MODE ≠ OFF` > `SECOND_CYCLE_FIRST_AREA` > **默认第二发射区域**。

---

## 4. 统一行为约定

| 约定 | 说明 |
|---|---|
| **取球点按铲尖** | 仅「移动到取球点」类 Action 用 `chassisHalfLengthIn + shovelDownExtraIn` 反推中心位姿；其余动作仍按 `chassisHalfLengthIn` |
| **抬铲三时机** | 前往发射区域途中、到达发射位、两次循环结束（`PARKING`）；用 `Sweeper.raiseShovelIfNotUp()`，已抬起则不动 |
| **停靠炮台回正** | 停靠一旦调度（`parkScheduled`），主循环**每帧**调用 `turret.updateStow()`：yaw 朝车头（0 rad）、两炮压到 `Shooter.*_PARAMS.pitchMax`（机械行程最低）、飞轮停转、扳机关闭。`PARKING` 状态里再下发一次同样的姿态。**不能只发一帧**：平转是位置闭环，随后 `turret.stop()` 会把功率归零，yaw 会停在原处（只有舵机俯仰会保持） |
| **默认去第二发射区域** | 不再按就近选点；行驶段仍可能因实时球门在路径三等分点改道（全功能版） |
| **两轮循环** | 取球点 1 → 发射 → 取球点 2 → 发射 → 停靠；`round/cycleCount/cyclesDone` 计数 |
| **定位** | 比赛程序：`RobotPosition` 单例（Pinpoint + Limelight + 自适应 EKF），`update()` 是唯一推进点，末尾统一调 `DashboardFieldPublisher.publish()` 发遥测；AutoTestBase：**跳过** `RobotPosition.update()`，直接调 `drive.updatePoseEstimate()` 推进定位器（两种组别的 localizer 注入链完全等价），主循环统一构造 TelemetryPacket 避免双重 send 造成 Dashboard Field 叠加冲突 |
| **轨迹阶段限制** | 自动初始化调用 `MecanumDrive.useAutoProfile()`，三项为 `60 / -60 / 60`；比赛 TeleOp 初始化调用 `useTeleOpProfile()`，三项为 `80 / -80 / 80`。只影响 Road Runner 轨迹，不改变手动摇杆功率 |
| **时间保护** | 剩余时间 ≤ `PARK_TIME_THRESHOLD_MS` 立即转入自适应停靠 |
| **盟友禁区** | `AutoParams.useAllyZones` 开启时，进入冲突区域立即脱困 |

---

## 5. 文档索引

| 文档 | 内容 |
|---|---|
| [AutoFullFeatured/AutoActions/Actions.md](AutoFullFeatured/AutoActions/Actions.md) | Action 清单与参数、状态机、发射区域改道、组合 Action、抬铲 |
| [AutoConservative/AutoActions/Actions.md](AutoConservative/AutoActions/Actions.md) | 保守版实现与差异说明 |
| [AutoRoutine/Actions.md](AutoRoutine/Actions.md) | 固定路线 7/10 状态机、点位表、吸球流程 |
| [AutoTest/测试说明.md](AutoTest/测试说明.md) | 4 条测试路径、视觉校准规则、遥测判读、故障排查 |
| [AutoPathTest/测试说明.md](AutoPathTest/测试说明.md) | 16 个路径方法覆盖矩阵、起点任意实现、场地包络、Dashboard 双路可视化自检 |
| [AutoFullFeatured/AutomaticCalibration/标定操作指南.md](AutoFullFeatured/AutomaticCalibration/标定操作指南.md) | 底盘 SVA / PID 标定：前置条件、流程、参数回填 |
| [工程笔记.md](工程笔记.md) | 面向评委的工程说明（Word 版同名 `.docx`） |
| `AutoFullFeatured/AutoActions/避障.md`、`AutoConservative/AutoActions/避障.md` | **设计草案**：基于距离传感器的前向避障（`DistanceProcessor` + 避障 Action），当前尚未实现 |

---

## 6. 代码检查结论（最近一次）

| 检查项 | 结果 |
|---|---|
| `:TeamCode:compileDebugJavaWithJavac` | 通过（仅 JDK source/target 8 的既有警告） |
| `:TeamCode:testDebugUnitTest` | 全部通过 |
| OpMode 名称唯一性 | 无重名；分组：`Auto` / `AutoRoutine` / `AutoTest` / `PathTest` / `Calibration` |
| `AREA_CYCLE_MODE` 覆盖 | 28 个自动 OpMode 全部具备（全功能 12 + 保守 12 + Routine 4） |
| `SECOND_CYCLE_FIRST_AREA` 覆盖 | 同上 28 个全部具备 |
| 文档与代码一致性 | 三份 `Actions.md`、`测试说明.md`、`标定操作指南.md`、底盘与时间最优指南、工程笔记已同步（默认 SECOND、铲尖基准、抬铲时机、三级开关、轨迹 60/80、3×4 地垫测试范围、Action 返回值语义） |

---

## 7. 维护约定

1. **改行为必须同步 md**：状态机、Action 构造、点位、开关含义变化时，更新对应
   `Actions.md` 与本文件第 2/3/4 节。
2. **新增 OpMode**：必须同时提供 `SECOND_CYCLE_FIRST_AREA`、`AREA_CYCLE_MODE`、
   `START_SHOTS` 三个 `public static` 字段，并加入 init 遥测。
3. **新增点位**：一律写入 `HypParams`，不要在 OpMode 里写死坐标。
4. **新增 Action**：在对应 `AutoActions/Actions.md` 的清单表登记构造参数、目标位姿来源与遥测键。
5. **测试程序与比赛程序隔离**：`AutoTest` 与 `AutoPathTest` 只读场地、不写参数、不参与比赛，
   修改时勿引入对比赛族的依赖。`AutoPathTest` 还额外保证「每帧只发一个 TelemetryPacket」，
   任何新增遥测都必须画进同一个 packet，否则会擦掉 Dashboard 场地图。
