# 炮台（Turret）瞄准与发射指南

本文说明 `Controllers/Turret` 下炮台的**自动瞄准**、**手动瞄准**、**发射门控**的计算逻辑，以及**自动标定流程**与**比赛操作方法**。所有结论均来自当前代码实现，若代码改动请同步更新本文。

---

## 1. 结构与职责划分

| 部件 | 文件 | 职责 |
| --- | --- | --- |
| `Turret` | [Turret.java](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java) | **单侧**炮台控制器（`Side.BIG` / `Side.SMALL`）：汇总额外目标，分发平转与发射器，决定扳机释放；调用方持有 `turretBig` / `turretSmall` 两个实例 |
| `YawController` | [YawController.java](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/YawController.java) | 单侧平转：舵机位置直写 + 绝对模拟编码器反馈到位判定 |
| `Shooter` | [Shooter.java](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Shooter.java) | 单发射器：飞轮速度环、俯仰舵机、扳机舵机；以及自动瞄准反解 |
| `FlywheelParams` / `FlywheelCalculator` | `utility/Shooter/` | 飞轮速度环参数与计算、稳态判据 |
| `RobotPosition` | `Processors/RobotPosition/` | 提供车辆位姿 `Pose2d` 与当前球门 `getGoalPose()` |

机械结构：**大球炮台 + 小球炮台为两个独立平转机构**，每个炮台各有一个平转舵机、一个绝对模拟编码器、一个飞轮、一个俯仰舵机、一个扳机舵机。两个 `Turret` 实例（`turretBig` / `turretSmall`）各自独立瞄准、独立驱动。

器件名（HardwareMap 配置必须一致）：

- 大炮台：平转 `yawBig` / `encoderBig`，发射器 `shooterBig` / `pitchBig` / `triggerBig`
- 小炮台：平转 `yawSmall` / `encoderSmall`，发射器 `shooterSmall` / `pitchSmall` / `triggerSmall`

`Turret`（单实例）的 `update` / `updateManual` 重载语义：

| 方法 | 用途 |
| --- | --- |
| `update(yaw, pitch, speed, trigger)` | 手动直驱（单侧开放环目标，最底层，测试用）；`pitch/speed/trigger` 为本侧参数 |
| `update(allowFire, preload, forceRelease)` | **自动瞄准**，位姿/球门由 `RobotPosition` 提供；返回本侧是否具备发射条件 |
| `updateAutoAssist()` | 自动参数辅助：按自动解算驱动，扳机恒关 |
| `updateManual(yawRate, pitch, speed, trigger)` | **手动瞄准**，摇杆给角速度、俯仰与转速由操作手给 |

---

## 2. 坐标系与符号约定

全部沿用 RoadRunner / `FTC_Format.md` 的约定：

- 场地坐标系：原点在场地某固定点，`x`、`y` 为英寸，`heading`（记作 θ）为**车头朝向**，逆时针为正。
- 车体相对坐标系：`x` 指向**车头**，`y` 指向**车体左侧**。
- 平转角 `yaw`：`yaw = 0` 表示两个发射器朝向车头方向，**逆时针为正**。
- 平转机械行程：`yaw ∈ [-yawRange, +yawRange]`，默认 `yawRange = π/2`（即 **±90°**）。任一朝向在该区间内的表示是唯一的，所以代码中**不叠加 2π 分支**。
- 角度归一化：`Vector2D.normalizeAngle(a)` 把角度折算到 `(-π, π]`。

因为硬限位在 ±90°，超出部分会被饱和钳制（而不是折到另一侧）；`+90°` 与 `−90°` 是相反朝向而非同一朝向，因此跨缝（`±π`）抑制逻辑在默认行程下不会触发。

---

## 3. 自动瞄准解算

入口：每个 `Turret` 实例各自调用 [Turret.update(allowFire, preload, forceRelease)](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L182-L258)，每帧调用一次。

> **球门来源**：`Turret` 自己不选门，每帧读 `RobotPosition.getGoalPose()`。该缓存由 `RobotPosition.update()` 按以下优先级刷新：
>
> 1. **本帧 MT1 非 MIDDLE 观测**（`AUDIENCE_UP` / `AUDIENCE_DOWN`）优先级最高，直接决定球门；
> 2. 否则保持上一帧选择（最近一次非 MIDDLE 读数，或 TeleOp 中操作手手动设置：双人模式为 GP2.LT/RT，单人模式为 GP1.LT/RT）；
> 3. 从未观测到抬升侧、操作手也未设置时默认 Up。
>
> - `AUDIENCE_UP` → 本颜色的 `*AudienceUp`；`AUDIENCE_DOWN` → `*AudienceDown`（抬升侧 = 打同侧）。
> - 操作手手动入口：`RobotPosition.setManualGoalDown(boolean)`（TeleOp 按键映射见 §10）。
>
> ⚠️ 自动阶段底盘用的 `AutoAimAction` / `AutoTurretAimShootWithChassisAction`（两套程序族各一份）
> 不再修改全局 AimMode，而是直接对两个实例分别调用：大球 `turretBig.update(false, preload, false)`
> （仅预载）、小球 `turretSmall.update(allowFire && triggerEnabled, preload, false)`（负责发射）。
> 因此自动阶段只用小炮台发射，大炮台按自身平分线预载、扳机恒关。详见 §3.0 与
> [AimCalc §2.3](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/AimCalc.md)。
>
> ⚠️ TeleOp 中 GP1.LT/RT 的车头瞄准**不读** `RobotPosition.getGoalPose()`：它按扳机与颜色直接选择车头球门（见 §10），只影响车头朝向，不改写炮台/共享球门。因此按住 GP1 扳机时车头与炮口可能暂时指向不同球门，这是有意保留的操作便利。
>
> ⚠️ **仅在双人模式下**成立。**单人模式**里 GP1 一人操控全部，LT/RT 同时承担两职责：既调用 `setManualGoalDown()` 选择炮台/共享球门，又让车头同步瞄准该球门（见 §10.3）。

### 3.0 瞄准模式（大球 / 小球 / 共同，默认共同）

`TeleOpMainBase.AimMode` 仅决定**哪一侧允许发射**；两个炮台各自恒按自己的平分线瞄准
（“该炮台位置 → 球门两端点 `E±`”两条方向的角平分线）。

- **双人模式**：操作手在**自动瞄准**下用 **GP2.LB** 循环 `BOTH → BIG → SMALL → BOTH`（`TeleOpMainBase.cycleAimMode()`）。
- **单人模式**：用 **GP1 十字键**直接设定 —— ↑ = `BOTH`、← = `SMALL`、→ = `BIG`（`TeleOpMainBase.setAimMode(...)`，边沿触发）。

每局重置为 `BOTH`。

| 模式 | 允许发射侧 | 另一侧 |
| --- | --- | --- |
| `BIG` | 大球（`allowedBig = true`） | 小球：按自身平分线瞄准并预载，`allowFire = false`，扳机恒关（含 GP2.RB） |
| `SMALL` | 小球（`allowedSmall = true`） | 大球：按自身平分线瞄准并预载，`allowFire = false`，扳机恒关 |
| `BOTH` | 两侧（`allowedBig = allowedSmall = true`） | — |

**平分线几何**（`AimGeometry.bisectorToGoalYaw`）：球门前沿中点 = `RobotPosition.getGoalPose()`，
球门宽 20 in（`HypParams.GoalHalfWidthIn = 10 in`），端点 `E± = (goal.x, goal.y ± 10)`。
对每个炮台以其安装位置 `p_s = shooterGroundPos(pose, relPos)` 为观察点，分别求到 `E+` / `E-`
的单位方向向量 `u+` / `u-`：

- `|u+ + u-| > 1e-4`：取和向量方向 `atan2(w.y, w.x)` 作为场地系炮口方向；
- 两端点方向夹角约 180°（和向量退化）：取垂直于球门线段的法向，并选择指向场地中心 `(0,0)` 所在半侧的方向；
- 车体相对目标 `targetYaw = normalizeAngle(fieldYaw − pose.heading)`，再钳制到 `±YawController.yawRange`。

旧版固定内收差角 `toeInDeg`、BOTH 左右端点动态分配、`dualBeamFeasible` 双束可行判定均已废弃
（`AimGeometry.bisectorYaw` / `dualBeamFeasible` 仍保留为纯工具方法，`Turret` 不再调用）。

### 3.1 发射器实际位置

发射器旋转中心在车体上的投影由 `RelPosBig` / `RelPosSmall` 给出（车体相对坐标，英寸），见 [Turret.java](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L43-L54)：

```java
public static Vector2D RelPosBig = new Vector2D(0, 0);   // todo: 实机标定
public static Vector2D RelPosSmall = new Vector2D(0, 0); // todo: 实机标定
```

旋转到场地系（逆时针旋转 θ）：

$$
p_s = p + R(\theta)\, r,\qquad
R(\theta)=\begin{bmatrix}\cos\theta & -\sin\theta\\ \sin\theta & \cos\theta\end{bmatrix}
$$

即 [AimGeometry.shooterGroundPos](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/AimGeometry.java#L25-L30) 中（`Shooter.solve` 与 `Turret.goalBodyYaw` 都调用它）：

```java
Vector2D rotated = Vector2D.rotate(relPos != null ? relPos : Vector2D.ZERO,
        pose.heading.toDouble());
return new Vector2D(pose.position.x + rotated.getX(),
        pose.position.y + rotated.getY());
```

`RelPos` 是**车体坐标系下的固定偏移**（发射器相对机器人几何中心的安装位置），不是随 yaw 变化的量——发射器绕平转轴旋转，但旋转中心本身在车体上不动。

### 3.2 所需平转角

方位角（场地系）：

$$
\beta = \operatorname{atan2}(y_g - y_s,\; x_g - x_s)
$$

所需平转角（车体相对，逆时针为正）：

$$
yaw = \operatorname{wrap}(\beta - \theta) \in (-\pi,\ \pi]
$$

### 3.3 射程

每个炮台独立按自己的**平分线**瞄准：沿场地朝向 `φ = θ + targetYaw` 与球门前沿直线 `x = x_g` 求交
（[AimGeometry.rangeAlongRayToX](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/AimGeometry.java)）：

$$
d = \frac{x_g - x_s}{\cos\phi},\qquad \cos\phi \ne 0,\ d > 0
$$

例：炮台方向与球门前沿（y 轴）夹角 30°、垂直距离 20 in，则 `d = 20 / cos 60° = 40 in`。
射线背向球门面或几乎平行（`|cos φ| ≤ 1e-6`、`d ≤ 0`），或平分线本身退化（`targetYaw` 非有限）时
视为**平转不可行**：保持上一帧目标与解算、`autoYawFeasible = false`、不自动发射，**不**退化为点距离
（首帧无上一帧解算时用 `Shooter.solve(pose, goal, relPos)` 兜底）。

两种射程都作为 M1/M4 仰角回归与 M2/M5 转速线性模型的输入（解算前先钳到各自标定区间）。

### 3.4 连续瞄准模型（大球 M1~M3 / 小球 M4~M6）

仰角是连续量。每颗球持有 **3 个独立模型**，大球与小球的参数、标定表完全分开：

| 编号 | 模型 | 公式 | 实现 |
| --- | --- | --- | --- |
| M1 / M4 | 射程 → 仰角（余切线性回归） | `cot α = cotSlope·R + cotIntercept`，`α = atan2(1, cot α)` | `Params.pitchCot`（`PitchCotModel`） |
| M2 / M5 | 射程平方 → 转速平方（线性回归） | `s² = speedSlope·R² + speedIntercept`，`s = sqrt(s²)` | `Params.speedModel`（`SpeedModel`） |
| M3 / M6 | 仰角 → 俯仰舵机位置（分段线性插值） | 按标定点 `(posᵢ, αᵢ)` 线性插值 | `Params.pitchInterp`（`PitchInterpModel`） |

- 射程 `R` 一律先钳到该球模型的 `[minRange, maxRange]`，**区间外取端点值，不做外推**。
- M3/M6 的 `pitchPosPoints` 必须按升序、与 `pitchDegPoints`（实测仰角，deg）一一对应，至少 2 点；α 超出表端点时取端点位置。
- 解算出的俯仰位置再按 `Params.pitchQuantStep`（默认 0.005）量化，避免射程噪声让目标逐帧微跳、反复重置俯仰到位计时。
- 静态块示例（**数值为占位，必须实机标定**）：

```java
BIG_PARAMS.pitchCot.minRange = 30.0;
BIG_PARAMS.pitchCot.maxRange = 85.0;
BIG_PARAMS.pitchCot.cotSlope = -0.012;
BIG_PARAMS.pitchCot.cotIntercept = 1.31;
// 转速模型 s² = k·R² + n：以下为占位（0），需按平方模型重新拟合
BIG_PARAMS.speedModel.speedSlope = 0.0;
BIG_PARAMS.speedModel.speedIntercept = 0.0;
BIG_PARAMS.pitchInterp.setPitchPoints(
        new double[]{0.20, 0.35, 0.50},     // 舵机位置（升序）
        new double[]{70.0, 61.0, 52.0});    // 对应实测仰角 (deg)
```

**契约与陷阱**：

- `getMaxPitch()` 取 M3/M6 标定表位置的最大值（表为空/非法时回退 `pitchMax`），用于无效定位时的安全姿态。
- 任一模型非法（长度不足、非有限值、`minRange ≥ maxRange`）时 `solve()` 退化为 `pitchMax` + 转速 0，即**不会自动发射**——这是"未标定"的典型症状，先把 6 个模型填齐。
- 标定顺序：先用 `PitchInterpCalibration` 标 M3/M6，再用 aimcalib（`AimModelCalibrationTuner`）采集带 α/cot 的样本，程序外拟合 M1/M2/M4/M5。

### 3.5 转速与钳制

```math
m = \text{speedSlope}\cdot \hat d^{\,2} + \text{speedIntercept},\qquad
n^\* = \operatorname{round}\!\left(\sqrt{\max(m,\ 0)}\right),\qquad
\hat d = \operatorname{clamp}(d,\ \text{minRange},\ \text{maxRange}),\qquad
n = \operatorname{clamp}(n^*,\ 0,\ \text{speedMax})
```

`d̂` 是**钳到该球转速模型标定区间内**的射程：模型只在标定区间内成立，区间外取边界值而不外推。

`speedMax` 来自该发射器的 `FlywheelParams`（BIG/SMALL 各自独立）；目标变化小于 `speedDeadband` 时不刷新，避免位姿噪声反复清零飞轮稳态计数。

### 3.6 单炮台平分线（每侧独立）

两个炮台已各自独立驱动（`turretBig` / `turretSmall`），不再有共享电机与内收差角。
每个实例按自己的安装位置 `p_s = shooterGroundPos(pose, relPos)` 计算
`targetYaw = AimGeometry.bisectorToGoalYaw(pose, p_s, goal, GoalHalfWidthIn, FIELD_CENTER)`：

```math
u_\pm = \frac{E_\pm - p_s}{\lVert E_\pm - p_s\rVert},\quad
w = u_+ + u_-,\quad
\text{fieldYaw} = \operatorname{atan2}(w_y, w_x)\ \ (\lvert w\rvert > 10^{-4})
```

- 用单位向量求和再取角可正确处理跨 `±π` 的回绕（例如 `+179°` 与 `−179°`）。
- **180° 退化保护**：若 `|w| ≤ 1e-4`（炮台位于球门两端点连线附近，两端点方向近似相反），
  取垂直线段法向 `n = (-seg.y, seg.x)`；若 `dot(n, fieldCenter − p_s) < 0` 则取 `-n`，
  保证指向场地中心 `(0,0)` 所在半侧；恰好为 0 时保持 `+n` 作为确定性兜底。
- `autoYawFeasible = |targetYaw| ≤ YawController.yawRange`，否则保持上一帧目标、不自动扣扳机。
- `chassisAimMode == true` 时强制 `targetYaw = 0`、`autoYawFeasible = true`（由底盘旋转瞄准）。

### 3.7 算例

设车位于 `p = (0, 0)`、`θ = 0`，球门在 `p_g = (0, 60)`（正左方 60 in），`GoalHalfWidthIn = 10`，
大球 `RelPosBig = (0, 3)`：

- 大球：`p_s = (0, 3)`，端点 `E± = (0, 50/70)`，`u+ = u- = (0, 1)`，`w = (0, 2)`，
  `fieldYaw = 90°`，`targetYaw = 90°`；
- 射程沿 `φ = 90°`：`d = (x_g − x_s)/cos90°` 平行于球门线 → NaN → 走“平转不可行”安全通路；
- 若车头朝向使射线指向球门前沿，则 `d` 作为 M1/M4 与 M2/M5 的输入（射程先钳到 `[minRange, maxRange]`），
  再由 M3/M6 插值出 `pitch`、由转速模型得到 `speed`。

---

## 4. 自动发射门控（扳机逻辑）

### 4.1 无有效定位的安全分支

若 `RobotPosition` 不存在，或 `pose` / `goal` 的 `x` / `y` / `heading` 有任何非有限值（NaN/Inf），走安全分支：

- 平转保持上一帧目标（不再重新瞄准）；
- 本实例发射器 `speed = 0`、`pitch = getMaxPitch()`、扳机**关闭**；
- `autoYawFeasible = false`，清空 `TriggerGate`，返回 `false`。

### 4.2 本帧目标分配（每个 `Turret` 实例独立）

优先级（[Turret.resolveTarget](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java)）：

| 条件 | 速度 / 仰角 |
| --- | --- |
| `forceRelease == true` | 解算值 `sol.speed` / `sol.pitch`（扳机强制释放，无视就绪与不可达） |
| 否则 `!autoYawFeasible` | **保持上一帧**速度与仰角（不重新装填，等炮台转回来） |
| 否则 `allowFire == true && sol.rangeValid` | 解算值 |
| 否则（不允许发射 / 射程无效） | **预载规则** `preloadFor(...)`（见第 5 节） |

### 4.3 就绪与发射

单实例内：

```java
boolean canFire = autoYawFeasible && yawReady && mechReady && sol.rangeValid;
```

即"可发射"必须同时满足：**指向可达** + **平转到位** + **飞轮与俯仰到位** + **射程有效**。其中：

- `yawReady`：`YawController` 的到位判据（编码器实测误差连续帧数，见第 6 节）；
- `mechReady`：`Shooter.updateMechanisms(...)` 的返回值 = `isReady()`，即
  `targetSpeed > 0 && calculator.isSettled() && (now − pitchCommandTime) ≥ pitchSettleTime`。
  俯仰舵机无位置反馈，只能用"目标变更后经过 `pitchSettleTime`（0.25 s）"近似到位；飞轮用误差带稳态判据（连续 10 帧）。

**⚠️ 由此推出的行为边界**：`isReady()` 依赖 `FlywheelCalculator.isSettled()`（连续 10 帧在误差带内），而目标转速只在解算值变化超过 `speedDeadband = 20 tick/s`（对应射程约 0.6 in）时才刷新。**底盘一移动，射程逐帧变化就会不断刷新目标转速、清空稳态计数，可发射状态永远不成立**——当前实现只支持"停车发射"：行驶中（run-and-gun）在数学上不可能进入可发射状态，扳机只能靠 `fireHoldTime` 的保持窗口断续续上。这是 `speedDeadband` 与 `isSettled` 的耦合结果，不是标定问题；底盘原地旋转同理（`θ` 一变，`yaw` 目标就变）。

### 4.4 最短释放保持 `fireHoldTime`

```java
boolean yawHoldOk = autoYawFeasible && yawReady && sol.rangeValid;   // 指向必须仍然有效
gate.update(forceRelease, allowFire, autoYawFeasible, canFire,
        yawHoldOk, nowSec, holdSec);
```

四个分支的实际顺序在 `TriggerGate.update` 内（`forceRelease` 优先于 `!allowFire || !feasible`）：

| 条件 | 动作 |
| --- | --- |
| `forceRelease` | `fired = true`，保持窗口清零（松手当帧即由下一分支关闭） |
| `!allowFire \|\| !feasible` | `fired = false`，保持窗口清零 |
| `canFire` | `fired = true`，窗口推到 `now + fireHoldTime` |
| 否则 | `fired = yawHoldOk && now < holdUntil` |

要点：

- 一旦开始释放，**至少连续释放 `fireHoldTime`（0.15 s）**，条件中断时先看截止时刻，超时才关闭。
- 目的：自动瞄准下转速随射程逐帧重算，`speedDeadband = 20 tick/s` 只能吸收小抖动，边界附近 `isReady()` 会真假交替；若每帧重判，扳机舵机会逐帧开合、打断装填。
- **保持窗口只吸收"转速/俯仰就绪"的抖动，不吸收"指向失效"**：窗口内仍要求 `yawHoldOk`。否则球门切换（HIVE 翻转 → 目标跳变近 180°）或底盘持续转动时，只要出现一帧就绪，扳机就会被连续打开整个保持时长——120°/s 下 0.15 s 相当于约 **18° 偏角**出球。
- **立即关闭的四种情况**（不进保持窗口）：取消 `allowFire`、`autoYawFeasible` 变假（含夹角退化）、平转未到位（`yawReady` 假）、强制释放松手。
- 0.15 s 参考舵机单次动作时间，`fireHoldTime` 应 **≥ 舵机行程时间**，否则保持无意义。

### 4.5 返回值的语义

`Turret.update(boolean, boolean, boolean)` 的 `boolean` 返回值只表示**本侧是否具备发射条件**（`canFire`，已包含平转到位、机构就绪与 `rangeValid`），与 `allowFire` 和强制释放无关；**本帧是否真的扣了扳机**看 `turret.isFiring()` 或遥测 `Auto fired`（对应单侧 `TriggerGate.isFired()`）。上层若要用"已发射"做状态机，请读 `isFiring()` 或遥测或自行判断，不要拿返回值代替。

---

## 5. 预载（Preload）规则

`allowFire == false`（或该侧射程无效）时按 [preloadFor](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L820-L838) 决定速度与仰角：

| 条件 | 速度 | 仰角 |
| --- | --- | --- |
| 射程 < `minRange`，或车辆位于不可发射区（`HypParams.NoShootArea != null && Contains(x, y)`） | `min(near.speed, preSpeedMax)`（预载关闭时 0） | `minRange` 处解算位置 |
| 射程 > `maxRange` | `preSpeedMax`（预载关闭时 0） | `maxRange` 处解算位置（该发射器最远有效射程对应的最高舵机位） |
| **区间内** | `min(sol.speed, preSpeedMax)`（预载关闭时 0） | **解算位置 `sol.pitch`** |

设计意图：

- **预载关闭只停飞轮**：仰角仍按上表驱动，目标不跳变，恢复预载时无需重等 `pitchSettleTime`。
- **近端/禁射区**：用最近有效射程的解算姿态预载，保证离开后重新出球的准备时间最短。
- **远端**：用最远有效射程的仰角 + 最大预载转速，避免按钳制后的端点转速"假预载"。
- **射程门控**：`ShotSolution.rangeValid == false` 的一侧只预载、不发射（`forceRelease` 仍可越过）。


---

## 6. 手动瞄准（三种 YawMode）

手动不是"给绝对角度"，而是**把摇杆的角速度积分成一个被维持的角度**，再按模式映射成车体相对 yaw。入口 [updateManual](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L380-L413)。

### 6.1 速率积分

```math
manualAngle \mathrel{+}= \omega \cdot \Delta t
```

- `dt = now − lastManualTime`；首帧（`lastManualTime == 0`）、`dt ≤ 0` 或 `dt > 0.1 s` 时用标称值 **0.02 s**，防止一次积分大跳变。
- 首帧先用编码器实测角初始化（`rebaseManualAngle(measuredYaw(), ...)`），保证**上电瞬间目标 = 当前实际角度**，不会猛转。
- 摇杆回中 → `ω = 0` → 角度保持不变（与底盘的速度控制同构）。TeleOp 中 `ω = −stickX × maxYawRate(120°/s)`。

### 6.2 三种模式

| 模式 | 被维持的量 `manualAngle` | 映射到车体相对 yaw | 越过限位的行为 |
| --- | --- | --- | --- |
| `RELATIVE` | 车体相对 yaw 本身 | 直接使用 | **饱和钳制**到 ±`yawRange` |
| `ABSOLUTE` | 场地绝对朝向 | `out = clampToRange(manualAngle − θ)` | 输出钳制 + **只回写 2π 折算** |
| `GOAL` | 相对球门方位的偏差 | `out = clampToRange(bearing + manualAngle)` | 输出钳制 + **只回写 2π 折算** |

`bearing = goalBodyYaw(pose, goal)`，即**本炮台**指向球门两端点的角平分线方位
（与自动瞄准同一函数 `AimGeometry.bisectorToGoalYaw`，自然处理 180° 退化：取指向场地中心一侧的法向）。
`goalBodyYaw` 返回 NaN 时（输入位姿/球门无效）**保持上一帧有效方位**；从未有效则把当前平转目标
**锁存**为基准，此后不再回读 `getTargetYaw()`（避免 `bearing ← 上一帧输出` 正反馈）。

实现见 [clampManualAngle](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L472-L491)：

- **REL 必须饱和，不能折叠**。`manualAngle` 就是相对 yaw，撞限位后再推一步若"折到另一端"，炮台会反向整圈扫回，推杆方向也反转。所以用 `clampAngle`（纯饱和）。
- **ABS/GOAL 只回写 2π 折算，不回写钳制值**：`manualAngle = normalize(raw) − offset`，其中 `raw = manualAngle + offset` 是**未钳制**的期望相对 yaw。`normalize` 只消去 2π 歧义，锁定语义不变，状态每帧有界；若改成回写钳制后的输出（`out − offset`），一旦 `|raw| > yawRange`，锁定的场地朝向就被永久改写成限位方向——车体转回可达区间后炮台仍指向错误方向，表现为「ABS 锁不住绝对方向」（`yawRange = π` 时在 ±180° 处触发，限位更小时会频繁触发）。
- **ABS/GOAL 缺定位**（`pose == null` 或 `goal == null`）：只做折算 + 钳制输出，**不写回状态**（此时 `manualAngle` 的语义不是相对 yaw，可能停在别的 2π 分支）。

### 6.3 模式切换的连续性

`setManualYawMode(mode)`（[Turret.java](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L341-L350)）在 `manualInitialized` 后执行 `rebaseManualAngle(yawController.getTargetYaw(), pose, goal)`：

- 以**上一帧已钳制的目标**为基准换算新的被维持量 → 切换瞬间下发目标**连续，不跳变**；
- `rebaseManualAngle` 只在换算基准上做加减 θ / bearing，不会换到不可达角度。

循环顺序：`RELATIVE → ABSOLUTE → GOAL → RELATIVE`（`cycleManualYawMode()`）。

自动 → 手动切换时：`Turret.update(自动)` 会把 `manualInitialized = false`；再次进手动时用**实测角**重新初始化，避免沿用上一次手动的 `manualAngle` 造成一帧大角度突跳。

### 6.4 模式选择的实战建议

| 场景 | 推荐模式 |
| --- | --- |
| 想固定炮口相对车身的朝向（例如贴墙扫射） | `RELATIVE` |
| 车体在转、炮口要锁死某个场地方向（例如锁定球门侧） | `ABSOLUTE` |
| 车体乱转，只想微调"相对球门偏左/偏右" | `GOAL`（偏差 0 时与自动瞄准同向） |

---

## 7. 平转控制 `YawController`（舵机直写 + 绝对编码器反馈）

### 7.1 硬件与换算

每个 `YawController` 对应一侧，构造 `(HardwareMap, Telemetry, Turret.Side)`：

- 舵机：`yawBig` / `yawSmall`；
- 绝对模拟编码器：`encoderBig` / `encoderSmall`（`AnalogEncoder`，电压 → [0,2π) 角度 → 环绕展开增量 → EMA 滤波）。

换算公式（每帧 `update(targetYaw)`）：

1. **钳制**：`targetYaw` 钳到 `±yawRange`（默认 π/2）；
2. **目标死区**：与已保持目标 `heldTargetYaw` 比较，变化 < `targetDeadbandRad`（默认 0.005 rad）
   时沿用旧目标，抑制舵机高频抖动；首次调用直接建立基准；
3. **目标角度 → 舵机位置**：

```math
rawPos = servoZeroPos + \frac{targetYaw}{servoRadPerPos},\qquad
pos = \operatorname{clamp}(rawPos,\ lo,\ hi)
```

   `lo = max(0, min(servoMinPos, servoMaxPos))`、`hi = min(1, max(servoMinPos, servoMaxPos))`；
   `servoRadPerPos` 绝对值过小时按 1.0 保护。每帧 `servo.setPosition(pos)`，
   位置保持由舵机内部完成；
4. **编码器 → 实测 yaw**：先 `encoder.setAlpha(encoderAlpha)` 再 `encoder.update()` 采样一次，

```math
measuredYaw = \operatorname{normalizeAngle}\!\left(
\frac{encoderDir\cdot(encAngle - encoderZeroRad)}{encoderRadPerYaw}\right)
```

   `encoderRadPerYaw` 接近 0 时按 1.0 保护；
5. **到位误差**：`error = normalizeAngle(targetYaw − measuredYaw)`（自然处理 ±π 环绕）。

### 7.2 到位判据

```java
if (|error| <= onTargetToleranceRad) onTargetCount++; else onTargetCount = 0;
onTarget = onTargetCount >= onTargetFrames;
```

- `onTargetToleranceRad = 0.03 rad`（≈1.7°）、`onTargetFrames = 3`。
- 连续 3 帧去抖：防止舵机扫过目标瞬间在容差带内误判到位。
- 与旧版不同：不再判定角速度、没有折返抑制（绝对编码器直接测实际角，且 `|encoderRadPerYaw·yawRange| ≤ π`
  约束下单圈内无歧义）。

### 7.3 生命周期

- `update(targetYaw)`：每帧调用一次，返回 `onTarget`；
- `getMeasuredYaw()`：立即采样编码器并返回实测 yaw（手动模式首帧初始化用）；
- `stop()`：清空到位计数/误差状态，**不**向舵机写位置（舵机保持最后指令；停靠前应先 `updateStow()` 把目标写回 0）；
- `setTelemetry()`：输出 `Yaw target (deg)`、`Yaw current (deg)`、`Yaw error (deg)`、`Yaw on target`、
  `Yaw servo pos`、`Yaw encoder (deg)`。

---

## 8. 飞轮速度环

参数集中在 [FlywheelParams](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/Shooter/FlywheelParams.java) 的 `BIG` / `SMALL` 两份实例，`Shooter` 每帧 `params.flywheel.applyTo(calculator)` 后调用一次 `calculate(...)`：

```math
\text{duty} = s\,(k_S\operatorname{sgn}\omega^\* + k_{ff}\omega^\*) + k_P(\omega^\*-\omega_f) + k_I\!\int(\omega^\*-\omega_f)
```

`s = 电压归一化系数`（`useVoltageNorm`，以 `vBusNominal = 12 V` 为基准，`[vScaleMin, vScaleMax] = [0.85, 1.25]` 限幅，`tauBus = 1.0 s` 低通）。

`Shooter.update` 中与本指南直接相关的量：

| 参数 | 默认 | 作用 |
| --- | --- | --- |
| `speedDeadband` | 20 tick/s | 目标差小于该值不刷新目标，避免位姿噪声反复清零稳态计数（≈0.6 in 射程，是"行驶中打不了"的直接原因，见 §4.3） |
| `pitchCot` | 已标定（大球 15~65 in / 小球 32~63 in） | M1/M4 射程→仰角余切回归；模型未标定 ⇒ 永不自动发射 |
| `speedModel` | 已标定（大球 15~65 in / 小球 32~63 in） | M2/M5 射程→转速平方线性回归 |
| `pitchInterp` | 空表 | M3/M6 仰角↔舵机位置分段线性插值；至少 2 点、按 pos 升序，空表 ⇒ 永不自动发射 |
| `pitchQuantStep` | 0.005 | 俯仰目标量化步长，避免目标逐帧微跳反复重置 `pitchSettleTime` |
| `pitchMin` / `pitchMax` | 0.0 / 1.0 | 机械行程（实机即舵机全行程 0~1）：手动摇杆映射到该区间，自动解算位置也被钳进该区间 |
| `preSpeedMax` | 大球 1700 / 小球 1850 tick/s | 预载转速上限；解算超过它就退化为「该转速 + 解算仰角」 |
| `pitchSettleTime` | 0.25 s | 俯仰目标变更后的近似到位时间（舵机无位置反馈） |
| `triggerOnPos` / `triggerOffPos` | 1.0 / 0.0 | 扳机释放 / 关闭的舵机位置 |
| `settleFrac` | 0.02 | 稳态判据的误差带宽（相对目标转速） |
| `settleFrames` | 10 帧 ≈ 0.1 s | 连续误差在带内才算 `isSettled()` |

转速上限 `speedMax` 不在这里，而在 `FlywheelParams`（`BIG` / `SMALL` 各自 2000）。

任一连续模型非法（系数非有限、`minRange ≥ maxRange`、插值表不足 2 点）时自动瞄准退化为"最高仰角 + 转速 0"，`isReady()` 因 `targetSpeed == 0` 恒为假，表现为**永不自动发射**——这是模型未标定的典型症状。

`telemetryDetailed = true` 可展开飞轮控制量分解（`kS` 项、`kff` 项、P 项、I 项、电压系数等），用于整定与复盘。

---

## 9. 自动标定流程

按顺序做，前一步不通过不要做下一步。

### 第 1 步：平转标定 —— `TurretPanCalibration`

OpMode：`TurretPanCalibration`（[文件](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/TurretPanCalibration.java)）

`@Config @TeleOp(name="TurretPanCalibration", group="Tests")`，直接取硬件 `Servo yawBig/yawSmall` 与
`AnalogEncoder encoderBig/encoderSmall`（与 `YawController` 使用同一电压标定与 `encoderAlpha`），
不实例化完整 `Turret`（避免飞轮/扳机干扰）。

- Dashboard 参数：`bigTestPos`、`smallTestPos`（0..1，每帧写入对应舵机）；也可用 gamepad1 摇杆 X 微调
  这两个值并回写静态字段；
- 遥测：每侧舵机位置、编码器电压、编码器角度 (rad/deg)、按当前 `YawController` 静态参数换算的实测 yaw (deg)，
  以及按当前参数把测试位置换算出的期望 yaw (deg)。

标定步骤（同时写入类 Javadoc）：

1. **零位**：小幅摆动找到 yaw = 0（炮台朝车头）的舵机位置 → 填 `bigServoZeroPos` / `smallServoZeroPos`，
   读该处编码器角 → 填 `bigEncoderZeroRad` / `smallEncoderZeroRad`；
2. **传动比与方向**：给一侧舵机一个已知位置增量（如 0.25），读编码器角度变化，求
   `servoRadPerPos`（实际转角 ÷ 位置增量）与 `encoderRadPerYaw`（编码器转角 ÷ 实际转角），
   方向不对则取负 `servoRadPerPos` 或改 `encoderDir`；
3. **安全限位**：设定 `servoMinPos` / `servoMaxPos` 为机械安全区间，在 Dashboard 改参实时核对遥测角度。
4. **俯仰/扳机舵机行程**：扫俯仰舵机全行程记录 `pitchMin` / `pitchMax`；扫扳机舵机记录
   `triggerOnPos` / `triggerOffPos`（完全释放与完全挡住两端）。

> 旧电机 PID 标定类 `TurretTickTest` / `TurretYawTest` / `TickPerRadCalibration` 已随单电机方案删除。舵机**没有位置反馈**，俯仰/扳机仍靠目视 + 试射确认。

### 第 2 步：平转闭环验收 —— `YawController` 静态参数

`YawController` 不再有 PID 整定项，只需在 Dashboard / 静态默认值里核对：

- `yawRange`：平转目标钳制范围（默认 π/2，即 ±90°）；
- `targetDeadbandRad`：目标死区（默认 0.005 rad），抑制舵机逐帧微抖；
- `onTargetToleranceRad`：到位容差（默认 0.03 rad ≈ 1.7°）；
- `onTargetFrames`：连续满足容差的帧数（默认 3）；
- `encoderAlpha`：编码器内置 EMA 系数（默认 0.8）；
- 约束 `|encoderRadPerYaw · yawRange| ≤ π`，否则编码器多圈卷绕产生歧义。

用遥测 `Yaw target/current/error (deg)`、`Yaw on target`、`Yaw servo pos`、`Yaw encoder (deg)` 验证：
目标阶跃后 `Yaw on target` 应稳定变 true，且不在 true/false 间长期抖动；若角度换算正确但总差固定偏置，
重做第 1 步零位/方向标定。

### 第 3 步：手动联调 —— `TurretManualTest`

OpMode：`TurretManualTest`

| 手柄 | 功能 |
| --- | --- |
| GP2 左摇杆 X | 手动平转**目标角**（`targetYaw = −stickX × yawRange`，直接位置控制） |
| Dashboard | `targetPitchBig` / `targetPitchSmall` 设仰角 |
| GP2 十字键 上/下 | 大球转速 ±`speedStep = 100` |
| GP2 十字键 左/右 | 小球转速 ±`speedStep` |
| GP2 RB / LB | 大球 / 小球扳机 |
| GP2 RT | intake（`sweeperMotor`）直通 |

检查项：摇杆打到限位时是否**停住而不是绕整圈**、`Fire ready big/small` 是否随转速到位变真、电池电压跌落时飞轮是否仍能到位。

> 注：本 OpMode 直接下发**目标角**（`−stickX × yawRange`），不经过 `updateManual` 的速率积分与三模式，因此 `RELATIVE / ABSOLUTE / GOAL` 的验证要在 `TeleOpMainBase`（GP2 X 循环）里做。

### 第 4 步：射程-转速模型标定 —— `AimModelCalibrationTuner`

OpMode：`AimModelCalibration`（group `Tuning`，[文件](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/Tuning/AimModelCalibrationTuner.java)）

**主控（GP1）**

| 按键 | 功能 |
| --- | --- |
| 左摇杆 / 右摇杆 X | 底盘平移 / 旋转 |
| LB / RB | 集球器 吃球 / 输出 |
| A | 重新视觉复位（采集 `CALIB_DURATION_MS` 的 MT1 均值覆盖定位） |
| X | 切换有头/无头模式 |
| B | 切换炮台：保持 0° ⇄ 指向球门 |
| Y | 切换「自动参数」：每帧用 `Shooter.solve` 的仰角 + 转速驱动炮台（随射程实时刷新），忽略 Dashboard 发射参数 |
| 十字键 左 / 右 / 上 | 瞄准模式：小球 / 大球 / 共同（BOTH） |
| 十字键 下（按住） | 释放当前瞄准模式允许的扳机（小球模式→小球、大球模式→大球、共同→两侧；上升沿记一发） |

本 OpMode **不使用副控**。指向球门时，两个炮台各自指向“本炮台位置 → 球门两端点”方向的角平分线
（超出 `yawRange` 时钳制）；十字键左/右/上只切换允许发射侧（`TeleOpMainBase.AimMode`：小球 / 大球 / 共同）。

**仰角与转速**：默认由 Dashboard 的 `pitchBig` / `pitchSmall` 与 `targetSpeedBig` / `targetSpeedSmall` 给定；
开启「自动参数」（Y）后改用模型解算值。

流程：

1. **先标定 M3/M6**：Dashboard → `PitchInterpCalibration` → 把大/小球分别摆到若干舵机位置，用量角器量出 α，按 `A`（大球）/ `B`（小球）记录；两球的表分开存储。
2. Dashboard → 打开 `AimModelCalibration` → 点 **Start**（先开 Logging）。
3. 上电时把车放在 `HypParams.ResetPoseRed/Blue` 对应的位置（A 视觉复位的参照点）。
4. 把 `pitchBig` / `pitchSmall` 设成 M3/M6 标定点表中的位置（运行中可实时改）。
5. 把车开到覆盖各球有效射程（大球 15~65 in、小球 32~63 in）的多个距离（大球至少 6 个点，含区间两端与中间），每个距离调转速直到稳定命中；出球用主控十字键下（按住），用十字键左/右/上选择只打小球 / 只打大球 / 两侧都打。
6. 每发样本自动记录：`range / targetSpeed / actualSpeed / pitchPos / pitchDeg / cot(pitchDeg) / aimErrorDeg / ready / busV`（α 与 cot 由该球现有 M3/M6 换算）。
7. **Stop** → 导出 CSV（Dashboard Logging）。程序外筛选样本并做最小二乘：

   ```text
   (!requireSettled || ready) && |aimErrorDeg| <= 2.0°
   M1/M4：x = range, y = cot(pitchDeg) → cotSlope / cotIntercept
   M2/M5：x = range², y = targetSpeed²  → speedSlope / speedIntercept
   ```

   > 本程序已不再提供「命中」标记，样本筛选只能依据 `ready` 与 `aimErrorDeg`；需要按命中筛选时，
   > 请用 CSV 的时间戳与录像/人工记录对照。

8. 把 `cotSlope/cotIntercept`、`speedSlope/speedIntercept` 与 M3/M6 的 `pos/deg` 数组抄回 [Shooter.java 静态块](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Shooter.java)。两个 OpMode 都**不会**自动写回（`PitchInterpCalibration` 运行中写入仅当次有效）。

大球、小球各自独立：M1/M2/M3 与 M4/M5/M6 的参数不得共用。

注意事项：

- 每次打点前先确认**平转已到位**（遥测 `AutoYaw on target` / `aimErrorDeg` 在容差内）。
- `requireSettled = true` 时只接受发射瞬间飞轮已稳定的样本；若飞轮整定不理想可临时设 false，但回归结果偏差会变大。
- 每个发射器最多保留 `maxShotsKept = 60` 发（超出丢最旧），标定中途不必重启。
- 同一组样本**不要在中间改 `pitchBig/pitchSmall`**：M1 的 y 值依赖当前 pos 换算出的 α，跨位置混采会把模型拟合错；换位置就换一组数据。

### 第 5 步：`RelPosBig` / `RelPosSmall`

这两个值只影响"发射器绕平转轴"的位置修正，量级很小（几英寸），但有三个实际作用：

1. 两个发射器指向同一球门时 `yaw` 不同，平分角补偿；
2. `GOAL` 手动模式的 `bearing` 基准；
3. 极近距离（< 20 in）时射程差异明显。

标定方法（任一）：

- **卷尺法**：以机器人几何中心为原点，量发射器旋转中心的车体坐标 `(x前, y左)`，直接填 `RelPosBig/Small`（注意 `y` 向左为正）。
- **指向法**：车停在已知位姿，把炮台转到使炮口对准远处一个已知场地坐标的目标，用测得 `yaw` 反解出 `RelPos`（两条不同方向的观测即可三角定位）。

标定完请把 `todo:` 注释删掉。

### 第 6 步：整机验收

在 `TeleOpMainBase` 里按第 10 节的比赛操作跑一遍：自动瞄准 → 等 `Fire ready` 变真 → 按住 A 发射；确认两个炮台各自指向自己的平分线、摆到球门线两端点之间（180° 退化）时指向场地中心一侧、AimMode 切 BIG/SMALL/BOTH 只切换允许发射侧、电池跌到 11 V 仍能到位。

---

## 10. 比赛操作（`TeleOpMainBase`）

OpMode：[TeleOpMainBase](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/CompetitionOpmode/TeleOpMainBase.java)

> 支持**双人模式**（GP1 底盘 + GP2 炮台，默认）与**单人模式**（GP1 一人操控全部）两套按键映射。
> 用 **GP1 十字键↓** 边沿在两种模式间切换。单人模式下的按键映射见 §10.3。

### 10.1 双人模式 · 主控 GP1（底盘）

| 按键 | 功能 |
| --- | --- |
| 左摇杆 | 平移 |
| 右摇杆 X | 旋转 |
| LT / RT | 按住时车头直接瞄准 `aimGoal(true/false)` 选定的球门：红方 LT = AudienceDown / RT = AudienceUp，蓝方相反；只影响车头，不写回炮台球门 |
| X | 无头模式切换（field-centric / robot-centric） |
| A | 重置定位到 `ResetPose` |
| LB / RB | 集球器 吃球 / 输出 |
| B | 重置球道计数（`RobotPosition.resetBallCount()`） |

### 10.2 双人模式 · 副控 GP2（炮台）

| 按键 | 功能 |
| --- | --- |
| **B** | 切换 **AUTO / MANUAL** |
| **Y** | 自动瞄准：切换预载（`preload`）；手动瞄准（**按住**）：持续把发射参数复制为当前自动瞄准参数（平转/俯仰/转速），松开后保持，直到再次动摇杆或方向键 |
| **LT / RT（按住）** | 手动选择炮台球门：红方 LT = AudienceDown / RT = AudienceUp，蓝方相反；仅在本帧 MT1 无有效（非 MIDDLE）读数时生效，并保持到下一次有效读数 |
| **X** | 循环手动模式 `RELATIVE → ABSOLUTE → GOAL` |
| **A（按住）** | **发射键**（自动 / 手动都是它，需已武装）：自动模式 = 允许发射（松开即取消，扳机立即关闭）；手动模式 = 同时释放两个扳机。**切模式后必须先松开 A 再按下**（见下） |
| RB（按住） | **仅自动模式**：强制释放大球与小球（无视就绪与平转，也不受武装限制）；被模式屏蔽的一侧（BIG 下的小球 / SMALL 下的大球）仍保持扳机关闭 |
| LB（按下） | **仅自动模式**：循环瞄准模式 `BOTH → BIG → SMALL → BOTH`（默认 BOTH，见 §3.0） |
| 左摇杆 X | 手动平转角速度（满偏 = ±120°/s，回中停在当前角度） |
| 左摇杆 Y | 小球俯仰**速率**（`pitchRatePerSec = 0.8 行程/s`，回中即停在当前角度） |
| 右摇杆 Y | 大球俯仰**速率**（同上） |
| 十字键 上/下 | 大球目标转速 ±100 tick/s |
| 十字键 左/右 | 小球目标转速 ±100 tick/s |

自动模式对两个实例分别调用 `turretBig.update(autoFire && allowedBig, preload, forceRelease && allowedBig)` 与
`turretSmall.update(autoFire && allowedSmall, preload, forceRelease && allowedSmall)`；
`allowedBig = mode != SMALL`、`allowedSmall = mode != BIG`，`forceRelease` 来自 GP2.RB 且与瞄准模式取与。
手动模式对两个实例分别调用 `updateManual(yawRate, pitchBig/pitchSmall, speedBig/speedSmall, triggerBig/triggerSmall)`，
扳机来自 GP2.A。

**手动瞄准按住 Y 复制自动参数**：手动路径下按住 Y 时两个实例都改调 `turret.updateAutoAssist()`
（= `updateAuto(allowFire=true, preload=true, forceRelease=false, triggerInhibit=true)`），
炮台按自动瞄准解算实时驱动，俯仰/转速采用**发射解算值**（不按 `preSpeedMax` 钳制），扳机恒关；
`TeleOpMainBase` 每帧按实例分别把 `getShooter().getTargetPitch()/getTargetSpeed()` 同步为手动目标。
松开 Y 后不再同步：俯仰/转速原样保持，平转由 `updateManual` 以实测角重新初始化（停在当前自动指向），
直到操作手再推摇杆或按方向键步进。解算无效（无定位 / 平转超限）时该实例 `isAutoAimReady() = false`，保留原手动目标。
按住 Y 期间 GP2.A 不发射、送球联动也不动作；松开后 A 恢复为手动发射。

**扳机武装（A 键）**：`TeleOpMainBase.fireArmed` 在**启动时**与**每次 B 切模式后**清零，只有 A 松开过一次才重新置位。原因：手动路径的扳机不带就绪门控（`Turret.updateManual` 直接 `setTrigger`），若切换瞬间 A 仍按住，会在飞轮未转起来、俯仰未到位时立刻出扳机（空打/卡球）。遥测 `Fire armed (A re-press)` 显示当前状态。

**发射结束清空球道计数**：自动/手动两条路径都在扳机 `true → false` 下降沿调用 `RobotPosition.resetBallCount()`；自动路径用 `TriggerGate.justReleased()`（与扳机决策同一真值来源），手动路径用按键边沿。`BallCounter.reset()` 在光路仍被遮挡时把计数置 1 而不是 0，避免该球永久漏计。

遥测 `Aim goal side` / `Aim goal (shared)` 显示炮台当前球门；按住 GP1 扳机时车头可能临时指向另一个门，属预期。

### 10.3 单人模式 · 全部由 GP1 承担

**进入 / 退出**：按 **GP1 十字键↓**（边沿触发）翻转 `TeleOpMainBase.singleOperatorMode`。

切换时自动执行：
- 清空所有长按计时状态（`clearSingleOpHoldStates()`），避免旧按键残留带入新会话；
- **强制 `autoAim = true`**。单人模式没有 GP2.B 切换键，若沿用默认手动会让整套自动瞄准 / 十字键 AIM 模式 / Y 预载全部失效；
- 重置扳机武装（`fireArmed = false`）。

| GP1 按键 | 单人模式功能 |
| --- | --- |
| **十字键 ↓** | 切换单人 / 双人模式 |
| **十字键 ↑** | 自动瞄准 AIM 模式 → `BOTH` |
| **十字键 ←** | 自动瞄准 AIM 模式 → `SMALL` |
| **十字键 →** | 自动瞄准 AIM 模式 → `BIG` |
| 左摇杆 | 底盘水平平移 |
| 右摇杆 X | 底盘旋转 |
| **X** | 切换无头模式（`exchangeUseNoHeadMode()`） |
| **Y** | 自动瞄准下翻转**预载开关**（`preloadEnabled`）；手动瞄准下暂不提供 |
| **A（按住）** | 底盘 `stop` + 采集视觉位姿；松开用均值复位定位（与双人模式 A 完全一致，走共用逻辑） |
| **B（长按 ≥500ms）** | 持续吐球（`sweeper.setOutput()`），松手即停；阈值 `singleOpBLongPressMs` |
| **Start** | 重置球道计数（双人模式此职责在 B） |
| **LT（按住）** | 吸球（`sweeper.setEat()`）+ 底盘同步瞄准球门 + 调用 `setManualGoalDown()` 选择球门 |
| **RT（按住）** | 发射（需先武装 `fireArmed`）+ 调用 `setManualGoalDown()` 选择球门 |
| **LB（长按 ≥300ms）** | 底盘锁定瞄准 **HIVE 左侧**，阈值 `singleOpHiveHoldMs` |
| **RB（长按 ≥300ms）** | 底盘锁定瞄准 **HIVE 右侧**，阈值 `singleOpHiveHoldMs` |

**HIVE 瞄准点**（`TeleOpMainBase.getHiveAimPose(leftSide)`）：取 HiveRect 的左右端点 —— x = ∓24，y = 红方 −13 / 蓝方 +13（红方 HiveRect 在 y∈[−25,−1]，蓝方中心对称为 y∈[1,25]）。仅解算车头朝向，左摇杆平移仍然有效。

**底盘控制优先级**（单人模式，从高到低）：

1. **A 按住** → 底盘静止（复位采样中）
2. **LB / RB 长按锁定态** → 车头锁定瞄准 HIVE 对应侧
3. **LT / RT 单独按住** → 车头同步瞄准球门（`aimGoal(true/false)`）
4. **常规驾驶** → `chassis.update(left_stick_x, left_stick_y, right_stick_x)`

**送球联动优先级**（单人模式，从高到低）：

1. 发射中（`turretBig.isFiring() || turretSmall.isFiring()`，或手动路径 `fireKey`）→ `sweeper.setGiveBall()`
2. **B 长按吐球** → `sweeper.setOutput()`
3. **LT 按住吸球**（且 RT 未发射）→ `sweeper.setEat()`
4. 以上都没有 → `sweeper.setStop()`

**扳机武装**：与双人模式同构 —— RT 必须松开过一次（`gamepad1.right_trigger <= 0.5`）才允许发射，避免切模式瞬间残留按压直接开扳机。

> 单人模式当前**不提供** auto / manual 瞄准切换键（Y 已改作预载），默认锁定自动瞄准；也**不提供**强制释放键（`forceRelease = false`）。如需补键可考虑长按其他空闲键。

### 10.4 双人模式操作要点

1. **待机/行进**：AUTO 模式、松开 A、**预载开**（Y）。炮台会预充转速、自动跟球门。
2. **发射**：确认 `Fire ready big/small` 为真（或至少平转到位），**按住 A**；离开发射位立刻松开。
3. **强制释放**只在"机构显示未就绪但确认可以打"的应急场景用，它**无视平转是否到位**，容易打偏。
4. **手动微调**：X 切到 `GOAL` 模式，用左摇杆 X 打相对球门的小偏差，松杆即锁定；`RELATIVE` 适合固定车体相对朝向。
5. **断定位**：A 重置位姿（车身必须放在约定位置）。定位失效时自动瞄准自动进入安全分支（炮口抬起、飞轮停转、不发射）。

---

## 11. 遥测字段速查

`turret.setTelemetry()` 输出（需调用方自行 `telemetry.update()`；调用方分别调用 `turretBig.setTelemetry()` 与 `turretSmall.setTelemetry()`）：

| 字段 | 含义 |
| --- | --- |
| `Yaw target / current / error (deg)` | 平转目标 / 编码器实测 / 误差（`YawController` 输出，两实例键名相同） |
| `Yaw on target` | 到位判据（连续 `onTargetFrames` 帧在容差内） |
| `Yaw servo pos` | 本帧写入舵机的位置 [0,1] |
| `Yaw encoder (deg)` | 编码器原始角度（deg） |
| `Aim mode` | 操作手选择的瞄准模式（`TeleOpMainBase.AimMode`：BIG/SMALL/BOTH，只决定允许发射侧）；TeleOp 遥测中前缀为 `Auto aim mode` |
| `<Big/Small> AutoYaw target (deg)` | 该炮台平分线自动平转目标 |
| `<Big/Small> AutoYaw feasible` | 目标是否在 ±`yawRange` 内且解算有效 |
| `<Big/Small> AutoYaw on target` | 平转是否到位 |
| `<Big/Small> Auto preload` | 预载开关 |
| `<Big/Small> Auto in no-shoot area` | 是否位于不可发射区 |
| `<Big/Small> Auto fired` | 本帧是否**实际**释放扳机（`isFiring()`） |
| `<Big/Small> Auto range / pitch / speed` | 解算射程、仰角、转速（**本帧解算值**，未经死区锁存） |
| `<Big/Small> Manual yaw mode` / `Manual angle` / `Manual yaw target` | 手动模式、被维持量、本帧下发目标 |
| `<设备名> ...` | 各发射器的飞轮目标/实测/误差、`Fire ready`、电流、母线电压 |

> **`<设备名> speed target` 是"死区锁存后"的目标值，不是本帧解算值**：`Shooter.update` 只在变化超过 `speedDeadband` 时才刷新它。因此 `Auto speed`（解算）与 `<设备名> speed target`（实际下发）最多可永久相差一个死区（约 20 tick/s）。排查"目标转速与射程对不上"时以 `Auto speed` 为准。
>
> `Manual …` 行只在手动模式下出现；`Auto …` 段只在自动模式下出现（两者由同一个 `aimSource` 枚举 `NONE / AUTO / MANUAL` 互斥控制）。
> `YawController.setTelemetry()` / `Shooter.setTelemetry()` 仍使用通用键名（两实例依次调用时后者覆盖前者）；
> 需要区分两侧时以 `Auto fired` 等带 `Big `/`Small ` 前缀的炮台级键或分屏查看 Dashboard 为准（待优化项）。

---

## 12. 常见故障排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| 按住 A 但扳机不动 | `isReady()` 恒假：`targetSpeed == 0`（模型未标定或 `speedMax` 为 0）；飞轮 `isSettled()` 不成立；`pitchSettleTime` 被逐帧重置 | 先看遥测 `Auto ... speed`；检查 6 个模型是否都已标定；调 `speedDeadband` / 飞轮参数 |
| 扳机一开一合、球被卡住 | `fireHoldTime` 小于舵机行程；俯仰目标量化步长太小导致逐帧跳变 | 加大 `fireHoldTime`（≥ 舵机动作时间）、`pitchQuantStep` |
| 炮台朝反方向转 / 越转越偏 | `servoRadPerPos` 或 `bigEncoderDir` / `smallEncoderDir` 符号错 | 在 `TurretPanCalibration` 中核对方向后改符号 |
| 目标角正确但机械停歪 | 舵机零位 / 编码器零位 / 传动比标定错（`servoZeroPos`、`servoRadPerPos`、`encoderZeroRad`、`encoderRadPerYaw`） | 重做第 1 步 |
| 舵机顶到机械限位 / 角度超出 [0,1] | `servoMinPos` / `servoMaxPos` 未按机械行程设置 | 收紧限位区间，核对遥测 `Yaw servo pos` |
| 炮台"偏着"却判到位并自动发射 | `onTargetToleranceRad` 过大，或编码器换算方向/传动比错导致实测角失真 | 看 `Yaw current/error (deg)`；容差不要超过 0.03 rad |
| 近/远距离总是差一点 | `RelPosBig/Small` 未标定；M1/M2/M4/M5 系数或 M3/M6 标定点未回归 | 做第 4、5 步 |
| 电池电压低时飞轮不到位 | 电压归一化限幅 `vScaleMin` 太严或 `kff` 偏小 | 查 `telemetryDetailed` 的 duty 分解，必要时放宽 `vScaleMin` |
| 自动/手动切换瞬间炮台猛转 | 手动状态未重新初始化（代码已处理：`manualInitialized = false`） | 若仍出现，检查是否绕过 `Turret` 直接调 `YawController` |
| ABS 模式转动车体后炮台不保持场地朝向 / 转回车体后指向偏了 | `clampManualAngle` 曾把被维持量回写为**钳制后**的输出，越限一次就永久改写锁定方向（已改为只回写 2π 折算） | 若仍复现：先看 `Manual angle (deg)` 在车体转动时是否**恒定**——不恒定则是 `encoderRadPerYaw`/`servoRadPerPos` 符号或量值、`pose.heading` 有问题 |
| 自动瞄准下舵机持续嗡嗡响 / 来回蹭 | `targetDeadbandRad` 过小，位姿逐帧噪声让舵机目标微抖 | 适当加大 `targetDeadbandRad`（注意远小于 `onTargetToleranceRad`） |
| 车一动、或一原地旋转，按住 A 就不打 | `speedDeadband` 与 `isSettled()` 耦合：射程逐帧变化 → 目标转速不断刷新 → 稳态计数永远清零（§4.3） | 属当前实现的行为边界，只能**停车发射**；不要靠加大 `speedDeadband` 硬顶（会牺牲出球一致性） |
| 目标贴近底盘正后方时永远 `ready = false` | 旧版折返抑制窗口 0.1 rad > 到位容差 0.02 rad 的发火死区（已随单电机方案删除） | 双舵机方案下不再存在；若仍出现检查 `YawController.yawRange` 钳制与 `autoYawFeasible` |
| 两炮台指向偏差方向不同/相反 | 某一侧 `encoderDir` 或 `servoRadPerPos` 符号填反 | 分别用 `TurretPanCalibration` 核对两侧 |
| 电池电压正常、机构也在转，但永不自动发射 | 任一连续模型未标定（`pitchCot/speedModel/pitchInterp`）→ 解算速度 0 → `targetSpeed == 0` → `isReady()` 恒假 | 按 §9 填齐 6 个模型，或先用强制释放验证机构 |

---

## 13. 已知问题与待统一项（截至本次文档同步）

本节记录**代码事实**与**跨文件不一致**，供后续修改时对照。本文其余各节一律按"现在的代码"描述，不按"应该是什么"描述。

| # | 现象 | 位置 | 影响 |
| --- | --- | --- | --- |
| 1 | 球门选择曾有两套相反规则：`RobotPosition` 的 `MIDDLE` 取上次抬升侧的**相反侧**，`AutoAimAction` 的 `MIDDLE` **保持上次锁定侧** | `RobotPosition.java`、`AutoAimAction.java:153-168` | **已修**：`RobotPosition` 统一为"抬升侧=同侧，`MIDDLE`/无读数保持上次选择（含 GP2.LT/RT 手动输入），本帧非 MIDDLE 观测优先"。`AutoAimAction` 仍是独立实现（自动阶段尚未接入 `Turret`，故当前不冲突）；待办：`AutoAimAction` 改为直接读 `RobotPosition.getGoalPose()` |
| 2 | `AutoAimAction` 的超时与成功都 `return false`，只有遥测 `AutoAim=Timeout` 能区分 | `AutoAimAction.java:135-137,171-180` | 用 `SequentialAction` / `ActionRunner` 无法做"对齐成功才允许发射"的门控 |
| 3 | 平转 SVA 前馈取 setpoint 差分 | `PIDSVAController.java:116-134` | **已随双舵机改造废止**：`YawController` 改为舵机位置直写 + 绝对编码器到位判定，不再使用 PIDSVA；`targetDeadbandRad` 仍保留用于抑制舵机逐帧微抖 |
| 4 | `autoYawFeasible` 分支需 `|平分角| > yawRange` 才触发；默认 `yawRange = π/2` 后可正常触发（目标超 ±90° 即判不可行） | `Turret.java` | 默认行程 ±90° 下该安全通路仍生效（超限判不可行、保持上一目标、不发射）；目标由 `AimGeometry.bisectorToGoalYaw` 计算 |
| 5 | 自动模式每帧对扳机写两次（先 `update(..., false)`，后 `setTrigger(true)`） | `Shooter.updateMechanisms` + `Turret.update` 末尾统一写一次 | **已修**：机构更新与扳机分离，每帧只写一次；末次生效语义不变 |
| 6 | `Turret.measuredYaw()` 直接读电机编码器，绕过"硬件只在 update 内采样"的约定 | `YawController.getMeasuredYaw()` | **已适配双舵机**：`getMeasuredYaw()` 采样 `AnalogEncoder` 后按 `encoderDir/(encoderRadPerYaw)` 换算，`getEncoderAngle()` 提供原始编码器角度（用于就地零位） |
| 7 | `Vector2D.normalizeAngle` 用 while 循环逐次 ±2π，末尾还有一次 `fromPolar(...).getRadian()` 冗余往返 | `Vector2D.java:178-190` | 当前所有调用点输入有界，暂不触发；若把未限幅的积分量传进来，极小概率长时间空转 |
| 8 | ~~`getMinPitch()` / `getMaxPitch()` 依赖档位表按 `pitchPos` 升序，无校验~~ | `Shooter.java`（`getMinPitch` / `getMaxPitch` / `clampPitch`） | **已修（2026-11）**：取全表最小/最大值，不再依赖顺序；`pitchPos` 统一钳进 `[pitchMin, pitchMax]`（机械行程 0~1），越界填错不再下发到舵机 |
| 9 | TeleOp 球门有三条入口：MT1 非 MIDDLE 观测、GP2.LT/RT 手动设置、GP1.LT/RT 车头独立选门 | `RobotPosition.java`、`TeleOpMainBase.java` | 前两者写入同一个共享球门（MT1 本帧观测优先，否则保持含手动输入）；**双人模式**下 GP1 只在按住扳机时改车头目标、不写回共享球门，故车头/炮口可暂时指向不同门（有意设计）；**单人模式**下 GP1.LT/RT 同时写共享球门并同步车头（见 §10.3） |

### 本次文档同步的改动

- 2026-11 瞄准代码重构（行为不变）：§3.1 公式位置改指 `utility/AimGeometry`；§4.4 解释器由内联字段改为 `TriggerGate`（并补分支顺序表）；§4.5 遥测来源改为 `bigGate/smallGate`；全篇行号锚点按重构后的文件更新；§13 第 5、6 条标记为已修。
- `TurretGuide.md`：§3 补「球门来源」与 `MIDDLE` 规则；§3.4 补档位表排序契约与重叠区非单调；§4.3 补「行驶中无法进入 ready」的行为边界；§7.2 重写 SVA 前馈语义（`maxI` 单位、静止 S 项归零、噪声放大）；§7.3 补折返抑制的「不发火死区」；§8 / §11 补参数与遥测语义；§12 增补 5 条排查项；新增本节。
- `TurretPrompt.md`：`Shooter` 由 PIDSVA 改为 `FlywheelCalculator`，补 `solve` / `setTrigger` / `getMinPitch` / `getMaxPitch` 与完整 `Params` 字段；补 `updateManual` 的语义。
- `AutoAimPrompt.md`：补 `speedDeadband`、`pitchQuantStep` 的必要性、模型未标定的后果、α↔pos 插值表顺序契约。
- `TurretTestPrompt.md`：`TurretManualTest` 的仰角改为 Dashboard 设置（与代码一致），补 右 trigger = intake。

### 2026-12 双舵机双编码器独立平转改造（当前版本）

| 类型 | 变更 | 实现 | 涉及文件 |
| --- | --- | --- | --- |
| 重构 | 平转由「单电机 + PIDSVA」改为「每侧一个舵机位置直写 + 一个绝对模拟编码器反馈」 | `YawController` 重写：`yawBig/yawSmall` + `encoderBig/encoderSmall`，`AnalogEncoder` 采样 + 舵机位置换算 + 连续帧到位判定 | `YawController.java` |
| 重构 | `Turret` 由双发射器单侧共享改为**单侧炮台类**（`Turret.Side.BIG/SMALL`），调用方持有 `turretBig` / `turretSmall` 两个实例 | `Turret(HardwareMap, Telemetry, Side)`；自动 `update(allowFire, preload, forceRelease)`、手动 `updateManual(yawRate, pitch, speed, trigger)`、直驱 `update(yaw, pitch, speed, trigger)` | `Turret.java` 及全部调用方 |
| 功能 | 每个炮台独立瞄准：指向“本炮台位置 → 球门两端点”两条方向角的平分线；端点方向夹角约 180°（单位向量和退化）时取垂直于球门线段、指向场地中心 `(0,0)` 所在半侧的方向 | `AimGeometry.bisectorToGoalYaw` | `AimGeometry.java`、`Turret.java` |
| 移除 | 废弃 `Turret.AimMode` 组合模式、`toeInDeg` 内收差角、`maxShooterYawSpread`、BOTH 双束可行判定、`FireReady`、`isBigFiring/isSmallFiring` | `TeleOpMainBase.AimMode (BIG/SMALL/BOTH)` 仅决定允许发射侧（`allowedBig = mode != SMALL`，`allowedSmall = mode != BIG`） | `Turret.java`、`TeleOpMainBase.java` |
| 变更 | 自动 Actions 构造改为接收 `(…, turretBig, turretSmall, …)`；自动阶段大球仅预载 `update(false, preload, false)`、小球负责发射 `update(allowFire && triggerEnabled, preload, false)` | `AutoAimAction`、`AutoTurretAimShootWithChassisAction`、`LiftedSideAimShootAction`、`AutoCycleAction`、`ContinuousRouteAction`、`GoToShootAreaAction`、`ApproachPreloadAction`、`FlywheelPreload` | 两套 `AutoActions/`、`utility/` |
| 测试 | 新增 `TurretPanCalibration`（舵机位置 + 编码器角度标定）；删除旧电机标定类 `TurretTickTest` / `TurretYawTest` / `TickPerRadCalibration` | 见 §9 第 1 步 | `OpModes/TurretPanCalibration.java` |
| 输入 | `RobotPosition` 位姿与球门仍由每帧 `update()` 提供；本章前半部分关于 `toeInDeg` / 双束判定的描述已失效，以本节为准 | 见 §3.0 / §3.6 / §7 | 本文件 |

> 本改造使上一节「炮台固定内收差角（双球远距离瞄准）」的 `toeInDeg` / 双束判定逻辑废止（`AimGeometry` 中纯函数保留）。

### 2026-12 炮台固定内收差角（双球远距离瞄准，已被双舵机改造取代）

| 类型 | 变更 | 实现 | 涉及文件 |
| --- | --- | --- | --- |
| 功能 | 新增 `Turret.toeInDeg`（deg，>0 内收）：两炮口分别固定 `T ± Δ/2`，`T` 仍为电机下发角 | `halfToeIn()`；BOTH 的 `bigAim/smallAim`；单球的偏移反推 | `Turret.java` |
| 变更 | BOTH 回退判据由 `wrap(yawSmall−yawBig)<0` 改为**实际炮口几何** | `AimGeometry.rayHitYAtX` / `rayIntersectionT` / `dualBeamFeasible`：两射线命中开口且不在进门前相交 | `AimGeometry.java`、`Turret.java` |
| 变更 | 单球模式只保证选中侧炮口对准端点半分线，非发射侧按实际方向求射程预载 | `aimSingle` / `SingleAim` 替换 `solveBisectorAtGoal` | `Turret.java` |
| 遥测 | 新增 `Auto toe-in (deg)` / `Auto big aim (deg)` / `Auto small aim (deg)` | `setTelemetry` AUTO 段 | `Turret.java` |
| 测试 | 新增 `AimGeometryTest`（12 例） | `:TeamCode:testDebugUnitTest` 通过 | `src/test/.../AimGeometryTest.java` |

> `toeInDeg = 0` 时与旧逻辑的两处差异：①两平行射线都命中开口时保持 BOTH（旧版并拢即回退）；
> ②单球模式非发射侧预载方向由“自己的端点半分线”变为“选中侧实际方向”。其余输出一致。

### 2026-12 单人操作模式

| 类型 | 变更 | 实现 | 涉及文件 |
| --- | --- | --- | --- |
| 功能 | 新增**单人模式**：GP1 一人操控底盘 / 吃球 / 炮台 / 发射全部功能 | `TeleOpMainBase` 主循环改为「共用部分 + `if (singleOperatorMode)` 双人分支 / `else` 单人分支」；原双人逻辑一行未改 | `TeleOpMainBase.java` |
| 功能 | **GP1 十字键↓** 边沿切换单人 / 双人 | `singleOperatorMode` 翻转 + `prevSingleOpDpadDown` 边沿 | `TeleOpMainBase.java` |
| 功能 | 单人模式强制 `autoAim = true` | 单人无 auto/manual 切换键，默认手动会让自动瞄准 / AIM 模式 / 预载全失效 | `TeleOpMainBase.java` |
| 功能 | 单人 AIM 模式直接设定：↑=`BOTH` ←=`SMALL` →=`BIG` | `turret.setAimMode(...)`（边沿） | `TeleOpMainBase.java` |
| 功能 | 单人 `Y` 改为翻转预载开关 | `preloadEnabled = !preloadEnabled`（仅 `autoAim=true`） | `TeleOpMainBase.java` |
| 功能 | 单人 `B` 长按 ≥ `singleOpBLongPressMs`(500ms) 吐球 | `singleOpBPressedAt` / `singleOpBLongFiring` 计时 + `sweeper.setOutput()` | `TeleOpMainBase.java` |
| 功能 | 单人 `LB` / `RB` 长按 ≥ `singleOpHiveHoldMs`(300ms) 车头锁定 HIVE 左 / 右 | `getHiveAimPose(leftSide)`：x=∓24、y=红−13/蓝+13；`chassis.update(stickX, stickY, hivePose)` | `TeleOpMainBase.java` |
| 功能 | 单人 `LT` 吸球 + 瞄准球门；`RT` 发射 + 选球门 | LT/RT 双职责：`setManualGoalDown()` + `aimGoal(...)` 车头瞄准 | `TeleOpMainBase.java` |
| 功能 | 单人 `Start` 重置球道计数 | `gamepad1.startWasPressed()` → `RobotPosition.resetBallCount()`（双人模式此职责在 B） | `TeleOpMainBase.java` |
| 新增 | 底盘控制 4 级优先级：A 暂停 → LB/RB HIVE 锁定 → LT/RT 球门瞄准 → 常规驾驶 | 单人分支依次判断 | `TeleOpMainBase.java` |
| 新增 | 送球联动 4 级优先级：发射送球 → B 吐球 → LT 吸球 → 停 | 单人分支依次判断 | `TeleOpMainBase.java` |
| 修复 | `Float` 扳机不能直接 `!` 取反（编译错误） | 统一改 `<= 0.5` / `> 0.5` 显式比较 | `TeleOpMainBase.java` |
| 修复 | 共用位置重复声明 `Turret.FireReady ready` / `boolean assistHeld` | 提到分支外声明一次，两分支赋值 | `TeleOpMainBase.java` |
| 文档 | §10 拆为 10.1~10.4，新增 §10.3 单人模式完整按键表；§3 / §13#9 补单人语义 | 本文件 | `TurretGuide.md` |
| 文档 | `setManualGoalDown` 说明补单人模式入口 | 本文件 | `RobotPosition.md` |

> 单人模式当前**未提供**：auto/manual 瞄准切换键（Y 已改作预载）、强制释放键（`forceRelease = false`）。如需补键可考虑长按其他空闲键。

### 2026-11 缺陷修复（P0/P1）

| 级别 | 问题 | 修复 | 涉及文件 |
| --- | --- | --- | --- |
| P0 | 触发保持窗口只比时间、不校验指向，球门切换或底盘转动时可带着约 18° 偏角连续出球 | 保持分支追加 `yawHoldOk = autoYawFeasible && yawReady` | `Turret.java`（`update(boolean,boolean,boolean,boolean)`） |
| P0 | 车头按固定 Up/Down 门转向、炮台按 HIVE 动态门瞄准，两者可指向相反球门 | 车头改为 **GP1.LT/RT 直接选门**（颜色映射与 GP2 一致），只影响车头、不写回共享球门；`chassisAimGoal(boolean)` 直接返回 `aimGoal(leftTrigger)`（曾短暂改为优先取 `RobotPosition.getGoalPose()`，现按操作需求回退） | `TeleOpMainBase.java` |
| P1 | `RobotPosition` 的 `MIDDLE` 取"上次抬升侧的相反侧"，与另两个分支的"抬升侧=同侧"约定相反，一帧 MIDDLE 就翻转球门 | `MIDDLE` 改为保持上次选择（滞回），从未观测到抬升侧时默认 AudienceUp | `RobotPosition.java` |
| P1 | 两发射器方位接近 180° 时劣角平分线退化（`atan2(0,0)=0`），却仍判可行并自动发射 | 新增 `maxShooterYawSpread`（默认 90°）：超限直接判 `autoYawFeasible = false`，目标保持不变，走平转超限的安全通路；遥测新增 `AutoYaw spread (deg)` | `Turret.java` |
| P1 | 手动 `GOAL` 模式用同一平分公式但缺退化判定，退化时会把球门方位当成车头方向并照常跟随 | 退化判定抽为共用 `bisectorYaw`（超限返回 NaN）；`GOAL` 保持上一帧有效方位，从未有效则**锁存**当前平转目标为基准（不得每帧回读 `getTargetYaw()`，否则 `bearing ← 上帧输出` 正反馈会让摇杆回中后目标持续漂移撞限位） | `Turret.java`（`goalBodyYaw` / `clampManualAngle`） |
| P1 | 退出自动瞄准时只清 `*FireHoldUntil`，未清 `autoBigFired/autoSmallFired`，`isBigFiring()/isSmallFiring()` 可永久残留 true（且 `autoAimActive=false` 时遥测不显示 Auto fired 行，属静默残留） | 新增 `clearAutoFireState()`，`update(double,...)` 与 `updateManual(...)` 开头统一清四个自动发射状态 | `Turret.java` |
| P1 | 档位滞回把**转速模型**一并锁住：射程越出该档标定区间（≤ `pitchSwitchMargin`）后仍按旧档公式**线性外推**，转速偏大/偏小、甚至顶到 `speedMax`，使 `isSettled()` 永不成立（档位边界附近发不出去） | `solve()` 查转速模型前把射程钳回该档 `[minRange, maxRange]`（新增 `clampToModelInterval`）：区间外取边界值、不外推；俯仰仍按滞回保持 | `Shooter.java` |
| P1 | 预载在 `sol.speed > preSpeedMax` 时把仰角改成 `getMaxPitch()`，与发射档位不一致 → 按 A 瞬间俯仰目标跳变、`pitchCommandTime` 重置，**每次发射多等 `pitchSettleTime`(0.25 s)**；松开 A 又摆回最高档，A 键抖动时反复触发 | 预载只钳制**转速** `min(sol.speed, preSpeedMax)`，仰角一律用解算档位；最高/最低档仅保留给"预载关闭 / 禁射区"两个安全姿态 | `Turret.java`（`preloadFor`） |
| P2 | 自动瞄准的 yaw 目标每帧由位姿重算，定位噪声经 PIDSVA 的 setpoint 差分前馈（`kV·ṙ`、`kS·sgn(ṙ)`）放大成逐帧 ±0.05~0.16 占空比抖动 → 炮台静止瞄准时嗡嗡抖、`onTarget` 反复进出 | 新增 `YawController.targetDeadbandTicks`（默认 2 tick）：目标变化不足死区时不重下 setpoint，静止时 `ṙ ≡ 0`、SVA 三项归零；`stop()` 作废已下发值。转速侧早有同构的 `speedDeadband` | `YawController.java` |

### 2026-11 球门选择变更（手动设置 + 车头独立选门）

| 类型 | 变更 | 实现 | 涉及文件 |
| --- | --- | --- | --- |
| 功能 | 手动阶段允许操作手用 GP2.LT/RT 指定炮台球门 | `RobotPosition.setManualGoalDown(boolean)` 写入 `goalDown` / `lastLiftedSide` / `cachedGoalPose`；`update()` 改为只在**本帧** MT1 非 MIDDLE 观测时覆盖，`MIDDLE` / 无读数保持上一帧（含手动输入）。TeleOp 在 `update()` 前处理扳机：红方 LT=Down / RT=Up，蓝方相反 | `RobotPosition.java`、`TeleOpMainBase.java` |
| 变更 | GP1.LT/RT 改为直接选择车头球门 | `chassisAimGoal()` 直接返回 `aimGoal(leftTrigger)`，不调用 `setManualGoalDown`、不写回共享球门；只影响按住扳机期间的车头朝向。颜色映射与 GP2 一致；遥测 `Aim goal (shared)` / `Aim goal side` 仍表示炮台共享球门 | `TeleOpMainBase.java`、`TeleOpRed.java`、`TeleOpBlue.java` |

> 未处理（本次范围外）：`AutoAimAction` 的首帧微分冲击与"成功/超时都返回 false"（自动阶段）；§12 表中 P2 类问题（超量程外推仍可自动发射等）。
