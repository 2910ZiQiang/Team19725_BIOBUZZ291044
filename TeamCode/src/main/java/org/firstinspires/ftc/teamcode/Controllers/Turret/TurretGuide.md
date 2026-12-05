# 炮台（Turret）瞄准与发射指南

本文说明 `Controllers/Turret` 下炮台的**自动瞄准**、**手动瞄准**、**发射门控**的计算逻辑，以及**自动标定流程**与**比赛操作方法**。所有结论均来自当前代码实现，若代码改动请同步更新本文。

---

## 1. 结构与职责划分

| 部件 | 文件 | 职责 |
| --- | --- | --- |
| `Turret` | [Turret.java](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java) | 汇总上层目标，分发给平转与两个发射器，决定扳机释放；把磁标定用的实际 y 写入 `RobotPosition` |
| `YawController` | [YawController.java](file:///c:/Users/ZQ/Documents/GitHub/Team19725_BIOBUZZ291044/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/YawController.java) | 平转**解算 + 闭环**：目标钳制 / 折返抑制、磁标定解初始角 x0、PIDSVA 位置环与到位判据 |
| `YawControl` | [YawControl.java](file:///c:/Users/ZQ/Documents/GitHub/Team19725_BIOBUZZ291044/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/YawControl.java) | 平转**执行层**：`yawMotor` 配置、每帧采样编码器、`y − x0` ↔ tick 换算、功率下发 |
| `MagnetSensor` / `MagnetSensorHardware` | `Processors/Sensors/` | 磁传感器程序层（去抖 + “是否在预设 y 上”判定）/ 硬件层（数字口电平与极性） |
| `Shooter` | [Shooter.java](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Shooter.java) | 单发射器：飞轮速度环、俯仰舵机、扳机舵机；以及自动瞄准反解 |
| `FlywheelParams` / `FlywheelCalculator` | `utility/Shooter/` | 飞轮速度环参数与计算、稳态判据 |
| `RobotPosition` | `Processors/RobotPosition/` | 提供车辆位姿 `Pose2d` 与当前球门 `getGoalPose()` |

机械结构：**一个大球发射器 + 一个小球发射器**，两者朝向始终平行，共用同一个平转电机（共享 yaw）。每个发射器各有一个飞轮、一个俯仰舵机、一个扳机舵机。

器件名（HardwareMap 配置必须一致）：

- 平转：`yawMotor`
- 磁传感器（可选）：`magnet`（Digital Device；配置里没有时自动降级为不标定，见 §7.5）
- 大球：`shooterBig` / `pitchBig` / `triggerBig`
- 小球：`shooterSmall` / `pitchSmall` / `triggerSmall`

三个 `Turret.update` / `Turret.updateManual` 的重载语义：

| 方法 | 用途 |
| --- | --- |
| `update(yaw, pitchBig, pitchSmall, speedBig, speedSmall, trigBig, trigSmall)` | 完全开放环目标（最底层，测试用） |
| `update(allowFire, preload, forceReleaseBig, forceReleaseSmall)` | **自动瞄准**，位姿/球门由 `RobotPosition` 提供 |
| `updateManual(yawRate, pitchBig, pitchSmall, speedBig, speedSmall, trigBig, trigSmall)` | **手动瞄准**，摇杆给角速度、俯仰与转速由操作手给 |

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

入口：[Turret.update(allowFire, preload, forceReleaseBig, forceReleaseSmall)](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L206-L305)，每帧调用一次。

> **球门来源**：`Turret` 自己不选门，每帧读 `RobotPosition.getGoalPose()`。该缓存由 `RobotPosition.update()` 按以下优先级刷新：
>
> 1. **本帧 MT1 非 MIDDLE 观测**（`AUDIENCE_UP` / `AUDIENCE_DOWN`）优先级最高，直接决定球门；
> 2. 否则保持上一帧选择（最近一次非 MIDDLE 读数，或 TeleOp 中操作手通过 GP2.LT/RT 的手动设置）；
> 3. 从未观测到抬升侧、操作手也未设置时默认 Up。
>
> - `AUDIENCE_UP` → 本颜色的 `*AudienceUp`；`AUDIENCE_DOWN` → `*AudienceDown`（抬升侧 = 打同侧）。
> - 操作手手动入口：`RobotPosition.setManualGoalDown(boolean)`（TeleOp 按键映射见 §10）。
>
> ⚠️ 自动阶段底盘用的 `AutoAimAction` 仍是**独立实现**：它也按「抬升侧 = 同侧、`MIDDLE` 保持上次锁定」选择球门，当前与 `RobotPosition` 结论一致；但它直接读融合位姿 / `getHiveState()`，尚未改为读 `RobotPosition.getGoalPose()`，也不响应操作手手动设置。详见第 13 节。
>
> ⚠️ TeleOp 中 GP1.LT/RT 的车头瞄准**不读** `RobotPosition.getGoalPose()`：它按扳机与颜色直接选择车头球门（见 §10），只影响车头朝向，不改写炮台/共享球门。因此按住 GP1 扳机时车头与炮口可能暂时指向不同球门，这是有意保留的操作便利。

### 3.0 瞄准模式（大球 / 小球 / 共同，默认共同）

`Turret.AimMode` 决定平转对准哪条方向、哪一侧允许发射；操作手在**自动瞄准**下用 **GP2.LB** 循环
`BOTH → BIG → SMALL → BOTH`，每局重置为 `BOTH`（见 [Turret.cycleAimMode](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java)）。

| 模式 | 平转目标 | 射程 | 可发射 | 另一侧 |
| --- | --- | --- | --- | --- |
| `BIG` | 大球 → 球门点 | 大球到球门点的直线距离 | 大球（`TriggerGate` 正常） | 小球：预载（解算仰角 + `min(速度, preSpeedMax)`），扳机恒关（含 GP2.RB） |
| `SMALL` | 小球 → 球门点 | 小球到球门点的直线距离 | 小球 | 大球：同上 |
| `BOTH` | 两炮台分别对准球门两端点，取劣角平分线 | 沿炮台实际指向到球门前沿的距离（见 §3.3） | 两侧 | — |

**球门端点与左右分配**：球门前沿中点 = `RobotPosition.getGoalPose()`，球门宽 20 in（`HypParams.GoalHalfWidthIn = 10 in`），
端点 `E± = (goal.x, goal.y ± 10)`。以炮台旋转中心近似点 `C = shooterGroundPos(pose, (RelPosBig+RelPosSmall)/2)`
为观察点求两端点的车体 yaw，**yaw 较大者为"左"** → 交给车体左侧的小球炮台，另一端交给大球炮台。
这样两连线不交叉；`yawBig` / `yawSmall` 再分别由各自炮台位置重算到所分配的端点。

**共同模式自动回退**（逐帧，不改变操作手选择）：

```java
if (wrap(yawSmall - yawBig) < 0) {   // 两连线向内并拢，无法保证两炮台都中
    effectiveAimMode = SMALL;        // 仅本帧；几何恢复后自动回到 BOTH
    ...                              // 完全按 SMALL 语义：小球可发射，大球只预载
}
```

遥测 `Auto aim mode` = 操作手选择，`Auto aim mode effective` = 本帧实际执行模式。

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

**BIG / SMALL** 模式：球门点距离

$$
d = \lVert p_g - p_s \rVert = \sqrt{(x_g-x_s)^2 + (y_g-y_s)^2}
$$

**BOTH** 模式：沿炮台实际指向（场地朝向 `φ = θ + yawTarget`）与球门前沿直线 `x = x_g` 求交的距离
（[AimGeometry.rangeAlongRayToX](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/AimGeometry.java)）：

$$
d = \frac{x_g - x_s}{\cos\phi},\qquad \cos\phi \ne 0,\ d > 0
$$

例：炮台方向与球门前沿（y 轴）夹角 30°、垂直距离 20 in，则 `d = 20 / cos 60° = 40 in`。
射线背向球门面或几乎平行（`|cos φ| ≤ 1e-6`、`d ≤ 0`）时视为**平转不可行**：保持上一帧目标与解算、
不自动发射，**不**退化为点距离。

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

- `getMinPitch()` / `getMaxPitch()` 取 M3/M6 标定表位置的最小/最大值（表为空/非法时回退 `pitchMin` / `pitchMax`），用于预载安全姿态。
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

### 3.6 共享平转角：两发射器的劣角平分线（仅 BOTH 模式）

两个发射器安装位置不同（`RelPosBig ≠ RelPosSmall`），但只有一个平转电机。`BOTH` 模式下分别对准球门两端点，
取**劣角平分线**（[Turret.java](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L293-L355)）：

```math
yaw_{auto} = \operatorname{atan2}\!\big(\sin yaw_B + \sin yaw_S,\ \cos yaw_B + \cos yaw_S\big)
```

用"单位向量求和再取角"而不是 `(yaw_B + yaw_S)/2`，可以正确处理跨 `±π` 的绕回（例如 `+179°` 与 `−179°`，算术平均会得到 0°，向量平均得到 180°）。

平分后：

```java
autoYawSpread   = |wrap(yaw_B − yaw_S)|;
if (autoYawSpread > maxShooterYawSpread) {        // 默认 π/2
    autoYawTarget = yawController.getTargetYaw(); // 退化：保持上一帧目标
    autoYawFeasible = false;
} else {
    autoYawTarget = atan2(Σsin, Σcos);
    autoYawFeasible = |autoYawTarget| <= YawController.yawRange;
}
```

**退化保护（`maxShooterYawSpread`，默认 90°）**：单位向量求和在两方位相差接近 180° 时和向量趋近于零，`atan2(0,0)` 返回 0——平分线失去意义，炮口会被推到车头方向却照常判到位。夹角超过该值时直接判 `autoYawFeasible = false`，并在**不更新目标**（免得突跳）的情况下走与"平转超限"相同的安全通路。

`autoYawFeasible = false` 表示目标物理上**不可达或不可解**，此时**不自动扣扳机**，并保持上一帧的速度与仰角（见第 4 节）。

> 正后方附近 `+π−ε` 与 `−π+ε` 逐帧翻转引起的"整圈反转"由 `YawController.yawSeamHysteresis`（默认 0.1 rad ≈ 5.7°）吸收，详见第 6 节。

### 3.7 算例

设车位于 `p = (0, 0)`、`θ = 0`，球门在 `p_g = (0, 60)`（正左方 60 in），`RelPosBig = (0, 3)`、`RelPosSmall = (0, -3)`：

- 大球：`p_s = (0, 3)`，`β = atan2(57, 0) = 90°`，`yaw_B = 90°`，`d = 57 in`
- 小球：`p_s = (0, −3)`，`β = atan2(63, 0) = 90°`，`yaw_S = 90°`，`d = 63 in`
- 平分：`atan2(sin90°+sin90°, cos90°+cos90°) = 90°`，`feasible = true`
- 若 `d = 57`：`cot α = cotSlope×57 + cotIntercept` 得 α，再由 M3/M6 插值出 `pitch`；`speed = round(sqrt(speedSlope×57² + speedIntercept))`（射程先钳到 `[minRange, maxRange]`）

---

## 4. 自动发射门控（扳机逻辑）

### 4.1 无有效定位的安全分支

若 `RobotPosition` 不存在，或 `pose` / `goal` 的 `x` / `y` / `heading` 有任何非有限值（NaN/Inf），走安全分支：

- 平转保持上一帧目标（不再重新瞄准）；
- 两个发射器 `speed = 0`、`pitch = getMaxPitch()`、扳机**关闭**；
- `autoYawFeasible = false`，返回 `FireReady(false, false)`。

### 4.2 本帧目标分配（每个发射器独立）

优先级（[Turret.resolveTarget](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L589-L601)）：

| 条件 | 速度 / 仰角 |
| --- | --- |
| `forceReleaseX == true` | 解算值 `sol.speed` / `sol.pitch`（扳机强制释放，无视就绪与不可达） |
| 否则 `!autoYawFeasible` | **保持上一帧**速度与仰角（不重新装填，等炮台转回来） |
| 否则 `allowFire == true` | 解算值 |
| 否则（不允许发射） | **预载规则** `preloadFor(...)`（见第 5 节） |

### 4.3 就绪与发射

先以 `release = false` 下发，拿到本帧机构就绪，再决定扳机：

```java
boolean bigCanFire   = autoYawFeasible && yawReady && bigReady;
boolean smallCanFire = autoYawFeasible && yawReady && smallReady;
```

即"可发射"必须同时满足：**指向可达** + **平转到位** + **飞轮与俯仰到位**。其中：

- `yawReady`：`YawController` 的到位判据（位置误差、折返残差、角速度、连续帧数，见第 6 节）；
- `bigReady` / `smallReady`：`Shooter.update(...)` 的返回值 = `isReady()`，即
  `targetSpeed > 0 && calculator.isSettled() && (now − pitchCommandTime) ≥ pitchSettleTime`。
  俯仰舵机无位置反馈，只能用"目标变更后经过 `pitchSettleTime`（0.25 s）"近似到位；飞轮用误差带稳态判据（连续 10 帧）。

**⚠️ 由此推出的行为边界**：`isReady()` 依赖 `FlywheelCalculator.isSettled()`（连续 10 帧在误差带内），而目标转速只在解算值变化超过 `speedDeadband = 20 tick/s`（对应射程约 0.6 in）时才刷新。**底盘一移动，射程逐帧变化就会不断刷新目标转速、清空稳态计数，可发射状态永远不成立**——当前实现只支持"停车发射"：行驶中（run-and-gun）在数学上不可能进入可发射状态，扳机只能靠 `fireHoldTime` 的保持窗口断续续上。这是 `speedDeadband` 与 `isSettled` 的耦合结果，不是标定问题；底盘原地旋转同理（`θ` 一变，`yaw` 目标就变）。

### 4.4 最短释放保持 `fireHoldTime`

```java
boolean yawHoldOk = autoYawFeasible && yawReady;      // 指向必须仍然有效
bigGate.update(forceReleaseBig, allowFire, autoYawFeasible, bigCanFire,
        yawHoldOk, nowSec, fireHoldTime);
smallGate.update(forceReleaseSmall, allowFire, autoYawFeasible, smallCanFire,
        yawHoldOk, nowSec, fireHoldTime);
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

`FireReady(big, small)` 只表示**是否具备发射条件**（`bigCanFire` / `smallCanFire`），与 `allowFire` 和强制释放无关；**本帧是否真的扣了扳机**看遥测 `Auto big fired` / `Auto small fired`（对应 `bigGate.isFired()` / `smallGate.isFired()`）。上层若要用"已发射"做状态机，请读遥测或自行判断，不要拿返回值代替。

---

## 5. 预载（Preload）规则

`allowFire == false` 时按 [preloadFor](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L604-L616) 决定速度与仰角，四条规则按顺序判断：

| 条件 | 速度 | 仰角 |
| --- | --- | --- |
| `preload == false`（预载关闭） | 0 | `getMaxPitch()`（最高位） |
| 车辆位于不可发射区（`HypParams.NoShootArea != null && Contains(x, y)`） | 0 | `getMinPitch()`（最低位） |
| **其余情况** | `min(sol.speed, preSpeedMax)` | **解算位置 `sol.pitch`**（不随限速改变） |

设计意图：

- **预载关闭**：飞轮完全停转、炮口抬起（最高位），最安全、最省电，适合赛前/待机。
- **不可发射区**：不允许发射但也不想让球在管内滚动——停转 + 炮口压低（最低位），避免球自行滑出。
- **常规预载**：俯仰姿态与发射时**完全一致**，只把转速钳到 `preSpeedMax` 预充，触发瞬间只需补转速。
- **为什么"超速"不再抬到最高档**：`sol.speed > preSpeedMax` 只说明"转速要限"，不该改俯仰。旧实现此时把仰角改成 `getMaxPitch()`，于是按 A 的瞬间俯仰目标跳变 → `pitchCommandTime` 重置 → 必须再等 `pitchSettleTime`（0.25 s）才可能发射；松开 A 又摆回最高档，下一次再等一遍，A 键抖动时反复触发。现在最高/最低档只保留给上面两个安全姿态。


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

`bearing = goalBodyYaw(pose, goal)`，即两个发射器指向球门的**劣角平分线**（与自动瞄准同一公式，但 [独立实现](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java#L548-L560)，不调用 `solve`，以免改写其自动瞄准的解算状态）。两者共用退化判据 `bisectorYaw`：两发射器方位夹角超过 `maxShooterYawSpread`（默认 90°）时和向量退化，此时**保持上一帧有效方位**；从未有效（进入 GOAL 首帧即退化）则把当前平转目标**锁存**为基准，此后不再回读 `getTargetYaw()`。不能每帧回读：它正是本函数返回值经 `clampManualAngle` 钳制后的结果，会形成 `bearing ← 上一帧输出` 正反馈——GOAL 模式每帧把 `manualAngle` 回写为 `out − bearing` 使偏移量被锁定不再吸收，摇杆回中后目标仍按该偏移量逐帧自增并撞向 ±`yawRange`。锁存后 `bearing` 为常量，退化为 `T = C + m`，只有摇杆能改变目标。这样不会把球门方位错当成车头方向（`atan2(0,0)=0`）。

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

## 7. 平转位置闭环 `YawController`

### 7.1 目标换算与初始角 x0

编码器是相对量：设编码器读数为 `x`（tick 换算出的角度），**实际**平转角 `y` 满足

```math
y = x + x_0
```

`x0` 是上电时未知的初始角；`yawZeroTicks` 是同一偏置的 tick 表示（"平转角为 0 时的编码器读数"）：

```math
x_0 = -\frac{\text{yawZeroTicks}}{\text{tickPerRad}},\qquad
\text{targetTicks} = (y_{target} - x_0)\cdot \text{tickPerRad}
```

- `tickPerRad`：tick → yaw 的映射（**含符号**），单位 tick/rad；必须实机标定（§9 第 1 步）。
- `yawZeroTicks`：**不再必须手动回正**——有磁传感器时由 §7.5 的磁标定在运行中自动更新；配置里的初值只用于"尚未完成磁标定"的阶段。配置里没有 `magnet` 数字口时才回到手动回正流程。

`motorReversed` 是**方向开关**，同时翻转功率与编码器，保证"正功率 → tick 增加"（位置环稳定的前提）。它**不能**用 `tickPerRad` 的符号代替：闭环特征值为 `−gK`（`g = d(tick)/d(power)`），与 `tickPerRad` 符号无关。该参数只在构造时下发，Dashboard 改后需重新 Init opmode。

**目标死区 `targetDeadbandTicks`**（默认 2 tick）：新目标与此前**已下发**目标的差小于该值时不重下 setpoint（`stop()` 会作废已下发值，重启后按当帧请求重新建立基准）。原因见 §7.2 第 3 点——自动瞄准的 yaw 目标每帧由位姿重算，setpoint 抖动会被 SVA 的差分前馈放大；死区把"没在动的目标"变成**严格常量**，于是 `ṙ ≡ 0`、`sgn(0) = 0`、`kV·ṙ ≡ 0`，这部分抖动从源头消失。取值必须远小于 `onTargetTolerance`（20 tick）：2 tick 在 `tickPerRad=1000` 时 ≈ 0.002 rad ≈ 0.11°。设 0 可关闭死区（退回旧行为）。

### 7.2 控制律

PIDSVA 位置环（[PIDSVAController](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/PID/PIDSVAController.java)），每帧刷新参数后 `resetSlot` 再 `calculate(targetTicks, currentTicks, dt, false)`：

```math
u = k_P e + k_I \!\int e + k_D \dot e + k_S \operatorname{sgn}(\dot r) + k_V \dot r + k_A \ddot r,\qquad e = \text{target} - \text{current}
```

默认参数：`kP = 0.005`、`kI = 0`、`kD = 0`、`kS = 0.05`、`kV = 0.0002`、`kA = 0`、`maxI = 1.0`、`iZone = 200 tick`、输出 `±1`。

**`maxI` 的语义是"积分累加量限幅"**：它钳的是 `∫e dt`（单位 tick·s），不是 I 项输出；I 项的真实上限是 `kI × maxI`。不要把它当占空比限幅读。

**`kS / kV / kA` 的参考量是"setpoint 差分"，不是规划轨迹**（[PIDSVAController.java:116-134](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/PID/PIDSVAController.java#L116-L134)）：

```text
ṙ = (setpoint − previousSetpoint) / dt     // 首帧为 0
r̈ = (ṙ − previousṙ) / dt                   // 首帧为 0
```

这个定义会带来三个可实测的后果：

1. **目标恒定时 `ṙ ≡ 0` ⇒ `Math.signum(0) = 0` ⇒ S 项恒为 0**：静摩擦前馈在"保持位置"时完全不起作用，维持位置只剩 `kP·e`，稳态静差 ≈ `kS / kP`（默认 `0.05 / 0.005 = 10 tick`，`tickPerRad = 1000` 时约 **0.57°**），且**符号取决于最后一次运动方向**（摩擦滞回）——同一目标从左右两侧靠近的落点不重合。当前 `onTargetTolerance = 0.02 rad = 20 tick` 刚好放行这个静差；一旦把容差收紧到 10 tick 以内，就会变成"永远判不到位"。
2. **目标阶跃 / 逐帧抖动时 `ṙ` 被 `dt` 放大**：1° 的 setpoint 变化 = 17.5 tick，在 20 ms 内算出 `ṙ = 875 tick/s` → `kV·ṙ = 0.175`，再加 `kS = 0.05`，**单帧踢 22% 占空比**；`kA` 项在阶跃瞬间是脉冲（默认 0 才没暴露）。
3. **自动瞄准下 setpoint 每帧都在变**：0.5° 的定位/解算噪声 = 8.7 tick/帧 = 436 tick/s → `kV` 项约 **0.087 占空比**的逐帧抖动，比正常 `kP·e`（稳态 0.02~0.05）还大。这是"自动瞄准下炮台嗡嗡抖 / 来回蹭"的代码级原因，**与参数是否标定无关**（`kS`、`kV` 默认是开启的）。**本版已用 §7.1 的 `targetDeadbandTicks` 抑制**：目标静止时 `ṙ ≡ 0`，S/V/A 三项全部归零；但**目标持续跟随移动时**（底盘在开、或 EKF 每帧都有 >2 tick 的真实变化）仍会出现单帧 `kS` 前馈脉冲——那属于残余抖动，彻底解决要么把 `kS` 置 0、要么给 setpoint 加限幅器。

**整定建议（对应上面三点）**：先把 `kS / kV / kA` 全置 0、只用 P（必要时加小 I），确认位置环基本功能与 `Yaw on target` 稳定；只有确认前馈确实带来收益、且 setpoint 已平滑（或已加 setpoint 的速度/加速度限幅）时，再逐项加回。**不要靠加大 `kP` 压第 3 点的抖动**——那只会把噪声放大得更多。

### 7.3 折返抑制（正后方抖动）

在 `±yawRange` 两端（`+π−ε ↔ −π+ε`）物理上可能是**同一朝向的两种表示**：

```java
double deltaYaw = requestedYaw - targetYaw;
if (Math.abs(deltaYaw) > Math.PI
        && Math.abs(Vector2D.normalizeAngle(deltaYaw)) <= yawSeamHysteresis) {
    seamError = Math.abs(Vector2D.normalizeAngle(deltaYaw));
    requestedYaw = targetYaw;   // 保持上一帧目标
}
```

- 判据**必须用 `yawSeamHysteresis`（0.1 rad ≈ 5.7°），不能用 `onTargetTolerance`（0.02 rad ≈ 1.1°）**：正后方附近的定位/解算噪声通常 1°~3°，用后者会反复失效，炮台按约 350° 整圈扫过去、再反向扫回，永远到不了位。
- 抑制期间的实际指向偏差计入 `cachedSeamError`，参与到位判据（`cachedSeamError ≤ onTargetTolerance`），所以**不会"偏着也判到位"**、不会带偏扣扳机。
- 抑制窗口内保持旧目标的最大物理误差 `≤ 0.1 rad`；超出窗口的真实目标变更仍会绕行整圈——硬限位下这是唯一可达路径，不是 bug。
- **由此产生的"不发火死区"**：抑制残差与 `onTargetTolerance`（0.02 rad）比较，而抑制窗口是 `yawSeamHysteresis`（0.1 rad）。因为 `0.02 < 0.1`，**物理偏差落在 0.02~0.1 rad（1.1°~5.7°）时，炮台既不转向也不判到位**，自动发射在该窗口内被整体禁止。表现为"目标贴近底盘正后方时打不了"，应写进操作手册。

### 7.4 到位判据

```java
positionOk = |targetTicks − currentTicks| < onTargetTolerance·|tickPerRad|
             && cachedSeamError <= onTargetTolerance;
rateOk     = |cachedYawRate| < max(onTargetRateTolerance, 3·(1/|tickPerRad|)/dt);
onTarget   = 连续 onTargetFrames 帧 positionOk && rateOk;
```

- `onTargetTolerance = 0.02 rad`、`onTargetRateTolerance = 0.15 rad/s`、`onTargetFrames = 3`。
- 角速度判据有下限 `3 tick / dt`：`tickPerRad` 较小时，编码器量化噪声（1~2 tick/帧）本身就会让判据永不满足。
- 连续 3 帧去抖：防止高速扫过目标时在容差带内瞬时判到位。

### 7.5 磁标定（自动测初始角 x0）

**要解决的问题**：程序开始时炮台角度未知，若不手动回正，`yawZeroTicks` 是错的，整条控制链按错误零位运行。磁铁提供唯一的绝对参考：磁铁与传感器对准的那一帧，炮台的真实平转角等于磁铁安装角（**实际 y**，人工预先测出，配置在 `YawController.magnetYawRad`），于是

```math
x_0 = y_{actual} - x
```

**分层与数据流**：

```text
MagnetSensorHardware（数字口电平 + 极性）
        → MagnetSensor（去抖 + “是否在预设 y 上”判定）
        → RobotPosition（保存预设 y / 匹配结果）
        → YawController（x0 = 实际 y − 实际 x → 更新 yawZeroTicks）
        → YawControl（目标 x = 目标 y − x0；采样实际 x）
```

- **两类 y 不要混**：目标 y 由 `Turret` 每帧下发，只用于"配 x0 算目标 x"；实际 y 是手测常量，只用于"配实际 x 算 x0"。
- 预设 y 由 `Turret` 每帧写入 `RobotPosition.setTurretYawPreset(YawController.magnetYawRad)`。写入值与磁铁安装角同源，因此 `MagnetSensor.presetToleranceRad`（默认 1°）在本工程内恒通过——它只是拦截"有人把目标 y 或别的角写进预设"的误用。

**触发窗口与均值**：磁铁检测区有宽度，进入端与离开端相对磁铁中心对称，标定取触发窗口内编码器读数的**均值**，两端偏置相互抵消；炮台停在检测区内时均值收敛到当前读数，同样成立。窗口起点由"上一帧未匹配、本帧匹配"识别。

**去抖**：`MagnetSensor.confirmFrames = 2`，连续 2 帧同向才翻转检测状态，避免窗口边缘抖动产生假上升沿、把均值窗口反复重置成单帧。

**启动自动慢扫**：只靠"正常瞄准恰好扫过磁铁"不能保证有限时间内完成标定（目标始终不跨越磁铁角时永远不触发）。因此 `YawController.calibrationSweepSec`（默认 2 s，0 = 关闭）在**未标定**时接管目标：从 `−yawRange` 单向扫到 `+yawRange`。因为 `x0 ∈ [−yawRange, +yawRange]`，扫掠必然经过"命令 yaw = −x0"（此刻物理对准磁铁）。

- 炮台本来就停在磁铁上时首帧即标定，**不会动**；
- 标定成功、或扫满 `calibrationSweepSec` 仍未触发（缺磁铁 / 极性反 / 未接传感器）即结束，恢复上层目标；
- 中途标定或超时都会作废目标死区 latch 并清控制器历史，避免零位跳变被 SVA 前馈放大成满功率脉冲；
- 台架整定（`TurretYawTest` / `TurretManualTest`）建议把 `calibrationSweepSec` 设 0，否则前 2 s 目标会被扫掠接管。

**降级路径**：

- 配置里没有 `magnet` 数字口 → `YawController` 构造时捕获异常，不标定，零位一直沿用 `yawZeroTicks`（回到手动回正流程）；
- `RobotPosition` 不存在（只测炮台的 OpMode）→ 预设 y 退回 `magnetYawRad`，标定照常进行。

| 参数 | 默认 | 作用 |
| --- | --- | --- |
| `YawController.magnetYawRad` | 0 | **实际 y**：磁铁安装角（手测）；磁铁在机械零位时为 0 |
| `YawController.calibrationSweepSec` | 2.0 s | 未标定时启动慢扫时长；0 = 关闭 |
| `MagnetSensor.confirmFrames` | 2 | 磁信号去抖帧数；1 = 不去抖 |
| `MagnetSensor.presetToleranceRad` | 1° | 预设 y 与磁铁安装角的容差（防误用） |
| `MagnetSensorHardware.detectedOnState` | true | "检测到磁"对应的原始电平（极性），Dashboard 可调 |

**注意**：

- `Yaw magnet calibrated=false` 表示还没标定：此时 `x0` / `yawZeroTicks` 仍是初值，指向可能整体偏，但控制不会失效（慢扫结束后照常跟目标）。
- 标定结果**不持久化**：每个 OpMode 重新 Init 都要重标；炮台机械位置没变时旧零位其实仍有效。
- 标定发生在检测区内；若此刻正在发射，窗口内每帧会 `controller.reset()`（清积分与前馈参考），炮台短时只剩 P 项。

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
| `pitchCot` | 占位（区间 30~85 in，系数 0） | M1/M4 射程→仰角余切回归；模型未标定 ⇒ 永不自动发射 |
| `speedModel` | 占位（区间 30~85 in，系数 0） | M2/M5 射程→转速线性回归 |
| `pitchInterp` | 空表 | M3/M6 仰角↔舵机位置分段线性插值；至少 2 点、按 pos 升序，空表 ⇒ 永不自动发射 |
| `pitchQuantStep` | 0.005 | 俯仰目标量化步长，避免目标逐帧微跳反复重置 `pitchSettleTime` |
| `pitchMin` / `pitchMax` | 0.0 / 1.0 | 机械行程（实机即舵机全行程 0~1）：手动摇杆映射到该区间，自动解算位置也被钳进该区间 |
| `preSpeedMax` | 2000 tick/s | 预载转速上限；解算超过它就退化为「该转速 + 解算仰角」 |
| `pitchSettleTime` | 0.25 s | 俯仰目标变更后的近似到位时间（舵机无位置反馈） |
| `triggerOnPos` / `triggerOffPos` | 1.0 / 0.0 | 扳机释放 / 关闭的舵机位置 |
| `settleFrac` | 0.02 | 稳态判据的误差带宽（相对目标转速） |
| `settleFrames` | 10 帧 ≈ 0.1 s | 连续误差在带内才算 `isSettled()` |

转速上限 `speedMax` 不在这里，而在 `FlywheelParams`（`BIG` / `SMALL` 各自 3000）。

任一连续模型非法（系数非有限、`minRange ≥ maxRange`、插值表不足 2 点）时自动瞄准退化为"最高仰角 + 转速 0"，`isReady()` 因 `targetSpeed == 0` 恒为假，表现为**永不自动发射**——这是模型未标定的典型症状。

`telemetryDetailed = true` 可展开飞轮控制量分解（`kS` 项、`kff` 项、P 项、I 项、电压系数等），用于整定与复盘。

---

## 9. 自动标定流程

按顺序做，前一步不通过不要做下一步。

### 第 1 步：机械零位与单位 —— `TurretTickTest`

OpMode：`TurretTickTest`（[文件](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/TurretTickTest.java)）

| 手柄 | 功能 |
| --- | --- |
| GP1 左摇杆 X | 平转开环功率（限幅 `maxYawPower = 0.5`） |
| GP1 左摇杆 Y / 右摇杆 Y | 小球 / 大球俯仰舵机位置 |
| GP2 左摇杆 Y / 右摇杆 Y | 小球 / 大球扳机舵机位置 |
| GP1 A | 编码器计数清零 |

标定量：

1. **`tickPerRad`**：A 清零 → 手动转一个**已知角度** Δ（建议 ≥ 90°，用角度尺或场地贴线）→ 读累计 tick `T` → `tickPerRad = T / toRadians(Δ)`。**把符号一并写对**：`yaw` 逆时针为正，若逆时针转时 `T` 为负，则 `tickPerRad` 就应取**负值**（如实测顺时针 1/4 圈 = +870 tick → `tickPerRad = 870/(−π/2) ≈ −553.9`）。`tickPerRad` 只描述"tick↔yaw"的映射，方向开关 `motorReversed` 只在保证"正功率→tick 增加"（闭环稳定）时使用，二者不要混用。
2. **`yawZeroTicks`**：有磁传感器时**不必手动回正**——§7.5 的磁标定会在运行中自动更新；配置里的初值只用于"尚未完成磁标定"的阶段。没有 `magnet` 数字口（或 `calibrationSweepSec = 0` 且目标不经过磁铁）时仍需手动：把炮台摆到机械上 `yaw = 0`（两发射器平行朝车头）→ A 清零或直接读 tick。
3. **`pitchMin` / `pitchMax`**：扫俯仰舵机全行程，记录舵机不打滑、不顶死两端的位置。
4. **`triggerOnPos` / `triggerOffPos`**：扫扳机舵机，记录"完全释放（能过球）"与"完全挡住"两端。

**磁标定验收（有磁传感器时）**：

1. 先用 `MagneticSensorTest` 观察 `Raw` 电平，把 `MagnetSensorHardware.detectedOnState` 设成"有磁"时的电平；
2. 核对 `YawController.magnetYawRad`：磁铁装在炮台机械零位（两发射器朝车头）时为 0，否则填实测安装角；
3. 把炮台**停在磁铁上**再启动：遥测应在 1~2 帧后 `Yaw magnet calibrated = true`，且 `Yaw current (deg)` ≈ `magnetYawRad`；
4. 把炮台**停在远离磁铁处**再启动：应看到 `Yaw calibrate sweep = true` 持续约 `calibrationSweepSec` 秒，随后 `Yaw magnet calibrated = true`；
5. 若一直 `calibrated = false`：先看 `Yaw magnet detected` / `Yaw magnet raw`，判极性、接线与设备名（`magnet`）。

舵机**没有位置反馈**，以上全部靠目视 + 试射确认。

### 第 2 步：平转闭环整定 —— `TurretYawTest`

OpMode：`TurretYawTest`

| 手柄 | 功能 |
| --- | --- |
| GP1 十字键 左/右 | 目标角步进 `angleStepDeg = 10°`（长按 `repeatPeriodMs = 150` 连续步进） |
| GP1 A | 目标归零 |
| GP1 B | `yawController.stop()` 复位控制器状态 |

遥测含 `Yaw target/current/error (deg)`、`Yaw rate`、`Yaw power`、`Yaw on target`、`Yaw seam error`、`Yaw ticks`。

整定顺序：

1. 先把 `kS/kV/kA` 置 0，`kI/kD` 置 0，只调 `kP`：从 0.001 起加，直到 ±90° 阶跃**无持续振荡**、且能在 1 s 内接近目标。
2. 有稳态误差再加 `kI`（配 `iZone = 200 tick`、`maxI = 1.0`）；注意积分在折返抑制期间会累积，若发现过冲明显就把 `kI` 减半。
3. `kD` 一般保持 0（编码器量化噪声大，微分容易放大噪声）。
4. 最后加 `kS`（克服静摩擦，让起步更快）与 `kV`（跟随速度前馈）。若加了 `kV` 后在静止目标上出现"顶住不动/来回蹭"，说明参考速度在抖动，直接把 `kV` 设 0。
5. 用 `Yaw on target` 验证：阶跃后应在约 0.1~0.3 s 内稳定变 true，且**不应在 true/false 间长期抖动**。若抖动，加大 `onTargetTolerance` 或 `onTargetFrames`，不要靠加 `kP`。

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

本 OpMode **不使用副控**。指向球门时，平转方向按瞄准模式取：大球/小球 → 该炮台到球门点的方位，
共同 → 两炮台方位的劣角平分线（超出 `yawRange` 时钳制）。

**仰角与转速**：默认由 Dashboard 的 `pitchBig` / `pitchSmall` 与 `targetSpeedBig` / `targetSpeedSmall` 给定；
开启「自动参数」（Y）后改用模型解算值。

流程：

1. **先标定 M3/M6**：Dashboard → `PitchInterpCalibration` → 把大/小球分别摆到若干舵机位置，用量角器量出 α，按 `A`（大球）/ `B`（小球）记录；两球的表分开存储。
2. Dashboard → 打开 `AimModelCalibration` → 点 **Start**（先开 Logging）。
3. 上电时把车放在 `HypParams.ResetPoseRed/Blue` 对应的位置（A 视觉复位的参照点）。
4. 把 `pitchBig` / `pitchSmall` 设成 M3/M6 标定点表中的位置（运行中可实时改）。
5. 把车开到覆盖 30~85 in 的多个距离（至少 6 个点，含区间两端与中间），每个距离调转速直到稳定命中；出球用主控十字键下（按住），用十字键左/右/上选择只打小球 / 只打大球 / 两侧都打。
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

在 `TeleOpMainBase` 里按第 10 节的比赛操作跑一遍：自动瞄准 → 等 `Fire ready` 变真 → 按住 A 发射；确认三个距离档都命中、正后方附近无整圈扫动、电池跌到 11 V 仍能到位。

---

## 10. 比赛操作（`TeleOpMainBase`）

OpMode：[TeleOpMainBase](file:///F:/github/BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/CompetitionOpmode/TeleOpMainBase.java)

### 主控 GP1（底盘）

| 按键 | 功能 |
| --- | --- |
| 左摇杆 | 平移 |
| 右摇杆 X | 旋转 |
| LT / RT | 按住时车头直接瞄准 `aimGoal(true/false)` 选定的球门：红方 LT = AudienceDown / RT = AudienceUp，蓝方相反；只影响车头，不写回炮台球门 |
| X | 无头模式切换（field-centric / robot-centric） |
| A | 重置定位到 `ResetPose` |
| LB / RB | 集球器 吃球 / 输出 |

### 副控 GP2（炮台）

| 按键 | 功能 |
| --- | --- |
| **B** | 切换 **AUTO / MANUAL** |
| **Y** | 切换预载（`preload`） |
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

自动模式调用 `turret.update(allowFire, preload, forceBig, forceSmall)`；手动模式调用 `turret.updateManual(...)`。自动模式的 `forceBig/forceSmall` 都来自 GP2.RB（再与瞄准模式取与：BIG 模式屏蔽小球、SMALL 模式屏蔽大球）；手动模式的扳机来自 GP2.A。

**扳机武装（A 键）**：`TeleOpMainBase.fireArmed` 在**启动时**与**每次 B 切模式后**清零，只有 A 松开过一次才重新置位。原因：手动路径的扳机不带就绪门控（`Turret.updateManual` 直接 `setTrigger`），若切换瞬间 A 仍按住，会在飞轮未转起来、俯仰未到位时立刻出扳机（空打/卡球）。遥测 `Fire armed (A re-press)` 显示当前状态。

**发射结束清空球道计数**：自动/手动两条路径都在扳机 `true → false` 下降沿调用 `RobotPosition.resetBallCount()`；自动路径用 `TriggerGate.justReleased()`（与扳机决策同一真值来源），手动路径用按键边沿。`BallCounter.reset()` 在光路仍被遮挡时把计数置 1 而不是 0，避免该球永久漏计。

遥测 `Aim goal side` / `Aim goal (shared)` 显示炮台当前球门；按住 GP1 扳机时车头可能临时指向另一个门，属预期。

### 操作要点

1. **待机/行进**：AUTO 模式、松开 A、**预载开**（Y）。炮台会预充转速、自动跟球门。
2. **发射**：确认 `Fire ready big/small` 为真（或至少平转到位），**按住 A**；离开发射位立刻松开。
3. **强制释放**只在"机构显示未就绪但确认可以打"的应急场景用，它**无视平转是否到位**，容易打偏。
4. **手动微调**：X 切到 `GOAL` 模式，用左摇杆 X 打相对球门的小偏差，松杆即锁定；`RELATIVE` 适合固定车体相对朝向。
5. **断定位**：A 重置位姿（车身必须放在约定位置）。定位失效时自动瞄准自动进入安全分支（炮口抬起、飞轮停转、不发射）。

---

## 11. 遥测字段速查

`turret.setTelemetry()` 输出（需调用方自行 `telemetry.update()`）：

| 字段 | 含义 |
| --- | --- |
| `Yaw target / current / error (deg)` | 平转目标 / 实测 / 误差 |
| `Yaw rate (rad/s)` | 编码器差分角速度 |
| `Yaw power` | 平转输出功率 |
| `Yaw on target` | 到位判据（连续 3 帧） |
| `Yaw seam error (deg)` | 折返抑制残差（未抑制为 0） |
| `Yaw ticks` | 编码器读数 |
| `Yaw zero ticks` / `Yaw encoder offset x0 (deg)` | 当前零位（tick）与初始角 x0（度） |
| `Yaw magnet detected` / `Yaw magnet raw` | 去抖后的磁检测 / 原始数字电平（判极性用） |
| `Yaw magnet matched` | 本帧是否"磁触发且在预设 y 上" |
| `Yaw magnet calibrated` / `Yaw calibrated` | 是否已完成过至少一次磁标定 |
| `Yaw magnet window frames` | 当前触发窗口内的采样帧数（均值样本数） |
| `Yaw calibrate sweep` | 本帧是否处于启动慢扫 |
| `Aim mode` / `Aim mode effective` | 操作手选择的瞄准模式 / 本帧实际执行模式（BOTH 并拢回退时为 SMALL）；TeleOp 遥测中前缀为 `Auto aim mode …` |
| `AutoYaw target (deg)` | 平分后的自动平转目标 |
| `AutoYaw feasible` | 目标是否在 ±`yawRange` 内且夹角未退化 |
| `AutoYaw spread (deg)` | 两发射器方位角夹角（超过 `maxShooterYawSpread` 即判不可行） |
| `AutoYaw on target` | 平转是否到位 |
| `Auto preload` | 预载开关 |
| `Auto in no-shoot area` | 是否位于不可发射区 |
| `Auto big/small fired` | 本帧是否**实际**释放扳机 |
| `Auto big/small range / pitch / speed` | 解算射程、仰角、转速（**本帧解算值**，未经死区锁存） |
| `Manual yaw mode` / `Manual angle` / `Manual yaw target` | 手动模式、被维持量、本帧下发目标 |
| `<设备名> ...` | 各发射器的飞轮目标/实测/误差、`Fire ready`、电流、母线电压 |

> **`<设备名> speed target` 是"死区锁存后"的目标值，不是本帧解算值**：`Shooter.update` 只在变化超过 `speedDeadband` 时才刷新它。因此 `Auto big speed`（解算）与 `<设备名> speed target`（实际下发）最多可永久相差一个死区（约 20 tick/s）。排查"目标转速与射程对不上"时以 `Auto … speed` 为准。
>
> `Manual …` 三行只在手动模式下出现；`Auto …` 段只在自动模式下出现（两者由同一个 `aimSource` 枚举 `NONE / AUTO / MANUAL` 互斥控制）。

---

## 12. 常见故障排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| 按住 A 但扳机不动 | `isReady()` 恒假：`targetSpeed == 0`（模型未标定或 `speedMax` 为 0）；飞轮 `isSettled()` 不成立；`pitchSettleTime` 被逐帧重置 | 先看遥测 `Auto ... speed`；检查 6 个模型是否都已标定；调 `speedDeadband` / 飞轮参数 |
| 扳机一开一合、球被卡住 | `fireHoldTime` 小于舵机行程；俯仰目标量化步长太小导致逐帧跳变 | 加大 `fireHoldTime`（≥ 舵机动作时间）、`pitchQuantStep` |
| 正后方附近炮台整圈来回扫 | `yawSeamHysteresis` 太小（被定位噪声穿越） | 加大到 0.1~0.2 rad；不要用 `onTargetTolerance` 代替它 |
| 平转输出直接打满、越推越远 | `motorReversed` 方向错（位置环变正反馈） | 置 `motorReversed = true` 并重新 Init |
| 目标角正确但机械停歪 | `yawZeroTicks` / `tickPerRad` 标定错（尤其符号） | 重做第 1 步 |
| 炮台"偏着"却判到位并自动发射 | 折返抑制残差未参与判据（代码已处理）；或 `onTargetTolerance` 过大 | 检查 `Yaw seam error`；容差不要超过 0.03 rad |
| 近/远距离总是差一点 | `RelPosBig/Small` 未标定；M1/M2/M4/M5 系数或 M3/M6 标定点未回归 | 做第 4、5 步 |
| 电池电压低时飞轮不到位 | 电压归一化限幅 `vScaleMin` 太严或 `kff` 偏小 | 查 `telemetryDetailed` 的 duty 分解，必要时放宽 `vScaleMin` |
| 自动/手动切换瞬间炮台猛转 | 手动状态未重新初始化（代码已处理：`manualInitialized = false`） | 若仍出现，检查是否绕过 `Turret` 直接调 `YawController` |
| ABS 模式转动车体后炮台不保持场地朝向 / 转回车体后指向偏了 | `clampManualAngle` 曾把被维持量回写为**钳制后**的输出，越限一次就永久改写锁定方向（已改为只回写 2π 折算） | 若仍复现：先看 `Manual angle (deg)` 在车体转动时是否**恒定**——不恒定则是 `tickPerRad` 符号/量值或 `pose.heading` 有问题 |
| 自动瞄准下炮台持续抖动 / 来回蹭 / 发烫 | `kS/kV` 前馈由 **setpoint 差分**推导，逐帧位姿噪声被 `1/dt` 放大（§7.2 第 3 点） | 先把 `kS = kV = kA = 0`，只用 P 验证；确认后再逐项加回 |
| 车一动、或一原地旋转，按住 A 就不打 | `speedDeadband` 与 `isSettled()` 耦合：射程逐帧变化 → 目标转速不断刷新 → 稳态计数永远清零（§4.3） | 属当前实现的行为边界，只能**停车发射**；不要靠加大 `speedDeadband` 硬顶（会牺牲出球一致性） |
| 目标贴近底盘正后方时永远 `ready = false` | 折返抑制窗口 0.1 rad > 到位容差 0.02 rad，物理偏差在 0.02~0.1 rad 时既不转向也不判到位（§7.3） | 属预期行为；转动底盘让目标离开正后方窗口 |
| 同一目标从左右两侧靠近，停的落点不一致 | 目标恒定时 S 项归零，只剩 `kP·e` 抗摩擦，静差方向取决于最后运动方向（§7.2 第 1 点） | 参数无法消除；需 setpoint 平滑/规划，或接受 ~0.5° 的方向性偏差 |
| 电池电压正常、机构也在转，但永不自动发射 | 任一连续模型未标定（`pitchCot/speedModel/pitchInterp`）→ 解算速度 0 → `targetSpeed == 0` → `isReady()` 恒假 | 按 §9 填齐 6 个模型，或先用强制释放验证机构 |
| 一直 `Yaw magnet calibrated = false`，炮台也不扫 | 配置里没有 `magnet` 数字口（降级为 null）；`calibrationSweepSec = 0`；磁铁不在 ±`yawRange` 行程内 | 看 `Yaw magnet detected`；给配置加名为 `magnet` 的 Digital Device；把 `calibrationSweepSec` 设回 2.0 |
| 磁铁明明在，`Yaw magnet detected` 不随炮台经过而翻转 | 极性与 `detectedOnState` 相反；设备名不符；接的是模拟口 | 用 `MagneticSensorTest` 看 `Raw` 后改 `MagnetSensorHardware.detectedOnState`；确认配置为 Digital Device 且名为 `magnet` |
| 标定后 `Yaw current` 与 `magnetYawRad` 差 2°~5° | 快速掠过磁铁、窗口采样太少；或 `magnetYawRad` 填错；或 `confirmFrames` 太大导致窗口只剩少数帧 | 慢速经过磁铁重标；核对安装角；`confirmFrames` 保持 2 |
| 开赛前 2 s 炮台自己左右扫 | 未标定触发 `calibrationSweepSec` 启动慢扫（§7.5） | 属预期；炮台本来停在磁铁上时不会扫；台架测试把 `calibrationSweepSec` 设 0 |
| 改了 `magnetYawRad` 但标定结果没变 | `Turret` 只在 update 时同步预设 y；且标定只在磁触发那几帧生效，改完需重新经过磁铁 | 让炮台重新经过一次磁铁，或重启 OpMode 后停在磁铁上启动 |

---

## 13. 已知问题与待统一项（截至本次文档同步）

本节记录**代码事实**与**跨文件不一致**，供后续修改时对照。本文其余各节一律按"现在的代码"描述，不按"应该是什么"描述。

| # | 现象 | 位置 | 影响 |
| --- | --- | --- | --- |
| 1 | 球门选择曾有两套相反规则：`RobotPosition` 的 `MIDDLE` 取上次抬升侧的**相反侧**，`AutoAimAction` 的 `MIDDLE` **保持上次锁定侧** | `RobotPosition.java`、`AutoAimAction.java:153-168` | **已修**：`RobotPosition` 统一为"抬升侧=同侧，`MIDDLE`/无读数保持上次选择（含 GP2.LT/RT 手动输入），本帧非 MIDDLE 观测优先"。`AutoAimAction` 仍是独立实现（自动阶段尚未接入 `Turret`，故当前不冲突）；待办：`AutoAimAction` 改为直接读 `RobotPosition.getGoalPose()` |
| 2 | `AutoAimAction` 的超时与成功都 `return false`，只有遥测 `AutoAim=Timeout` 能区分 | `AutoAimAction.java:135-137,171-180` | 用 `SequentialAction` / `ActionRunner` 无法做"对齐成功才允许发射"的门控 |
| 3 | 平转 SVA 前馈取 setpoint 差分 | `PIDSVAController.java:116-134` | 静止时静摩擦前馈消失（方向性静差）、逐帧噪声被 `1/dt` 放大（自动模式抖动）。见 §7.2。**部分已修**：`YawController.targetDeadbandTicks` 使"目标不变"时 `ṙ ≡ 0`，逐帧抖动消失；**静差与"目标持续移动时的单帧前馈脉冲"仍在** |
| 4 | `autoYawFeasible` 分支需 `|平分角| > yawRange` 才触发；默认 `yawRange = π/2` 后可正常触发（目标超 ±90° 即判不可行） | `Turret.java:272` | 默认行程 ±90° 下该安全通路已生效；"平转超限"用默认值即可验证 |
| 5 | 自动模式每帧对扳机写两次（先 `update(..., false)`，后 `setTrigger(true)`） | `Shooter.updateMechanisms` + `Turret.update` 末尾统一写一次 | **已修**：机构更新与扳机分离，每帧只写一次；末次生效语义不变 |
| 6 | `Turret.measuredYaw()` 直接读电机编码器，绕过"硬件只在 update 内采样"的约定 | `YawController.getMeasuredYaw()` | **已修**：读数下沉到 `YawController`，并保留独立于 `getCurrentYaw()`（后者读缓存，首帧为 0，不能用于手动首帧初始化） |
| 7 | `Vector2D.normalizeAngle` 用 while 循环逐次 ±2π，末尾还有一次 `fromPolar(...).getRadian()` 冗余往返 | `Vector2D.java:178-190` | 当前所有调用点输入有界，暂不触发；若把未限幅的积分量传进来，极小概率长时间空转 |
| 8 | ~~`getMinPitch()` / `getMaxPitch()` 依赖档位表按 `pitchPos` 升序，无校验~~ | `Shooter.java`（`getMinPitch` / `getMaxPitch` / `clampPitch`） | **已修（2026-11）**：取全表最小/最大值，不再依赖顺序；`pitchPos` 统一钳进 `[pitchMin, pitchMax]`（机械行程 0~1），越界填错不再下发到舵机 |
| 9 | TeleOp 球门有三条入口：MT1 非 MIDDLE 观测、GP2.LT/RT 手动设置、GP1.LT/RT 车头独立选门 | `RobotPosition.java`、`TeleOpMainBase.java` | 前两者写入同一个共享球门（MT1 本帧观测优先，否则保持含手动输入）；GP1 只在按住扳机时改车头目标，不写回共享球门，故车头/炮口可暂时指向不同门（有意设计） |

### 本次文档同步的改动

- 2026-11 瞄准代码重构（行为不变）：§3.1 公式位置改指 `utility/AimGeometry`；§4.4 解释器由内联字段改为 `TriggerGate`（并补分支顺序表）；§4.5 遥测来源改为 `bigGate/smallGate`；全篇行号锚点按重构后的文件更新；§13 第 5、6 条标记为已修。
- `TurretGuide.md`：§3 补「球门来源」与 `MIDDLE` 规则；§3.4 补档位表排序契约与重叠区非单调；§4.3 补「行驶中无法进入 ready」的行为边界；§7.2 重写 SVA 前馈语义（`maxI` 单位、静止 S 项归零、噪声放大）；§7.3 补折返抑制的「不发火死区」；§8 / §11 补参数与遥测语义；§12 增补 5 条排查项；新增本节。
- `TurretPrompt.md`：`Shooter` 由 PIDSVA 改为 `FlywheelCalculator`，补 `solve` / `setTrigger` / `getMinPitch` / `getMaxPitch` 与完整 `Params` 字段；补 `updateManual` 的语义。
- `AutoAimPrompt.md`：补 `speedDeadband`、`pitchQuantStep` 的必要性、模型未标定的后果、α↔pos 插值表顺序契约。
- `TurretTestPrompt.md`：`TurretManualTest` 的仰角改为 Dashboard 设置（与代码一致），补 右 trigger = intake。
- 2026-12 磁标定：§1 部件表补 `YawControl` / `MagnetSensor` 两层与 `magnet` 器件；§7.1 改为"目标换算与初始角 x0"（`y = x + x0`，`yawZeroTicks` 可由磁标定自动更新）；新增 §7.5 磁标定（数据流、三类量、窗口均值、去抖、启动慢扫、降级、参数表）；§9 第 1 步补磁标定验收；§11 补磁遥测字段；§12 补 5 条排查项。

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
