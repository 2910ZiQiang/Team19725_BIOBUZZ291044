修改Turret, 实现自动瞄准功能：
为单侧 `Turret` 重载 update 函数，输入是否允许发射、是否预载、是否强制释放，自动计算本侧目标参数（平转角度、俯仰角度、发射器速度），通过手动的 update 更新平转角度，若允许发射且射程有效则将计算速度设置为目标发射器速度并设置对应仰角，否则目标发射器速度和仰角均设为预载值。调用方对 `turretBig` / `turretSmall` 两个实例分别调用。
平转角控制如下：
不论是否正在发射，都实时计算当前发射的目标平转角度，若未超过范围则设为目标值，否则设为最接近的边界。
预载算法如下：
位于不可发射区（已知的凸多边形）或射程小于该发射器有效下限时，预载速度与仰角取最近有效射程（minRange）处的解算值；射程大于有效上限时，预载速度取最大预载速度 PreSpeedMax、仰角取最远有效射程（maxRange）处的解算值；其余情况实时计算当前发射的目标速度和仰角，未超过 PreSpeedMax 时用解算值，超过时只限制转速、仰角保持解算值。射程超出 `[minRange, maxRange]` 的一侧不自动发射，仅保持预载（强制释放除外）。
预载功能可以手动关闭，此时飞轮转速恒为0，仰角仍按上述规则随解算值保持。
当前车辆和球门位置从RobotPosition获取：位姿用 `getPose2d()`，球门用 `getGoalPose()`。球门优先级：本帧 MT1 非 MIDDLE 观测 > TeleOp 中 GP2.LT/RT 手动设置 > 上一帧保持。
每个Shooter内部的计算逻辑如下：
根据球门位置、车辆位姿和本侧发射器相对位置，计算发射器的实际位置，得出需要的平转角（0度对应指向车头，逆时针为正）和射程
瞄准采用平分线（`AimGeometry.bisectorToGoalYaw`）：两端点为 `(goal.x, goal.y ± GoalHalfWidthIn)`（宽 20 in），本侧炮台位置 `p_s` 到两端点的单位方向向量求和后取方向；若两端点方向夹角约 180°（单位向量和退化，模 ≤ 1e-4），取垂直于球门线段、指向场地中心 `(0,0)` 所在半侧的方向。车体相对目标 `targetYaw = normalizeAngle(fieldYaw − pose.heading)`；射程沿炮台实际指向 `φ = heading + targetYaw` 到球门前沿直线 `x = goal.x` 的距离 `d = (goal.x − shooter.x)/cos φ`（例：夹角 30°、垂直距离 20 in → 40 in）。旧的 `Turret.AimMode` 组合模式、`toeInDeg` 内收差角与 BOTH 双束可行判定已废弃；`TeleOpMainBase.AimMode`（BIG/SMALL/BOTH）仅决定哪一侧允许发射，被屏蔽的一侧传 `allowFire = false`，仍按自身平分线预载。
仰角是连续量：每颗球 3 个模型（大球 M1~M3 / 小球 M4~M6，互不共享）。射程先钳到标定区间 `[minRange, maxRange]`，然后 `cot α = cotSlope·R + cotIntercept` 得物理仰角，按 M3/M6 的 `(pos, α)` 标定点分段线性插值得到俯仰舵机位置（越界取端点），最后按 `pitchQuantStep` 量化；飞轮转速由 `speed = sqrt(speedSlope·R² + speedIntercept)` 算出并钳到 `[0, speedMax]`。
每个Shooter内部解算完成后，向上传给Turret，Turret根据计算结果更新目标参数。平分线用两个单位方向向量的向量和求解 `atan2(Σy, Σx)`（而非算术平均，避免目标在 ±π 两侧时平均到相反方向）；单位向量和退化时取垂直于球门线段的法向，并选择指向场地中心 `(0,0)` 所在半侧的方向。射程射线背向球门面或近乎平行（`|cos φ| ≤ 1e-6` 或 `d ≤ 0`）判不可行，不改用点距离。若平转角超出 ±yawRange，则维持当前发射/预载的转速与俯仰、始终不释放扳机，直到强制释放或平转角恢复可行；其余参数各自设置。若计算得到的飞轮速度超过对应的 speedMax，将其设为 speedMax。被屏蔽的一侧（`allowFire = false`）始终走预载（解算仰角、`min(速度, preSpeedMax)`），扳机恒关（含强制释放）。

平转目标在 ±yawRange 两端可能出现同一朝向的两种 ±π 表示（如 +π−ε ↔ −π+ε）。双舵机方案下由 `YawController` 将目标钳制到 ±yawRange、经 `targetDeadbandRad` 死区后直接换算为舵机位置；绝对编码器读数按 `encoderDir·(encAngle − encoderZeroRad)/encoderRadPerYaw` 归一化到 (−π, π]，以 `|normalizeAngle(target − measured)| ≤ onTargetToleranceRad` 连续 `onTargetFrames` 帧作为到位判据；`|encoderRadPerYaw·yawRange| ≤ π` 约束下单圈内无歧义，不再需要折返抑制。

当某个Shooter的机构与平转角均达到目标时，自动释放对应的扳机，除非被强制释放。自动释放后至少连续保持 fireHoldTime（默认 0.15 s）：飞轮稳态判据会在目标转速变化时清零，自动瞄准下转速随射程逐帧重算，就绪状态可能在到位边界附近逐帧抖动，最短保持时间用于避免扳机舵机逐帧开合、打断装填。保持窗口只吸收"转速/俯仰就绪"的抖动，不吸收"指向失效"：窗口内仍要求 autoYawFeasible 与平转到位，否则球门切换或底盘转动时一帧就绪就会带偏连发。取消允许发射、平转超限或指向失效、强制释放松手时立即关闭扳机。

射程逐帧重算还会同时冲击另外两个量，因此还有两处防抖（缺了任何一处，isReady() 都会永远不成立）：
- 转速死区 speedDeadband（默认 20 tick/s）：新解算转速与当前目标之差小于该值时不刷新目标。位姿噪声让目标逐帧跳动，而 FlywheelCalculator 只要目标变化 1 tick/s 就清空稳态计数。
- 俯仰目标量化 pitchQuantStep（默认 0.005）：解算出的舵机位置按该步长取整，射程噪声不再让俯仰目标逐帧微跳、反复重置 pitchSettleTime 的计时起点。

任一连续模型未标定（pitchCot / speedModel / pitchInterp 非法：系数非有限、minRange ≥ maxRange、插值表不足 2 点或未按 pos 升序）时，solve() 退化为「最高仰角 + 转速 0」，isReady() 因目标转速为 0 恒假 —— 表现为永不自动发射，这是模型未配置的典型症状，不是扳机或平转的问题。M3/M6 标定点必须按 pitchPos 升序、与实测仰角一一对应；标定顺序为先 PitchInterpCalibration，再 AimModelCalibration。

