完成Turret包负责控制炮台，要求如下：
炮台的结构：由一个大球炮台和一个小球炮台组成，两个炮台各自有独立的平转机构（舵机 + 绝对模拟编码器）；每个炮台含一个飞轮、一个由舵机控制的仰角机构（代码中的 `pitchServo`，文档里称"俯仰"）和一个由舵机控制的扳机。
各文件功能：
- Turret.java：单侧炮台控制器（`Turret.Side.BIG` / `Side.SMALL`），调用方持有 `turretBig` / `turretSmall` 两个实例；每帧调用 update 设置状态，直驱重载参数如下：
  - yaw: 本侧目标平转角度
  - pitch: 本侧俯仰机构目标舵机位置（不一定是真实发射角度）
  - speed: 本侧目标发射器速度
  - trigger: 本侧扳机是否释放
  返回本侧是否能够发射（就绪 + 射程有效）
  超参数：
  - RelPosBig: 大球发射器中心在地面投影在相对坐标系的坐标，单位inch
  - RelPosSmall: 小球发射器中心在地面投影在相对坐标系的坐标，单位inch
  - fireHoldTime: 自动发射时扳机的最短连续释放时间（秒），吸收就绪状态的逐帧抖动；取消发射、平转超限、强制释放松手时立即关闭
  另提供重载（语义不同，不要混用）：
  - `update(allowFire, preload, forceRelease)`：自动瞄准，位姿与球门由 `RobotPosition` 提供（球门来自 `getGoalPose()`，优先级：本帧 MT1 非 MIDDLE 观测 > TeleOp GP2.LT/RT 手动设置 > 上一帧保持）；每个炮台独立指向“本炮台位置 → 球门两端点”的两条方向角的平分线（两端点方向约 180° 退化时取垂直于球门线段、指向场地中心 `(0,0)` 所在半侧的方向），行为见 AutoAimPrompt.md
  - `updateManual(yawRate, pitch, speed, trigger)`：手动瞄准，输入是**平转角速度**（弧度/秒，逆时针为正），由 `Turret` 积分成被维持的角度，再按 RELATIVE / ABSOLUTE / GOAL 三种模式映射成车体相对 yaw
- YawController.java：单侧平转控制（`yawBig + encoderBig` / `yawSmall + encoderSmall`），提供 update 函数，每帧调用设置目标平转角度，钳制到预设范围内，换算为舵机位置直接下发（`servo.setPosition`），用绝对模拟编码器（`AnalogEncoder`）读数换算实测 yaw 并做连续帧到位判定
    超参数：
  - yawRange: 平转机构最大角度绝对值，单位为弧度
  - bigServoZeroPos / smallServoZeroPos、bigServoRadPerPos / smallServoRadPerPos、big/smallServoMinPos / MaxPos: 舵机零位、每位置弧度、安全限位
  - bigEncoderZeroRad / smallEncoderZeroRad、bigEncoderRadPerYaw / smallEncoderRadPerYaw、bigEncoderDir / smallEncoderDir: 编码器零位、传动比、方向
  - bigEncVoltMin/Max、smallEncVoltMin/Max、encoderAlpha: 编码器电压标定与 EMA 系数
  - targetDeadbandRad: 目标死区，抑制舵机逐帧微抖
  - onTargetToleranceRad / onTargetFrames: 到位判据（位置容差、连续满足帧数），用于判断是否允许发射
- Shooter.java：负责单个发射器的控制，提供一个 update 函数，每帧调用设置目标速度、舵机位置和扳机状态，钳制到可用范围后，**飞轮用 `utility/Shooter/FlywheelCalculator`（第 4 代控制律，已不再使用 PIDSVA）**做速度闭环，俯仰与扳机舵机直接下发位置。
    功能：
  - `update(speed, pitch, release)`：下发目标并返回 `isReady()`（飞轮稳态 + 俯仰动作时间）
  - `solve(robotPose, goalPose, relPos)`：自动瞄准解算，返回 `ShotSolution{yaw, range, pitch, speed}`
  - `setTrigger(release)`：只写扳机，不重算速度环
  - `getMaxPitch()`：插值标定表（M3/M6）的最高舵机位置（无效定位时的安全姿态）
    超参数（`Params`，大球 / 小球各一份实例：`BIG_PARAMS` / `SMALL_PARAMS`）：
  - `flywheel`: `FlywheelParams`（飞轮速度环全部参数，`BIG` / `SMALL` 两个静态实例），见 `utility/Shooter/`
  - `pitchMin` / `pitchMax`: 俯仰舵机可用位置范围
  - `pitchSettleTime`: 俯仰目标变更后视为到位的近似时间（秒）
  - 自动瞄准共 6 个模型，大球 M1~M3 / 小球 M4~M6，参数与标定表完全分开：
    - `pitchCot`（M1/M4）：`cot α = cotSlope·R + cotIntercept`，含 `minRange` / `maxRange`
    - `speedModel`（M2/M5）：`speed² = speedSlope·R² + speedIntercept`（`speed = sqrt(...)`），含 `minRange` / `maxRange`
    - `pitchInterp`（M3/M6）：`pitchPosPoints[]`（升序）/ `pitchDegPoints[]`，α↔舵机位置分段线性插值
  - `pitchQuantStep`: 俯仰目标量化步长（默认 0.005），避免射程噪声逐帧重置俯仰到位计时
  - `preSpeedMax`: 预载最大转速
  - `speedDeadband`: 转速目标死区 (tick/s)
  - `triggerOnPos` / `triggerOffPos`: 扳机释放 / 关闭时目标舵机位置
  - `speedMax`: 最大转速（实际来自 `flywheel.speedMax`）
