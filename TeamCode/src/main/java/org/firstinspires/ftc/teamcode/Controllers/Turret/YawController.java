package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.firstinspires.ftc.teamcode.utility.Time.seconds;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.Sensors.MagnetSensor;
import org.firstinspires.ftc.teamcode.utility.PID.PIDSVAController;
import org.firstinspires.ftc.teamcode.utility.PID.SlotConfig;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 平转机构解算与位置闭环：把目标平转角换算成电机目标 tick，用 PIDSVA 做位置闭环。
 *
 * <p><b>分层</b>：电机与编码器的硬件访问全部下沉到 {@link YawControl}；本类只做
 * "解算 + 闭环"——由磁标定得到初始角 x0，把目标 y 换算成目标 x（tick），再与每帧采样的
 * 实际 x 做闭环。磁传感器（程序层）见 {@link MagnetSensor}，其判定结果经
 * {@link RobotPosition} 中转回本类。
 *
 * <p><b>角度约定</b>：yaw = 0 表示两个发射器朝向车头方向，逆时针为正（与
 * {@code FTC_Format.md} 的相对坐标系一致）。目标平转角会被钳制到
 * ±{@link #yawRange} 内，避免撞机械限位。
 *
 * <p><b>电机方向</b>：由 {@link #motorReversed} 选择。它同时翻转功率与编码器读数，用来保证
 * "正功率 → tick 增加"——这是位置环稳定的前提（反之 P 环变成正反馈，输出会打满）。
 * {@link #tickPerRad} 只描述"tick → yaw"的映射（含符号），<b>不能</b>替代方向开关：
 * 闭环特征值为 −gK（g 为 d(tick)/d(power)），与 tickPerRad 的符号无关。
 *
 * <p><b>零位与初始角</b>：编码器是相对量，真实平转角 {@code y = x + x0}，x0 是上电时的
 * 未知初始角。{@link #yawZeroTicks} 是"平转角为 0 时的编码器读数"，与 x0 一一对应
 * （{@code x0 = −yawZeroTicks / tickPerRad}）。上电时 x0 未知，本类在磁传感器确认
 * "炮台就在预设 y 上"时用 {@code x0 = 实际 y − 实际 x} 反解并更新零位（见
 * {@link #updateMagnetCalibration(double)}），因此不再依赖手动回正。
 *
 * <p>用法：每帧调用一次 {@link #update(double)}，返回平转机构是否已到位。
 */
@Config
public class YawController {

    /** 磁传感器设备名（机器人配置中的 Digital Device）；配置里没有该设备时降级为不标定 */
    private static final String MAGNET_NAME = "magnet";

    // ==================== 超参数 (FTC Dashboard 实时生效) ====================

    /**
     * 平转机构最大角度绝对值（弧度），目标会被钳制到 ±该值。
     *
     * <p>机械行程限制为 ±90°（{@code π/2}），因此任一朝向在区间内表示唯一，
     * 不做 2π 折返（{@link #applySeamSuppression} 的跨缝判据自然不会触发）。
     */
    public static double yawRange = Math.PI / 2;

    /**
     * 每个弧度对应的电机 tick 变化量（tick → yaw 的映射，含符号），需实机标定。
     *
     * <p><b>实测（TurretTickTest）</b>：炮台顺时针转 1/4 圈（yaw 变化 −π/2 rad）时编码器
     * 走过 870 tick，故 {@code tickPerRad = 870 / (−π/2) ≈ −553.9}。负号表示 yaw 增大
     * （逆时针，与 {@link com.acmerobotics.roadrunner.Pose2d} 的 heading 同向）对应 tick 减小；
     * 这是 yaw 角度约定反推出的符号，不是电机方向问题（方向由 {@link #motorReversed} 负责）。
     * 之前沿用占位值 {@code +1000} 使物理转角 = 命令 × (tickPerRad/k)，比例约 −1.8，
     * 导致 ABS 模式"锁场地方向"变成反向/超调，表现为底盘转时炮台跟着转。
     */
    public static double tickPerRad = -553.9;

    /**
     * 方向开关：置 true 时对调电机功率与编码器方向，保证"正功率 → tick 增加"。
     * 装配/接线相反（正功率使 tick 减少）时必须置 true，否则位置环为正反馈、输出打满。
     * 只在构造时下发，Dashboard 改动后需重新初始化 opmode 才生效（与 Shooter.motorReversed 一致）。
     */
    public static boolean motorReversed = false;

    /** yaw = 0（朝车头）时的编码器读数，需实机标定；磁标定成功后由 {@link #calibrateEncoderOffset} 改写 */
    public static double yawZeroTicks = 0.0;

    /**
     * <b>实际 y</b>（弧度，车体相对，0 = 朝车头）：磁传感器触发时炮台的真实平转角，
     * <b>由人工预先测量</b>（磁铁安装角），<b>不是</b> Turret 每帧下发的目标 y。
     *
     * <p>数据流中三类量不要混：目标 y（Turret 下发，用于算目标 x）、实际 y（本常量，
     * 只在磁触发时与编码器实际 x 一起解 x0）、实际 x（编码器读数）。
     *
     * <p>由上层 {@code Turret} 写入 {@link RobotPosition#setTurretYawPreset(double)} 作为预设 y；
     * 磁触发且两者一致时按 {@code x0 = 实际 y − 实际 x} 标定零位。未接入 Turret 时
     * 本值直接作为预设 y 参与标定。磁铁装在炮台机械零位时保持 0 即可。
     * <p>配置里没有磁传感器时本值不起作用，零位沿用 {@link #yawZeroTicks}（需手动回正标定）。
     */
    public static double magnetYawRad = 0.0;

    /**
     * 未标定时的启动自动慢扫时长（秒）；0 = 关闭（只在正常瞄准目标扫过磁铁时标定）。
     *
     * <p><b>为什么需要</b>：磁标定只在磁触发时发生。若上电时炮台停在磁铁一侧、且本场目标
     * 始终不跨越磁铁角，传感器永远不会触发，初始角 x0 就一直用手填值——"有限时间内测得 x0"
     * 落空。慢扫把目标改成 ±{@link #yawRange} 的一次单向扫掠：x0 必在
     * [−yawRange, yawRange] 内，扫掠过程中必然经过"命令 yaw = −x0"（即物理位于磁铁）。
     *
     * <p><b>代价</b>：未标定时开赛前若干秒炮台会自己扫一次；炮台本来就停在磁铁上时
     * 首帧即标定，不会移动。超时仍未触发（缺磁铁/极性反）则放弃，恢复上层目标。
     */
    public static double calibrationSweepSec = 2.0;

    /**
     * 启动慢扫期间的功率限幅（绝对值，0~1）。
     *
     * <p><b>为什么需要</b>：慢扫是"从 −yawRange 扫到 +yawRange"的整程运动，init/开局阶段
     * 不需要满功率，满功率起步对机械冲击大（尤其上电时炮台停在另一端附近）。
     *
     * <p><b>与 {@link #calibrationSweepSec} 的耦合</b>：限幅会让实际跟踪滞后于时间斜坡。
     * 该值取得太小、或 `calibrationSweepSec` 太短时，炮台在斜坡结束前走不完全程，
     * 可能扫不到磁铁 → 标定失败。实车确认能在一个 `calibrationSweepSec` 内走完
     * 2×yawRange 即可；1.0 表示不限幅。
     */
    public static double calibrationSweepPowerMax = 0.5;

    /** 位置环 P 增益（输出为功率，误差为 tick） */
    public static double kP = 0.005;
    /** 位置环 I 增益 */
    public static double kI = 0.0;
    /** 位置环 D 增益 */
    public static double kD = 0.0;
    /** 静态摩擦前馈系数 */
    public static double kS = 0.05;
    /** 速度前馈系数，量纲为 (功率)/(tick/s) */
    public static double kV = 0.0002;
    /** 加速度前馈系数（当前按 0 加速度使用） */
    public static double kA = 0.0;

    /** 积分上限（防积分饱和） */
    public static double maxI = 1.0;
    /** I 分离阈值 (tick)：误差小于该值才累加积分 */
    public static double iZone = 200.0;

    /** 输出下限（功率） */
    public static double outputMin = -1.0;
    /** 输出上限（功率） */
    public static double outputMax = 1.0;

    /** 到位判据：位置容差（弧度），供"能否发射"判断使用 */
    public static double onTargetTolerance = 0.02;
    /** 到位判据：平转角速度容差 (rad/s)，超过则该帧不算到位 */
    public static double onTargetRateTolerance = 0.15;
    /** 到位判据：位置与角速度容差需连续满足的帧数（去抖，防止高速扫过时单帧误判到位） */
    public static int onTargetFrames = 3;

    /**
     * 折返抑制窗口（弧度）：目标在 ±yawRange 两端出现同一朝向的两种表示
     * （如 +π−ε ↔ −π+ε）时，若折算成最短角差不超过该值，就保持上一帧目标，不整圈反转。
     *
     * <p><b>必须与 {@link #onTargetTolerance} 独立</b>。到位容差 0.02 rad 只有 ±0.57°，
     * 定位/解算噪声（正后方附近通常有 1°~3°）很容易越过该窗口：此时两种表示折算后相差
     * 2ε 超过容差，判据不成立，炮台会按 2π−2ε（≈350°）整圈行程扫过去，扫回时再反向扫一次。
     *
     * <p>取 0.1 rad（≈5.7°）可覆盖常规定位噪声，抑制后的最大物理指向误差为 2ε ≤ 0.1 rad。
     * 代价是正后方附近的目标变更若超过该窗口仍会绕行整圈——硬限位下那是唯一可达路径。
     * <p>抑制期间的实际偏差会记入 {@link #getSeamError()} 并参与到位判据，因此"判到位"不会
     * 再出现"炮台实际偏着"的情况（见 {@code update()} 中的 positionOk）。
     */
    public static double yawSeamHysteresis = 0.1;

    /**
     * 目标死区（编码器 tick）：新目标与此前<b>已下发</b>的目标之差小于该值时，不重下 setpoint。
     *
     * <p><b>为什么必须有</b>：自动瞄准下 yaw 目标由位姿逐帧重算（两个发射器方位角的劣角平分线），
     * 定位噪声会让 setpoint 每帧抖动 1~5 tick。而 {@link PIDSVAController} 在位置环里把 SVA
     * 前馈的参考速度取成 {@code (setpoint − previousSetpoint)/dt}（见 {@code PIDSVAController:128}），
     * 于是这个抖动被放大：{@code kV·Δ/dt} 直接进入占空比，且 {@code kS·signum(refVelocity)}
     * 会在零点两侧整段翻 ±kS。按 kS=0.05、kV=2e-4、dt≈8.7 ms、tickPerRad=1000 计：
     * 1 tick/帧 ≈ 0.07、5 tick/帧 ≈ 0.16 的逐帧正负交替占空比 —— 表现为炮台静止瞄准时持续嗡嗡抖、
     * {@code onTarget} 反复进出容差（转速侧早有同构的 {@code Shooter.Params#speedDeadband}，
     * 平转侧此前漏了）。
     *
     * <p><b>作用机理</b>：死区把"没在动的目标"变成严格常量 → {@code refVelocity ≡ 0} →
     * {@code signum(0)=0}、SVA 三项同时归零，抖动从源头消失；目标真正变化（瞄准跟着车走、
     * 摇杆微调）时仍照常下发，只是在 2 tick 的格点上量化。
     *
     * <p><b>取值</b>：必须远小于 {@link #onTargetTolerance}（0.02 rad）。2 tick 在
     * tickPerRad=1000 时只有 0.002 rad（0.11°），约为到位容差的 1/10，不会影响命中判定。
     * 设 0 可关闭死区（行为退回旧版）。
     */
    public static double targetDeadbandTicks = 2.0;

    // ==================== 运行时状态 ====================

    /** 平转电机（执行层）：本类不直接访问 DcMotor，编码器采样与功率下发都经它 */
    public final YawControl yawControl;

    /** 磁传感器；配置里没有该设备时为 null（不标定，零位沿用 {@link #yawZeroTicks}） */
    private final MagnetSensor magnetSensor;

    /** 上一帧磁传感器是否匹配（用于识别触发窗口起点，重置窗口均值） */
    private boolean magnetWasMatched = false;
    /** 本次触发窗口内的编码器读数之和 (tick) */
    private double magnetWindowTicksSum = 0;
    /** 本次触发窗口内的采样帧数 */
    private int magnetWindowFrames = 0;
    /** 是否已完成过至少一次磁标定（供遥测/排障） */
    private boolean magnetCalibrated = false;
    /** 自动扫掠起始时刻（秒）；NaN = 尚未开始 */
    private double calibrationSweepStart = Double.NaN;
    /** 是否已扫完一整程仍未标定（结束后不再重扫，恢复上层目标） */
    private boolean calibrationSweepDone = false;
    /** 本帧是否正在自动扫掠（遥测） */
    private boolean calibrationSweepActive = false;

    private final Telemetry telemetry;
    /** 复用同一个 slot：每帧用 withXxx 刷新参数后 resetSlot（见 SlotConfig 类注释） */
    private final PIDSVAController controller = new PIDSVAController();
    private final SlotConfig slot = new SlotConfig();

    /** 上一次 update 的时间戳 (秒) */
    private double lastTime;

    /** 最近一次下发的目标平转角（钳制后，弧度） */
    private double targetYaw = 0;
    /** 最近一次下发的功率（供遥测） */
    private double power = 0;
    /** 最近一次计算的到位标志 */
    private boolean onTarget = false;

    /** 最近一次 update() 采到的编码器读数 (tick)，供读取与遥测复用 */
    private double cachedTicks = 0;
    /** 最近一次 update() 采到的目标编码器读数 (tick)，供遥测复用 */
    private double cachedTargetTicks = 0;
    /**
     * 已下发（latch）的目标 tick：只在目标变化超过 {@link #targetDeadbandTicks} 时更新。
     * NaN = 尚未建立，本帧直接采用请求值。
     */
    private double heldTargetTicks = Double.NaN;
    /** 上一次 update() 采到的编码器读数 (tick)，用于差分出平转角速度；NaN = 尚无历史 */
    private double lastTicks = Double.NaN;
    /** 最近一次 update() 采到的平转角速度 (rad/s)，供遥测复用 */
    private double cachedYawRate = 0;
    /** 连续满足位置与角速度容差的帧数（到位去抖计数） */
    private int onTargetCount = 0;
    /** 最近一次 update() 的折返抑制残差 (rad)：保持旧目标时与真实期望方向的物理偏差，未抑制时为 0 */
    private double cachedSeamError = 0;

    public YawController(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        // 电机配置（模式 / 刹车 / 方向）全部在 YawControl 构造时完成
        this.yawControl = new YawControl(hardwareMap, motorReversed);

        // 磁传感器：配置里缺少该数字口时降级为不标定（静默沿用 yawZeroTicks），
        // 避免与炮台无关的 OpMode 在 Init 阶段直接失败（与 RobotPosition 建 BallCounter 同一策略）
        MagnetSensor sensor;
        try {
            sensor = new MagnetSensor(hardwareMap, MAGNET_NAME);
        } catch (RuntimeException e) {
            sensor = null;
        }
        this.magnetSensor = sensor;

        controller.withSlot0(new SlotConfig()
                .withKP(kP).withKI(kI).withKD(kD)
                .withMaxI(maxI).withIZone(iZone)
                .withKS(kS).withKV(kV).withKA(kA)
                .withOutputLimits(outputMin, outputMax));

        lastTime = seconds();
    }

    /**
     * 每帧调用一次：钳制目标角度并执行位置闭环。
     *
     * <p>目标在 ±{@code yawRange} 两端出现同一朝向的两种 2π 表示（例如 +π−ε ↔ −π+ε）
     * 且最短角差不超过 {@link #yawSeamHysteresis} 时，会保持上一帧目标，避免在正后方附近
     * 逐帧整圈反转（见方法内注释）。
     *
     * @param yaw 目标 y（弧度，0 表示朝车头），由上层 Turret 下发；与磁标定用的"实际 y"
     *            （{@link #magnetYawRad}）是两类量。超出 ±{@link #yawRange} 会被钳制；
     *            与此前已下发目标的差小于 {@link #targetDeadbandTicks} 时不重下 setpoint
     * @return 平转机构是否已到达目标角度：位置误差小于 {@link #onTargetTolerance}、
     *         折返抑制残差不超过 {@link #onTargetTolerance}、且角速度小于
     *         {@link #onTargetRateTolerance}，并连续保持 {@link #onTargetFrames} 帧
     */
    public boolean update(double yaw) {
        double currentTime = seconds();
        double dt = currentTime - lastTime;
        lastTime = currentTime;
        // 首帧或长时间停顿后 dt 异常，用标称循环周期兜底，避免微分项发散
        if (dt <= 0 || dt > 1.0) {
            dt = 0.02;
        }

        // 非有限目标（如定位/解算异常）直接停转，避免 NaN 传入 PID 与电机。
        // 复位动作与 stop() 完全相同，直接复用以免两处状态清理漏字段。
        if (!Double.isFinite(yaw)) {
            stop();
            return false;
        }

        // 本帧唯一的硬件采样点：编码器只读一次，磁标定 / getter / 遥测全部复用这份读数
        yawControl.update();
        double currentTicks = yawControl.getCurrentTicks();
        // 磁标定可能改写零位，必须排在"换算目标 tick"之前，否则本帧目标会偏一个零位跳变量
        updateMagnetCalibration(currentTicks);

        // 目标死区：请求值相对"已下发值"变化不足 targetDeadbandTicks 时不重下 setpoint。
        // 自动瞄准的 yaw 目标每帧由位姿重算，噪声抖动经 PIDSVA 的 setpoint 差分前馈会被放大
        // （见 targetDeadbandTicks 注释）；死区把静止目标变成严格常量，refVelocity ≡ 0。
        // 目标 x = 目标 y − x0：零位换算交给 YawControl，本类只给 y 与 x0。
        // 未标定时先用启动慢扫代替上层目标（见 calibrationSweepSec）；标定完成后立即恢复。
        double sweepYaw = resolveSweepTarget(yaw, currentTime);
        double requestedTicks = YawControl.yawToTicks(
                applySeamSuppression(sweepYaw), encoderOffsetRad(), tickPerRad);
        if (Double.isNaN(heldTargetTicks)
                || Math.abs(requestedTicks - heldTargetTicks) >= targetDeadbandTicks) {
            heldTargetTicks = requestedTicks;
        }
        double targetTicks = heldTargetTicks;
        yawControl.setTargetTicks(targetTicks);
        cachedTicks = currentTicks;
        cachedTargetTicks = targetTicks;

        estimateRate(currentTicks, dt);

        // 每帧刷新参数，使 Dashboard 上的改动即时生效
        slot.withKP(kP).withKI(kI).withKD(kD)
                .withMaxI(maxI).withIZone(iZone)
                .withKS(kS).withKV(kV).withKA(kA)
                .withOutputLimits(outputMin, outputMax);
        controller.resetSlot(slot);

        // PIDSVA 位置闭环：SVA 前馈的参考速度/加速度由控制器内部按 setpoint 变化率推导（见 PID/Guide.md）
        power = controller.calculate(targetTicks, currentTicks, dt, false);
        // 启动慢扫期间限幅：整程扫掠不需要满功率，降低起步/换向的机械冲击。
        // calibrationSweepActive 由本帧 resolveSweepTarget() 设置，因此同帧生效。
        if (calibrationSweepActive) {
            double sweepLimit = Math.max(0.0, Math.min(1.0, calibrationSweepPowerMax));
            if (Math.abs(power) > sweepLimit) {
                power = Math.signum(power) * sweepLimit;
            }
        }
        yawControl.setPower(power);

        return evaluateOnTarget(targetTicks, currentTicks, dt);
    }

    /**
     * 钳制目标并做折返（±2π）抑制，结果写入 {@link #targetYaw} 与 {@link #cachedSeamError}。
     *
     * <p>±yawRange 两端在物理上可能是"同一朝向的两种表示"。例如目标从 +π−ε 抖到 −π+ε 时，
     * 两个表示相差 2π，直接下发会让炮台按整圈行程反转（满功率扫过全程、并在两端之间反复
     * 来回，永远到不了位）。判据：与原目标的角度差超过 π（说明落在另一侧端点），但折算成
     * 最短角差后不超过折返抑制窗口 yawSeamHysteresis（说明物理朝向几乎没变）→ 视为同一朝向，
     * 保持上一帧目标。
     *
     * <p>注意这里不能用到位容差 onTargetTolerance：它只有 0.02 rad，正后方附近 1° 以上的
     * 定位噪声就足以让判据失效并触发整圈扫动。只抑制小角差抖动；真实的超窗口目标变更照常下发
     * （此时绕行是其唯一可达路径）。抑制时记录"保持目标"与真实期望方向的物理角差
     * （≤ yawSeamHysteresis），供到位判据使用：否则炮台会带着最多 0.1 rad 的偏角被判到位
     * 并自动扣扳机。
     *
     * @return 本帧实际使用的（已钳制、已抑制）目标平转角
     */
    private double applySeamSuppression(double yaw) {
        double requestedYaw = Math.max(-yawRange, Math.min(yawRange, yaw));

        double seamError = 0.0;
        double deltaYaw = requestedYaw - targetYaw;
        if (Math.abs(deltaYaw) > Math.PI
                && Math.abs(Vector2D.normalizeAngle(deltaYaw)) <= yawSeamHysteresis) {
            seamError = Math.abs(Vector2D.normalizeAngle(deltaYaw));
            requestedYaw = targetYaw;
        }
        cachedSeamError = seamError;
        targetYaw = requestedYaw;
        return targetYaw;
    }

    /** 由编码器差分估算角速度，写入 {@link #cachedYawRate}（符号随 tickPerRad 自动正确） */
    private void estimateRate(double currentTicks, double dt) {
        double tickRate = Double.isNaN(lastTicks) ? 0.0 : (currentTicks - lastTicks) / dt;
        lastTicks = currentTicks;
        cachedYawRate = (Math.abs(tickPerRad) > 1e-9) ? tickRate / tickPerRad : 0.0;
    }

    /**
     * 到位判据：位置误差在容差内且角速度足够小，并连续保持 onTargetFrames 帧
     * （仅判单帧位置误差时，炮台高速扫过目标会在容差带内瞬时判为到位，导致带偏发射）。
     * 折返抑制残差也是"指向误差"：偏差超过容差时不算到位，禁止自动发射。
     *
     * @return 本帧是否判定到位
     */
    private boolean evaluateOnTarget(double targetTicks, double currentTicks, double dt) {
        boolean positionOk =
                Math.abs(targetTicks - currentTicks) < onTargetTolerance * Math.abs(tickPerRad)
                && cachedSeamError <= onTargetTolerance;
        // 角速度判据下限：单个编码器 tick 折算到当前帧长的角速度的 3 倍。
        // 否则 tickPerRad 较小时，量化噪声本身（1~2 tick/帧）就会让判据永远不满足。
        double tickRad = (Math.abs(tickPerRad) > 1e-9) ? 1.0 / Math.abs(tickPerRad) : 0.0;
        double rateTolerance = Math.max(onTargetRateTolerance, 3.0 * tickRad / dt);
        boolean rateOk = Math.abs(cachedYawRate) < rateTolerance;
        if (positionOk && rateOk) {
            if (onTargetCount < onTargetFrames) {
                onTargetCount++;
            }
        } else {
            onTargetCount = 0;
        }
        onTarget = onTargetCount >= onTargetFrames;
        return onTarget;
    }

    /**
     * 未标定时用"±yawRange 全行程单向慢扫"代替上层目标，保证有限时间内经过磁铁。
     *
     * <p>成立条件：真实初始角 {@code x0 ∈ [−yawRange, yawRange]}（平转机械行程就是 ±yawRange），
     * 因此命令 yaw 从 −yawRange 扫到 +yawRange 时必然经过 {@code yaw = −x0}——此刻物理朝向
     * 正好是磁铁所在的实际 y。
     *
     * <p>结束条件（任一）：已标定、无磁传感器、`calibrationSweepSec <= 0`、或扫满一整程仍未触发。
     * 结束/中途标定都会作废目标死区 latch，避免按旧零位卡在旧 setpoint 上。
     *
     * @param requestedYaw 上层请求的目标 y
     * @param nowSec       本帧时刻（秒）
     * @return 本帧实际采用的目标 y（扫掠中为扫掠角）
     */
    private double resolveSweepTarget(double requestedYaw, double nowSec) {
        if (magnetCalibrated || magnetSensor == null
                || calibrationSweepSec <= 0 || calibrationSweepDone) {
            calibrationSweepActive = false;
            return requestedYaw;
        }
        if (Double.isNaN(calibrationSweepStart)) {
            calibrationSweepStart = nowSec;
        }
        double elapsed = nowSec - calibrationSweepStart;
        if (elapsed >= calibrationSweepSec) {
            // 扫满仍未触发（磁铁缺失 / 极性反 / 传感器未接）：放弃，恢复上层目标。
            // 目标会从扫掠角跳回请求角，作废 latch 并清控制器历史，避免 SVA 前馈脉冲
            calibrationSweepDone = true;
            calibrationSweepActive = false;
            heldTargetTicks = Double.NaN;
            controller.reset();
            return requestedYaw;
        }
        calibrationSweepActive = true;
        double progress = elapsed / calibrationSweepSec;
        return -yawRange + progress * 2.0 * yawRange;
    }

    /**
     * 结束启动慢扫：init 回正已经处理过这次扫掠，之后不再用扫掠目标覆盖上层目标。
     * 由 {@code Turret.finishYawHoming()} 在 init 阶段结束后调用；不影响已完成的标定。
     */
    public void finishStartupSweep() {
        calibrationSweepDone = true;
        calibrationSweepActive = false;
    }

    /**
     * 磁标定：磁传感器确认"炮台就在预设 y 上"时，用 {@code x0 = 实际 y − 实际 x} 反解初始角并更新零位。
     *
     * <p><b>三类量</b>：目标 y（Turret 每帧下发，只用于算目标 x）、实际 y（人工预先测出的
     * 磁铁安装角 {@link #magnetYawRad}，只用于这里解 x0）、实际 x（编码器读数）。
     *
     * <p><b>数据流</b>：磁传感器硬件电平 → {@link MagnetSensor} 判定 → 结果写回
     * {@link RobotPosition}；预设 y 正常情况下从 RobotPosition 读取（Turret 写入的手测值），
     * 缺失时退回 {@link #magnetYawRad}。x0 的解算结果落到 {@link #yawZeroTicks}。
     *
     * <p><b>为什么用窗口均值</b>：磁铁检测区有宽度，进入端与离开端相对磁铁中心对称，
     * 取触发窗口内编码器读数的均值恰好抵消两端偏置；炮台停在检测区不动时均值收敛到当前读数，
     * 同样成立。窗口起点由"上一帧未匹配、本帧匹配"识别。
     *
     * <p><b>不会形成正反馈</b>：零位更新后目标 x 跟着 x 平移，闭环误差仍只等于"真实目标与
     * 磁铁角之差"，炮台不会因标定本身被越推越远。
     *
     * @param currentTicks 本帧采样到的编码器读数（模型中的实际 x）
     */
    private void updateMagnetCalibration(double currentTicks) {
        if (magnetSensor == null) {
            return;
        }
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        double presetYaw = (robotPosition != null)
                ? robotPosition.getTurretYawPreset() : Double.NaN;
        // 预设缺失（如只测炮台的 OpMode 没有 RobotPosition）时退回本类配置的实际 y：
        // 实际 y 是手动测出来的常量，不依赖上层是否运行过 update；目标 y 不参与这里的解算。
        if (!Double.isFinite(presetYaw)) {
            presetYaw = magnetYawRad;
        }

        boolean matched = magnetSensor.update(presetYaw, magnetYawRad);
        // 匹配结果回传给 RobotPosition，供上层/遥测读取（本类不保存第二份状态）
        if (robotPosition != null) {
            robotPosition.setMagnetYawMatched(matched);
        }

        if (matched) {
            if (!magnetWasMatched) {
                magnetWindowTicksSum = 0;
                magnetWindowFrames = 0;
            }
            magnetWindowTicksSum += currentTicks;
            magnetWindowFrames++;
            calibrateEncoderOffset(presetYaw, magnetWindowTicksSum / magnetWindowFrames);
        } else {
            magnetWindowTicksSum = 0;
            magnetWindowFrames = 0;
        }
        magnetWasMatched = matched;
    }

    /**
     * 把零位改写成"编码器读数为 meanTicks 时炮台正好在 presetYaw"。
     *
     * <p>由 {@code y = x + x0} 与 {@code x = (ticks − yawZeroTicks) / tickPerRad} 得
     * {@code yawZeroTicks = ticks − y · tickPerRad}，即 x0 的等价表示。
     * 零位一旦改变，tick↔yaw 映射整体平移，必须作废已下发目标（死区 latch），
     * 否则炮台会一直停在按旧零位算出的 tick 上、带着一个固定的角度偏差。
     *
     * @param presetYaw 预设 y（弧度）；非有限时不标定
     * @param meanTicks 触发窗口内的平均编码器读数
     */
    private void calibrateEncoderOffset(double presetYaw, double meanTicks) {
        if (!Double.isFinite(presetYaw) || Math.abs(tickPerRad) < 1e-9) {
            return;
        }
        yawZeroTicks = zeroTicksForYaw(meanTicks, presetYaw, tickPerRad);
        magnetCalibrated = true;
        heldTargetTicks = Double.NaN;
        // 零位跳变会让目标 tick 相对上一帧平移几十~几百 tick；PIDSVA 的参考速度取
        // (setpoint − previousSetpoint)/dt，不清历史会把这次跳变放大成 kV 前馈脉冲（可达满功率）。
        // reset() 清掉 previousSetpoint/积分，本帧只剩 P 项按新零位修正。
        controller.reset();
    }

    /**
     * 零位 = meanTicks − y · tickPerRad：由 {@code y = x + x0} 与
     * {@code x = (ticks − zero) / tickPerRad} 推出，等价于 {@code x0 = y − x}。
     * 抽成静态纯函数，便于单元测试（见 YawControllerCalibrationTest）。
     *
     * @param meanTicks 实测编码器读数（实际 x 的 tick 表示）
     * @param yaw       实际 y（弧度）
     * @param tickPerRad 每弧度 tick 数（含符号）
     * @return 零位（tick）
     */
    static double zeroTicksForYaw(double meanTicks, double yaw, double tickPerRad) {
        return meanTicks - yaw * tickPerRad;
    }

    /**
     * @return 初始角 x0（弧度）：{@code y = x + x0} 中上电时未知的那部分，
     *         由当前零位换算 {@code x0 = −yawZeroTicks / tickPerRad}；
     *         {@code tickPerRad} 未标定时返回 0
     */
    public double encoderOffsetRad() {
        if (Math.abs(tickPerRad) < 1e-9) {
            return 0.0;
        }
        return -yawZeroTicks / tickPerRad;
    }

    /**
     * 平转角零位是否可用于绝对瞄准/自动发射。
     *
     * <p><b>判据</b>：配置了磁传感器时，要求至少完成一次磁标定（{@link #magnetCalibrated}）；
     * 配置里没有磁传感器时视为可用——此时没有可等待的标定，零位沿用 {@link #yawZeroTicks}
     * （需人工回正），若一律判"未标定"会让机器人永远不能发射。
     *
     * <p>本接口只提供状态；自动发射的门控在 {@code Turret.update(...)} 内完成，
     * 手动路径不强制（RELATIVE 手动瞄准自洽），需要时由 OpMode 自行读取本接口。
     *
     * @return true = 零位可信（已标定，或没有磁传感器）
     */
    public boolean isYawCalibrated() {
        return magnetSensor == null || magnetCalibrated;
    }

    /** 停止平转（功率归零并复位控制器状态），不改变机械位置 */
    public void stop() {
        yawControl.stop();
        power = 0;
        onTarget = false;
        onTargetCount = 0;
        lastTicks = Double.NaN;
        cachedYawRate = 0;
        cachedSeamError = 0;
        // 死区用的已下发目标一并作废：下次 update() 重新用当帧请求值建立基准，
        // 否则 stop→重启后目标若与旧值相差不足死区，会被一直卡在旧目标上
        heldTargetTicks = Double.NaN;
        // 磁标定窗口一并作废（零位保留）：stop 期间不采样，残窗均值不能跨调用累加
        magnetWasMatched = false;
        magnetWindowTicksSum = 0;
        magnetWindowFrames = 0;
        calibrationSweepActive = false;
        // 同步清掉 RobotPosition 上的匹配标志：stop 后不再有 update 刷新它，
        // 否则停在磁铁上调用 stop() 会让该标志永久停在 true
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition != null) {
            robotPosition.setMagnetYawMatched(false);
        }
        controller.reset();
    }

    // ==================== 读取 ====================

    /** @return 最近一次 update() 采到的平转角（弧度，已扣除零位） */
    public double getCurrentYaw() {
        return YawControl.ticksToYaw(cachedTicks, encoderOffsetRad(), tickPerRad);
    }

    /**
     * 实时读取平转角（弧度，已扣除零位）：直接读编码器，不依赖本帧 {@code update()}。
     *
     * <p>用于手动模式首帧初始化。注意不要把它合并到 {@link #getCurrentYaw()}：后者读
     * 上一帧缓存，首次 {@code update()} 之前为 0，会把目标初始化成 0 导致炮台猛转。
     *
     * @return 实测平转角；{@code tickPerRad} 未标定（≈0）时返回 0
     */
    public double getMeasuredYaw() {
        return YawControl.ticksToYaw(
                yawControl.readEncoderTicks(), encoderOffsetRad(), tickPerRad);
    }

    /** @return 最近一次 update() 采到的编码器读数（tick） */
    public double getEncoderTicks() {
        return cachedTicks;
    }

    /** @return 最近一次下发的目标平转角（弧度，钳制后） */
    public double getTargetYaw() {
        return targetYaw;
    }

    /** @return 最近一次计算的到位标志 */
    public boolean isOnTarget() {
        return onTarget;
    }

    /** @return 最近一次 update() 的折返抑制残差（弧度）：保持旧目标时与真实期望方向的物理偏差，未抑制时为 0 */
    public double getSeamError() {
        return cachedSeamError;
    }

    /** @return 最近一次下发的功率 */
    public double getPower() {
        return power;
    }

    /** 输出遥测（只读 update() 缓存，调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        telemetry.addData("Yaw target (deg)", "%.1f", Math.toDegrees(targetYaw));
        telemetry.addData("Yaw current (deg)", "%.1f", Math.toDegrees(getCurrentYaw()));
        telemetry.addData("Yaw error (deg)", "%.1f", Math.toDegrees(targetYaw - getCurrentYaw()));
        telemetry.addData("Yaw rate (rad/s)", "%.2f", cachedYawRate);
        telemetry.addData("Yaw power", "%.3f", power);
        telemetry.addData("Yaw on target", onTarget);
        telemetry.addData("Yaw seam error (deg)", "%.1f", Math.toDegrees(cachedSeamError));
        telemetry.addData("Yaw ticks", "%.0f / %.0f", cachedTicks, cachedTargetTicks);
        telemetry.addData("Yaw zero ticks", "%.0f", yawZeroTicks);
        telemetry.addData("Yaw encoder offset x0 (deg)", "%.1f", Math.toDegrees(encoderOffsetRad()));
        telemetry.addData("Yaw magnet detected", magnetSensor != null && magnetSensor.isDetected());
        telemetry.addData("Yaw magnet raw", magnetSensor != null
                && magnetSensor.getHardware().getRawState());
        telemetry.addData("Yaw magnet matched", magnetSensor != null && magnetSensor.isMatched());
        telemetry.addData("Yaw magnet calibrated", magnetCalibrated);
        telemetry.addData("Yaw magnet window frames", magnetWindowFrames);
        telemetry.addData("Yaw calibrate sweep", calibrationSweepActive);
        telemetry.addData("Yaw calibrated", isYawCalibrated());
    }
}