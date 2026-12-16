package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Shooter;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Controllers.Turret.YawController;
import org.firstinspires.ftc.teamcode.OpModes.CompetitionOpmode.TeleOpMainBase;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.RoadRunner.Drawing;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AimGeometry;
import org.firstinspires.ftc.teamcode.utility.Shooter.InertiaEstimator;
import org.firstinspires.ftc.teamcode.utility.Time;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 瞄准线性回归模型的自动标定台。
 *
 * <p>操作手手动驾驶底盘、手动控制集球器与炮台，按不同射程/仰角/飞轮转速逐发打门；
 * 每次扳机释放（上升沿）自动记录「位姿 + 射程 + 指令/实际转速 + 仰角 + 瞄准偏差 + 是否已稳定」。
 *
 * <p><b>回归在程序外完成</b>：程序不做拟合，只把记录逐条打到 telemetry（可导出 CSV）；
 * 在 Excel/Python 中按 {@code speed² = speedSlope·range² + speedIntercept} 等模型拟合后，
 * 填入 {@code Shooter.BIG_PARAMS} / {@code SMALL_PARAMS} 的静态块。
 *
 * <p><b>模型试参（Dashboard）</b>：{@link #bigCotSlope} / {@link #bigCotIntercept} /
 * {@link #bigSpeedSlope} / {@link #bigSpeedIntercept}（小球为 {@code small*} 四个）首次运行时从
 * {@code Shooter} 当前标定值载入，运行中每帧写回 {@code Shooter}，改完立即影响 Y「自动参数」的解算；
 * OpMode 结束时恢复原始模型，避免试参值被后续比赛 OpMode 继承（Dashboard 上的改动值会保留）。
 *
 * <p><b>主控（gamepad1）</b>
 * <ul>
 *   <li>左摇杆 → 底盘平移；右摇杆 X → 底盘旋转</li>
 *   <li>LT / RT（按住） → 与 {@code FullTest} 相同的底盘瞄准：车头自动指向
 *       AudienceDown / AudienceUp 侧球门（按 {@link #teamColor} 取对应场地的球门）</li>
 *   <li>X（按下） → 切换有头/无头模式</li>
 *   <li>LB / RB → 集球器吃球 / 输出</li>
 *   <li>Start（按下） → 铲子抬起 / 放下切换（左右同时）</li>
 *   <li>A（按下） → 重新做 {@link #CALIB_DURATION_MS} 毫秒视觉均值校准并重置定位
 *       （与 {@code FullTest} 相同；无有效视觉帧时保持原位姿，不退回 ResetPose）</li>
 *   <li>B（按下） → 切换炮台：保持 0° ⇄ 指向球门</li>
 *   <li>Y（按下） → 切换「自动参数」：开启后每帧用 {@code Shooter.solve} 解出的仰角与转速
 *       驱动炮台（随射程实时刷新），忽略 Dashboard 的 pitch / targetSpeed 输入</li>
 *   <li>十字键 左 / 右 / 上（按下） → 瞄准模式：小球 / 大球 / 共同（BOTH）</li>
 * </ul>
 *
 * <p><b>飞轮与发射（不使用副控）</b>
 * <ul>
 *   <li>飞轮目标转速 → Dashboard 的 {@link #targetSpeedBig} / {@link #targetSpeedSmall} 直接输入
 *       (tick/s)，下发前按各自 {@code speedMax} 钳制（「自动参数」开启时由解算值接管）</li>
 *   <li>GP1 十字键下（{@code dpad_down}，按住） → 释放扳机（启动后需先松开一次才允许发射）；
 *       只释放当前瞄准模式允许的一侧：小球模式 → 小球、大球模式 → 大球、共同 → 两侧；
 *       每次上升沿记录对应发射器的样本</li>
 * </ul>
 * 炮台平转由 GP1 B 切换两种模式：<b>保持 0°</b>（相对车头朝正前方，默认）与
 * <b>指向球门</b>；指向球门时两个炮台各自指向自身到球门两端点的角平分线
 * （超出 {@link YawController#yawRange} 时钳制），瞄准模式只决定允许发射侧。
 * 送球联动与 {@code FullTest} 相同：扳机释放期间集球器强制 {@code setGiveBall()}，
 * 忽略一操的吃球/吐出；扳机复位后恢复 GP1 LB 吃球 &gt; RB 吐出 &gt; 均未按则停转。
 * <b>仰角可实时调节</b>：大球与小球的仰角舵机位置分别由 Dashboard 的 {@link #pitchBig} /
 * {@link #pitchSmall} 给定，<b>运行中修改立即生效</b>（校准阶段与打点主循环都用当前值；
 * 「自动参数」开启时由解算值覆盖）。
 * 记录样本时用现有插值模型（大球 M3 / 小球 M6，见 {@code Shooter.PitchInterpModel}）把
 * {@code pitchPos} 换算成物理仰角，同时记录仰角与其余切，供程序外拟合
 * {@code cot α = a·R + b} 与 {@code speed² = k·R² + n}。
 * <b>使用顺序</b>：先用 {@code PitchInterpCalibration} 标定 M3/M6，再运行本程序采样本。

 * <p><b>启动流程</b>：{@code waitForStart()} 之后先执行一次与 {@code FullTest} 完全相同的
 * 强制视觉均值校准——按 A 触发，采集 {@link #CALIB_DURATION_MS} 毫秒的 MT1 有效位姿并
 * 用均值覆盖当前定位；采样窗口内没有有效帧时提示重按 A，不进入打点主循环。
 *
 * <p><b>现场流程</b>：Dashboard → Logging → Start → 按 A 做视觉校准 → 打点 → Stop → 导出 CSV；
 * 在程序外拟合后把系数填回 {@code Shooter} 静态块，再用 Y「自动参数」在现场验证解算结果。
 *
 * <p><b>定位可视化</b>：主循环每帧向 Dashboard 的 Field 视图发送一个位姿包，画出当前融合位姿
 * （{@link RobotPosition#getPose2d()} 半径 9 in 的圆 + 朝向箭头），用于核对标定过程中机器人
 * 是否确实停在预期位置；校准期间（A 采样窗口）不绘制。
 *
 * <p><b>飞轮惯量在线估计</b>：主循环每帧把两个飞轮的转速/占空比/母线电压/目标转速喂给
 * {@link InertiaEstimator}（只读，不改控制行为），在两炮台 {@code setTelemetry()} 之后
 * 输出 {@code --- Flywheel inertia (online) ---} 段。打点过程中每次发射后的「掉速 → 满占空比
 * 回升」自动成为辨识样本，<b>不需要额外做阶跃实验</b>。判读方式见 {@link #emitInertia()}。
 */
@Config
@TeleOp(name = "AimModelCalibration", group = "Tuning")
public class AimModelCalibrationTuner extends LinearOpMode {

    // ==================== Dashboard 可调参数 ====================

    /** 球门与定位 pipeline 使用的颜色；<b>改动后需重新 Init</b>（Chassis 在 init 阶段读取） */
    public static TeamColor teamColor = TeamColor.RED;

    /**
     * 大球仰角（俯仰舵机位置 [0,1]），Dashboard 实时输入：运行中修改立即生效。
     * 下发前钳到 [0,1]；小球用 {@link #pitchSmall} 独立设定。
     */
    public static double pitchBig = 0.5;

    /** 小球仰角（俯仰舵机位置 [0,1]），语义同 {@link #pitchBig} */
    public static double pitchSmall = 0.5;

    /** 视觉校准采样时长（毫秒），GP1.X 触发 */
    public static int CALIB_DURATION_MS = 2000;

    /** 校准前手动平转：GP1 左摇杆 X 满偏对应的角速度（度/秒），与 FullTest 一致 */
    public static double maxYawRateDegPerSec = 120.0;

    /**
     * 校准阶段主循环周期（毫秒）。校准循环里每帧都会 {@code RobotPosition.update()}
     * （读 Limelight）、下发底盘/炮台零指令并 {@code telemetry.update()}；不节流时
     * 会以 CPU 满载速率运行，可能压垮 Limelight 的 USB/网络轮询导致视觉冻结。
     * 20 ms≈50 Hz 足够，且显著降低总线压力。
     */
    private static final int LOOP_PERIOD_MS = 20;

    /**
     * 大球飞轮「手动覆盖」目标转速 (tick/s)，Dashboard 输入。
     * 仅当该值相对上一帧发生变化时才覆盖实际下发值（见 {@link #appliedSpeedBig}）。
     */
    public static int targetSpeedBig = 0;
    /** 小球飞轮「手动覆盖」目标转速 (tick/s)，Dashboard 输入，语义同大球。 */
    public static int targetSpeedSmall = 0;

    /**
     * 实际下发给飞轮的转速（运行时状态，非 Dashboard 输入，仅「自动参数」关闭时使用）。
     *
     * <p>与 {@link #targetSpeedBig} 解耦的原因：{@code @Config} 字段若在运行期被程序写入，
     * 会与 Dashboard 的配置快照形成双向同步冲突（写入被回退、之后手动改也失效）。
     * 因此这里只承接 Dashboard 输入按差值检测后的同步结果；「自动参数」开启时由模型解算值直接下发。
     */
    private int appliedSpeedBig = 0;
    private int appliedSpeedSmall = 0;
    /** 上一帧看到的 Dashboard 输入值，用于检测手动改动（差值触发，避免与程序写入互相覆盖） */
    private int lastSeenTargetSpeedBig = 0;
    private int lastSeenTargetSpeedSmall = 0;

    // ---- 自瞄模型系数（Dashboard 可调，运行期覆盖 Shooter 模型，用于现场试参）----
    // 首次运行时从 Shooter.BIG_PARAMS / SMALL_PARAMS 当前标定值载入，
    // 之后保留 Dashboard 上的改动（同进程内重启 OpMode 不会被重置）。

    /** 大球 M1：cot α = a·R + b 的斜率 a (1/in) */
    public static double bigCotSlope;
    /** 大球 M1：截距 b（无量纲） */
    public static double bigCotIntercept;
    /** 大球 M2：s² = k·R² + n 的斜率 k ((tick/s)²/in²) */
    public static double bigSpeedSlope;
    /** 大球 M2：截距 n ((tick/s)²) */
    public static double bigSpeedIntercept;

    /** 小球 M4：cot α = a·R + b 的斜率 a (1/in) */
    public static double smallCotSlope;
    /** 小球 M4：截距 b（无量纲） */
    public static double smallCotIntercept;
    /** 小球 M5：s² = k·R² + n 的斜率 k ((tick/s)²/in²) */
    public static double smallSpeedSlope;
    /** 小球 M5：截距 n ((tick/s)²) */
    public static double smallSpeedIntercept;

    /** 模型字段是否已从 Shooter 载入过（静态字段跨 OpMode 重启保留） */
    private static boolean modelSeeded = false;

    /** 每个发射器保留的最大样本数（超出丢最旧） */
    public static int maxShotsKept = 60;

    // ==================== 部件 ====================

    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /**
     * 飞轮惯量在线估计（大球、小球各一个）。
     *
     * <p>打点过程中每一次「扳机释放 → 飞轮被球拖住 → 占空比顶到 1.0 加速回升」，
     * 本身就是一次免费的大信号阶跃实验，够估计器反算惯量。这里只是把
     * {@code Shooter} 本来就在用的四个量喂进去，不额外占用传感器、不加采样，
     * 也不改变任何控制行为（估计器只读不写）。
     *
     * <p>原理与实测精度见 {@code doc/自适应PI可行性_在线惯量辨识_2026-12-04.md}。
     */
    private final InertiaEstimator inertiaBig = new InertiaEstimator();
    private final InertiaEstimator inertiaSmall = new InertiaEstimator();

    /** 喂给估计器的时间戳基准（第一个有效帧的时刻），避免 {@code Time.seconds()} 数值过大 */
    private double estT0 = Double.NaN;

    // ==================== 运行时状态 ====================

    private final List<ShotSample> shotsBig = new ArrayList<>();
    private final List<ShotSample> shotsSmall = new ArrayList<>();

    private boolean lastTriggerBig = false;
    private boolean lastTriggerSmall = false;
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;
    /** GP1 十字键各方向的上一帧状态，用于上升沿（左/右/上：瞄准模式） */
    private boolean lastDpadRight = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadLeft = false;
    /** 炮台模式：false = 保持相对车头 0°，true = 指向球门 */
    private boolean turretAimAtGoal = false;
    /** 瞄准模式：小球 / 大球 / 共同（决定允许发射侧；两炮台始终各自指向自身平分线） */
    private TeleOpMainBase.AimMode aimMode = TeleOpMainBase.AimMode.BOTH;
    /** 「自动参数」：开启后每帧用 Shooter 解算的仰角与转速驱动炮台，忽略 Dashboard 发射参数 */
    private boolean autoParams = false;

    /** 扳机"已武装"：启动后必须先松开 GP1.dpad_down 再按下，才允许发射 */
    private boolean fireArmed = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ActionRunner actionRunner = new ActionRunner();
        // 初始位姿是视觉校准失败/未采到有效帧时的回退值：上电时请把车放在 ResetPose 位置
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, resetPose());
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
        sweeper.setStop();
        sweeper.update();
        turretBig.stop();
        turretSmall.stop();

        // 把 Shooter 当前模型载入 Dashboard 字段（首次运行），随后每帧写回，支持运行期试参
        seedModelFieldsFromShooter();
        snapshotModel();
        // 标定程序要求"手动改多少就下发多少"：记录并接管 Shooter 的转速死区（见 setSpeedDeadbandEnabled）
        captureSpeedDeadband();

        telemetry.addLine("AimModelCalibration: team=" + teamColor);
        telemetry.addLine("A (after start): forced 2 s vision calibration");
        telemetry.addLine("GP1: drive | LB/RB eat/output | A vision reset | X head/no-head | B turret 0deg/goal | Y auto params");
        telemetry.addLine("GP1 dpad_down (hold): fire allowed side(s) (forces feed)");
        telemetry.addLine("GP1 dpad left/right/up: aim mode SMALL / BIG / BOTH");
        telemetry.addLine("Pre-calibration: GP1 left stick X rotates turret (hold = stay)");
        telemetry.addLine("Press A: calibrate pose AND zero turret at current position");
        telemetry.addLine("Dashboard: pitchBig/pitchSmall + targetSpeedBig/Small (ignored when auto params ON)");
        telemetry.update();

        waitForStart();

        // ==== 强制视觉均值校准（与 FullTest 启动逻辑相同）====
        Pose2d calibratedPose = calibrateViaVision();
        RobotPosition.getInstance().ResetPoseTo(calibratedPose);

        // 校准结束时若 A 仍被按住，需等其松开，避免主循环的 A 上升沿立刻再次触发视觉复位
        while (opModeIsActive() && gamepad1.a) {
            idle();
        }

        // 初始化实际下发转速：以 Dashboard 当前输入为初值，之后靠差值检测手动改动
        appliedSpeedBig = clamp(targetSpeedBig, 0, Shooter.BIG_PARAMS.flywheel.speedMax);
        appliedSpeedSmall = clamp(targetSpeedSmall, 0, Shooter.SMALL_PARAMS.flywheel.speedMax);
        lastSeenTargetSpeedBig = targetSpeedBig;
        lastSeenTargetSpeedSmall = targetSpeedSmall;

        while (opModeIsActive()) {
            // ---- 定位（单帧推进点）----
            Pose2d pose = RobotPosition.getInstance().update();

            // ---- 自瞄模型系数：Dashboard 改动本帧即生效（Y 自动参数的解算直接用到）----
            applyModelOverrides();

            // ---- 底盘：与 FullTest 相同的「按住扳机指向球门」瞄准，否则纯手动 ----
            // GP1 LT/RT 按住时车头自动指向该侧球门（down / up），平移量仍取左摇杆
            Pose2d downGoal = teamColor == TeamColor.BLUE
                    ? HypParams.BlueAudienceDown : HypParams.RedAudienceDown;
            Pose2d upGoal = teamColor == TeamColor.BLUE
                    ? HypParams.BlueAudienceUp : HypParams.RedAudienceUp;
            if (gamepad1.left_trigger > 0.5) {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, downGoal);
            } else if (gamepad1.right_trigger > 0.5) {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, upGoal);
            } else {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
            }
            // ---- 主控功能键（均为上升沿）：X 有头/无头、A 视觉复位、B 炮台 0°/瞄准、Y 自动参数 ----
            if (gamepad1.x && !lastX) {
                chassis.exchangeUseNoHeadMode();
            }
            if (gamepad1.a && !lastA) {
                // 与 FullTest 相同：采集 CALIB_DURATION_MS 的视觉均值覆盖当前定位；
                // 无有效视觉帧时保持原位姿（不退回 ResetPose）
                Pose2d calibrated = sampleVisionMean();
                if (calibrated != null) {
                    RobotPosition.getInstance().ResetPoseTo(calibrated);
                }
            }
            if (gamepad1.b && !lastB) {
                turretAimAtGoal = !turretAimAtGoal;
            }
            if (gamepad1.y && !lastY) {
                autoParams = !autoParams;
            }

            // ---- 十字键 左 / 右 / 上：瞄准模式 小球 / 大球 / 共同 ----
            if (gamepad1.dpad_left && !lastDpadLeft) {
                aimMode = TeleOpMainBase.AimMode.SMALL;
                fireArmed = false;   // 切换发射侧后必须重新武装，避免瞬间开扳机
            }
            if (gamepad1.dpad_right && !lastDpadRight) {
                aimMode = TeleOpMainBase.AimMode.BIG;
                fireArmed = false;
            }
            if (gamepad1.dpad_up && !lastDpadUp) {
                aimMode = TeleOpMainBase.AimMode.BOTH;
                fireArmed = false;
            }
            lastDpadLeft = gamepad1.dpad_left;
            lastDpadRight = gamepad1.dpad_right;
            lastDpadUp = gamepad1.dpad_up;

            // ---- 发射参数：自动参数开启时由模型解算接管，否则用 Dashboard 输入 ----
            Pose2d goal = goalPose();
            int speedBig;
            int speedSmall;
            double pitchCmdBig;
            double pitchCmdSmall;
            // ---- 转速死区：自动参数保留（抑制解算抖动），手动参数置 0（改多少下发多少）----
            setSpeedDeadbandEnabled(autoParams);
            if (autoParams) {
                Shooter.ShotSolution solBig = turretBig.getShooter().solve(pose, goal, Turret.RelPosBig);
                Shooter.ShotSolution solSmall = turretSmall.getShooter().solve(pose, goal, Turret.RelPosSmall);
                speedBig = solBig.speed;
                speedSmall = solSmall.speed;
                pitchCmdBig = solBig.pitch;
                pitchCmdSmall = solSmall.pitch;
            } else {
                // Dashboard 手动改动 → 覆盖实际下发值（差值检测）
                if (targetSpeedBig != lastSeenTargetSpeedBig) {
                    appliedSpeedBig = clamp(targetSpeedBig, 0, Shooter.BIG_PARAMS.flywheel.speedMax);
                    lastSeenTargetSpeedBig = targetSpeedBig;
                }
                if (targetSpeedSmall != lastSeenTargetSpeedSmall) {
                    appliedSpeedSmall = clamp(targetSpeedSmall, 0, Shooter.SMALL_PARAMS.flywheel.speedMax);
                    lastSeenTargetSpeedSmall = targetSpeedSmall;
                }
                speedBig = appliedSpeedBig;
                speedSmall = appliedSpeedSmall;
                pitchCmdBig = clamp01(pitchBig);
                pitchCmdSmall = clamp01(pitchSmall);
            }

            // ---- 炮台平转目标：保持 0° 或每侧各自指向自身平分线 ----
            double turretYawBig = turretAimAtGoal ? aimYawAtGoal(pose, true) : 0.0;
            double turretYawSmall = turretAimAtGoal ? aimYawAtGoal(pose, false) : 0.0;

            // ---- 下发炮台目标：GP1.dpad_down 松开过一次才武装；只释放瞄准模式允许的一侧 ----
            if (!gamepad1.dpad_down) {
                fireArmed = true;
            }
            boolean fireKey = gamepad1.dpad_down && fireArmed;
            boolean triggerBig = fireKey && aimMode != TeleOpMainBase.AimMode.SMALL;
            boolean triggerSmall = fireKey && aimMode != TeleOpMainBase.AimMode.BIG;
            // 开放环下发平转目标（测试重载）：yaw 已在 aimYawAtGoal 内按 yawRange 钳制；
            // 仰角与转速由「自动参数」或 Dashboard 输入决定，每帧实时生效
            turretBig.update(turretYawBig, pitchCmdBig, speedBig, triggerBig);
            turretSmall.update(turretYawSmall, pitchCmdSmall, speedSmall, triggerSmall);

            // ---- 飞轮惯量在线估计：喂控制器本来就在用的四个量，只读不写 ----
            // Turret.update 刚刚推进过两个 Shooter，此刻读到的转速/占空比是同一帧的。
            double now = Time.seconds();
            if (Double.isNaN(estT0)) {
                estT0 = now;
            }
            double estT = now - estT0;
            Shooter bigShooter = turretBig.getShooter();
            Shooter smallShooter = turretSmall.getShooter();
            inertiaBig.update(estT, bigShooter.getVelocity(), bigShooter.getPower(),
                    bigShooter.getBusVoltage(), bigShooter.getCalculator().isSettled(),
                    bigShooter.getTargetSpeed());
            inertiaSmall.update(estT, smallShooter.getVelocity(), smallShooter.getPower(),
                    smallShooter.getBusVoltage(), smallShooter.getCalculator().isSettled(),
                    smallShooter.getTargetSpeed());

            // ---- 送球联动：任一扳机释放 → 强制供球，其余时间由 GP1 LB/RB 控制（与 FullTest 一致）----
            // Start：切换铲子抬/放（当前为抬起则放下，否则抬起）；位置在 sweeper.update() 内下发
            if (gamepad1.startWasPressed()) {
                if (sweeper.isShovelUp()) {
                    sweeper.setShovelDown();
                } else {
                    sweeper.setShovelUp();
                }
            }
            if (triggerBig || triggerSmall) {
                sweeper.setGiveBall();
            } else if (gamepad1.left_bumper) {
                sweeper.setEat();
            } else if (gamepad1.right_bumper) {
                sweeper.setOutput();
            } else {
                sweeper.setStop();
            }
            sweeper.update();

            // ---- 扳机上升沿：记一发 ----
            if (triggerBig && !lastTriggerBig) {
                recordShot(true, pose);
            }
            if (triggerSmall && !lastTriggerSmall) {
                recordShot(false, pose);
            }
            lastTriggerBig = triggerBig;
            lastTriggerSmall = triggerSmall;

            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastY = gamepad1.y;
            lastX = gamepad1.x;

            // ---- 遥测：运行状态 + 已记录的发射参数（回归在程序外完成）----
            telemetry.addLine("--- AimModelCalibration (team " + teamColor + ") ---");
            emitStatus(pose);
            emitAllShots();
            turretBig.setTelemetry();
            turretSmall.setTelemetry();
            emitInertia();
            telemetry.update();

            // ---- 定位可视化：Dashboard → Field 视图叠加当前融合位姿（含朝向箭头）----
            // ---- Dashboard 图形：场地球门 + 当前位姿 ----
            TelemetryPacket packet = new TelemetryPacket();

            // 球门目标点（橙色圆圈 + 圆点），与 ChassisTesterRed 同一画法
            packet.fieldOverlay().setStroke("#FF9800");
            packet.fieldOverlay().setFill("#FF9800");
            packet.fieldOverlay().setStrokeWidth(2);
            strokeGoal(packet, teamGoal(true));
            strokeGoal(packet, teamGoal(false));

            // 当前位姿（蓝色 = 融合位姿，即遥测 Pose / 射程来源）
            packet.fieldOverlay().setStroke("#3F51B5");
            Drawing.drawRobot(packet.fieldOverlay(), pose);

            // 视觉位姿（绿色 = MT1 原始解算）；与 EKF 门控同口径，MIDDLE / 对侧 TAG 帧不画
            MT1Localizer mt1Draw = RobotPosition.getInstance().getFusionLocalizer().getMT1();
            if (mt1Draw.isValid() && mt1Draw.isHiveEstimated() && !mt1Draw.isEkfUpdateRejected()) {
                packet.fieldOverlay().setStroke("#4CAF50");
                Drawing.drawRobot(packet.fieldOverlay(), mt1Draw.getPose());
            }
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }

        // ---- 结束：恢复 Shooter 原始模型，停硬件，最后再打一次完整发射记录（供导出/抄录）----
        restoreModel();
        chassis.stop();
        chassis.update(0, 0, 0);
        turretBig.stop();
        turretSmall.stop();
        telemetry.addLine("========== FINAL ==========");
        emitAllShots();
        turretBig.setTelemetry();
        turretSmall.setTelemetry();
        telemetry.update();
    }

    // ==================== 样本采集 ====================

    /** 单发样本：发射瞬间的位姿、射程与发射参数 */
    private static final class ShotSample {
        final long timeMs;
        final double range;
        final int targetSpeed;
        final double actualSpeed;
        final double pitch;
        /** 由现有插值模型换算的物理仰角 (deg)；模型未标定时为 NaN */
        final double pitchDeg;
        /** 仰角余切 cot(pitchDeg)；模型未标定时为 NaN */
        final double cotPitch;
        final double aimErrorDeg;
        final boolean ready;
        final double busV;

        ShotSample(long timeMs, double range, int targetSpeed, double actualSpeed,
                   double pitch, double pitchDeg, double cotPitch,
                   double aimErrorDeg, boolean ready, double busV) {
            this.timeMs = timeMs;
            this.range = range;
            this.targetSpeed = targetSpeed;
            this.actualSpeed = actualSpeed;
            this.pitch = pitch;
            this.pitchDeg = pitchDeg;
            this.cotPitch = cotPitch;
            this.aimErrorDeg = aimErrorDeg;
            this.ready = ready;
            this.busV = busV;
        }
    }

    private void recordShot(boolean big, Pose2d pose) {
        Pose2d goal = goalPose();
        Vector2D shooterPos = shooterPosition(big, pose);
        double range = Vector2D.getDistance(
                shooterPos, new Vector2D(goal.position.x, goal.position.y));
        if (!(range > 0 && range <= 200)) {
            return;
        }

        Shooter shooter = big ? turretBig.getShooter() : turretSmall.getShooter();
        double turretYaw = (big ? turretBig : turretSmall).yawController.getCurrentYaw();
        double bearing = Math.atan2(goal.position.y - shooterPos.getY(),
                goal.position.x - shooterPos.getX());
        double aimErrorDeg = Math.toDegrees(Vector2D.normalizeAngle(
                bearing - (pose.heading.toDouble() + turretYaw)));

        double pitchPos = shooter.getTargetPitch();
        // 直接复用该球现有插值模型（大球 M3 / 小球 M6）把舵机位置换算成物理仰角
        double pitchDeg = shooter.getParams().pitchInterp.alphaDegForPos(pitchPos);
        double cotPitch = Double.isFinite(pitchDeg)
                ? 1.0 / Math.tan(Math.toRadians(pitchDeg)) : Double.NaN;

        ShotSample sample = new ShotSample(
                System.currentTimeMillis(),
                range,
                shooter.getTargetSpeed(),
                shooter.getVelocity(),
                pitchPos,
                pitchDeg,
                cotPitch,
                aimErrorDeg,
                shooter.isReady(),
                shooter.getBusVoltage());

        List<ShotSample> list = big ? shotsBig : shotsSmall;
        list.add(sample);
        while (list.size() > maxShotsKept) {
            list.remove(0);
        }
    }

    /** @return 发射器中心（车体系靠 {@code RelPos} 偏置，按航向旋到场地系） */
    private static Vector2D shooterPosition(boolean big, Pose2d pose) {
        Vector2D rel = big ? Turret.RelPosBig : Turret.RelPosSmall;
        Vector2D rotated = Vector2D.rotate(rel, pose.heading.toDouble());
        return new Vector2D(pose.position.x + rotated.getX(),
                pose.position.y + rotated.getY());
    }

    /** @return 发射器到球门的实时距离 (in)，与 {@link #recordShot} 写入样本的 range 同口径 */
    private static double rangeToGoal(boolean big, Pose2d pose, Pose2d goal) {
        return Vector2D.getDistance(shooterPosition(big, pose),
                new Vector2D(goal.position.x, goal.position.y));
    }

    // ==================== 自瞄模型系数（Dashboard 可调） ====================

    /**
     * 首次运行时把 {@code Shooter} 当前的标定模型载入 Dashboard 字段。
     * 之后（同一进程内重开 OpMode）不再覆盖，保留操作手在 Dashboard 上的试参值。
     */
    private static void seedModelFieldsFromShooter() {
        if (modelSeeded) {
            return;
        }
        bigCotSlope = Shooter.BIG_PARAMS.pitchCot.cotSlope;
        bigCotIntercept = Shooter.BIG_PARAMS.pitchCot.cotIntercept;
        bigSpeedSlope = Shooter.BIG_PARAMS.speedModel.speedSlope;
        bigSpeedIntercept = Shooter.BIG_PARAMS.speedModel.speedIntercept;
        smallCotSlope = Shooter.SMALL_PARAMS.pitchCot.cotSlope;
        smallCotIntercept = Shooter.SMALL_PARAMS.pitchCot.cotIntercept;
        smallSpeedSlope = Shooter.SMALL_PARAMS.speedModel.speedSlope;
        smallSpeedIntercept = Shooter.SMALL_PARAMS.speedModel.speedIntercept;
        modelSeeded = true;
    }

    /**
     * 每帧把 Dashboard 的模型系数写回 {@code Shooter}，使 {@code solve()} 立即使用新系数。
     * 只改回归系数，不动射程区间、插值表与飞轮闭环参数。
     */
    private static void applyModelOverrides() {
        Shooter.BIG_PARAMS.pitchCot.cotSlope = bigCotSlope;
        Shooter.BIG_PARAMS.pitchCot.cotIntercept = bigCotIntercept;
        Shooter.BIG_PARAMS.speedModel.speedSlope = bigSpeedSlope;
        Shooter.BIG_PARAMS.speedModel.speedIntercept = bigSpeedIntercept;
        Shooter.SMALL_PARAMS.pitchCot.cotSlope = smallCotSlope;
        Shooter.SMALL_PARAMS.pitchCot.cotIntercept = smallCotIntercept;
        Shooter.SMALL_PARAMS.speedModel.speedSlope = smallSpeedSlope;
        Shooter.SMALL_PARAMS.speedModel.speedIntercept = smallSpeedIntercept;
    }

    /** Shooter 原始模型快照；OpMode 结束时恢复，避免试参值被后续比赛 OpMode 继承 */
    private double[] savedModel;

    /** Shooter 转速死区原始值；本程序按参数来源切换（手动 0 / 自动原值），结束时恢复 */
    private int savedBigSpeedDeadband;
    private int savedSmallSpeedDeadband;

    /** 记录 Shooter 转速死区原始值（必须在首次调用 {@link #setSpeedDeadbandEnabled} 前执行） */
    private void captureSpeedDeadband() {
        savedBigSpeedDeadband = Shooter.BIG_PARAMS.speedDeadband;
        savedSmallSpeedDeadband = Shooter.SMALL_PARAMS.speedDeadband;
    }

    /**
     * 按当前参数来源设置两个发射器的转速死区 {@code Shooter.Params#speedDeadband}。
     *
     * <p>{@code Shooter.updateMechanisms} 里"新目标与当前目标之差小于死区就不刷新"的判据
     * 是为自动瞄准的逐帧抖动设计的：自动参数模式下解算转速逐帧微抖，必须保留原始死区，
     * 否则飞轮稳态判据被反复清零、永远不 ready；
     * 而手动参数模式下标定要求精确下发，死区会静默丢弃小于 20 tick/s 的 Dashboard 改动
     * （表现为"改了不生效"），故置 0。
     */
    private void setSpeedDeadbandEnabled(boolean autoParamsOn) {
        Shooter.BIG_PARAMS.speedDeadband = autoParamsOn ? savedBigSpeedDeadband : 0;
        Shooter.SMALL_PARAMS.speedDeadband = autoParamsOn ? savedSmallSpeedDeadband : 0;
    }

    private void snapshotModel() {
        savedModel = new double[]{
                Shooter.BIG_PARAMS.pitchCot.cotSlope,
                Shooter.BIG_PARAMS.pitchCot.cotIntercept,
                Shooter.BIG_PARAMS.speedModel.speedSlope,
                Shooter.BIG_PARAMS.speedModel.speedIntercept,
                Shooter.SMALL_PARAMS.pitchCot.cotSlope,
                Shooter.SMALL_PARAMS.pitchCot.cotIntercept,
                Shooter.SMALL_PARAMS.speedModel.speedSlope,
                Shooter.SMALL_PARAMS.speedModel.speedIntercept};
    }

    private void restoreModel() {
        if (savedModel == null) {
            return;
        }
        Shooter.BIG_PARAMS.pitchCot.cotSlope = savedModel[0];
        Shooter.BIG_PARAMS.pitchCot.cotIntercept = savedModel[1];
        Shooter.BIG_PARAMS.speedModel.speedSlope = savedModel[2];
        Shooter.BIG_PARAMS.speedModel.speedIntercept = savedModel[3];
        Shooter.SMALL_PARAMS.pitchCot.cotSlope = savedModel[4];
        Shooter.SMALL_PARAMS.pitchCot.cotIntercept = savedModel[5];
        Shooter.SMALL_PARAMS.speedModel.speedSlope = savedModel[6];
        Shooter.SMALL_PARAMS.speedModel.speedIntercept = savedModel[7];
        Shooter.BIG_PARAMS.speedDeadband = savedBigSpeedDeadband;
        Shooter.SMALL_PARAMS.speedDeadband = savedSmallSpeedDeadband;
    }

    /** 绘制球门目标点标记（橙色圆圈 + 圆点），与 {@code ChassisTesterRed} 同一画法 */
    private Pose2d goalPose() {
        return RobotPosition.getInstance().getGoalPose();
    }

    /**
     * 单个炮台「指向球门」时的目标平转角（车体相对，逆时针为正）：
     * 恒取该炮台到球门两端点的角平分线方位（与自动瞄准同口径）；
     * 瞄准模式只决定哪一侧允许发射，不改变平转目标。
     * 结果按 {@link YawController#yawRange} 钳制。
     *
     * @param big true = 大球炮台，false = 小球炮台
     */
    private double aimYawAtGoal(Pose2d pose, boolean big) {
        Pose2d goal = goalPose();
        if (pose == null || goal == null) {
            return 0.0;
        }
        Vector2D relPos = big ? Turret.RelPosBig : Turret.RelPosSmall;
        double yaw = AimGeometry.bisectorToGoalYaw(pose,
                AimGeometry.shooterGroundPos(pose, relPos), goal,
                HypParams.GoalHalfWidthIn, new Vector2D(0, 0));
        if (!Double.isFinite(yaw)) {
            yaw = AimGeometry.bodyYawToGoal(pose, goal, relPos);
        }
        if (!Double.isFinite(yaw)) {
            return 0.0;
        }
        double range = YawController.yawRange;
        return Math.max(-range, Math.min(range, yaw));
    }

    /** @return 按队色取球门：{@code down=true} 为 AudienceDown 侧，否则 AudienceUp 侧 */
    private static Pose2d teamGoal(boolean down) {
        if (teamColor == TeamColor.BLUE) {
            return down ? HypParams.BlueAudienceDown : HypParams.BlueAudienceUp;
        }
        return down ? HypParams.RedAudienceDown : HypParams.RedAudienceUp;
    }

    /** 绘制球门目标点标记（橙色圆圈 + 圆点），与 {@code ChassisTesterRed} 同一画法 */
    private static void strokeGoal(TelemetryPacket packet, Pose2d goal) {
        packet.fieldOverlay().strokeCircle(goal.position.x, goal.position.y, 3);
        packet.fieldOverlay().fillCircle(goal.position.x, goal.position.y, 1);
    }

    private Pose2d resetPose() {
        return teamColor == TeamColor.RED ? HypParams.ResetPoseRed : HypParams.ResetPoseBlue;
    }

    // ==================== 遥测 ====================

    private void emitStatus(Pose2d pose) {
        // ---- 定位与视觉结果 ----
        telemetry.addData("Pose", "%.1f, %.1f, %.1f deg",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
        MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
        boolean visionOk = mt1.isValid() && mt1.isHiveEstimated() && !mt1.isEkfUpdateRejected();
        if (visionOk) {
            Pose2d v = mt1.getPose();
            telemetry.addData("Vision pose", "%.1f, %.1f, %.1f deg",
                    v.position.x, v.position.y, Math.toDegrees(v.heading.toDouble()));
        } else {
            telemetry.addData("Vision pose", "n/a");
        }
        telemetry.addData("Vision hive / EKF", "%s / %s",
                mt1.getHiveState(), visionOk ? "accepted" : "rejected");

        // ---- 炮台模式 ----
        telemetry.addData("Turret aim", turretAimAtGoal ? "GOAL" : "0 deg");
        telemetry.addData("Aim mode", aimMode);
        telemetry.addData("Params source", autoParams ? "AUTO (solve)" : "PANEL (Dashboard)");

        // ---- 两路发射器：速度 / 功率 / 仰角 / 发射距离 ----
        Pose2d goal = goalPose();
        emitShooter("shooterBig", turretBig.getShooter(), true, pose, goal);
        emitShooter("shooterSmall", turretSmall.getShooter(), false, pose, goal);

        // ---- 实际下发转速（「自动参数」关闭时为 Dashboard 输入同步值，开启时为解算值）----
        telemetry.addData("Applied speed B/S (tick/s)", "%d / %d",
                turretBig.getShooter().getTargetSpeed(), turretSmall.getShooter().getTargetSpeed());

        // ---- 已记录样本数 ----
        telemetry.addData("Shots big", shotsBig.size());
        telemetry.addData("Shots small", shotsSmall.size());
    }

    /**
     * 单个发射器的实时状态。
     *
     * <p>俯仰舵机没有位置反馈（见 {@code Shooter} 类注释），故原始量与「仰角」栏显示的是
     * <b>目标舵机位置</b>；物理仰角与余切由该球现有插值模型（M3/M6）换算，模型未标定时显示 n/a。
     */
    private void emitShooter(String tag, Shooter shooter, boolean big, Pose2d pose, Pose2d goal) {
        telemetry.addData(tag + " power / ready", "%.2f / %s",
                shooter.getPower(), shooter.isReady() ? "RDY" : "-");
        telemetry.addData(tag + " speed target (tick/s)", shooter.getTargetSpeed());
        telemetry.addData(tag + " speed current (tick/s)", "%.0f", shooter.getVelocity());
        telemetry.addData(tag + " pitchPos", "%.3f", shooter.getTargetPitch());
        double pitchDeg = shooter.getParams().pitchInterp
                .alphaDegForPos(shooter.getTargetPitch());
        telemetry.addData(tag + " pitchDeg / cot",
                Double.isFinite(pitchDeg)
                        ? String.format(Locale.US, "%.1f / %.3f", pitchDeg,
                        1.0 / Math.tan(Math.toRadians(pitchDeg)))
                        : "n/a (interp model not calibrated)");
        telemetry.addData(tag + " range", "%.1f", rangeToGoal(big, pose, goal));
    }

    /**
     * 输出飞轮惯量在线估计（大球 / 小球各一行 + 一行趋势提示）。
     *
     * <p>数据来源只有四个量：编码器转速 {@code getVelocity()}、占空比 {@code getPower()}、
     * 母线电压 {@code getBusVoltage()}、目标转速 {@code getTargetSpeed()}。打点过程中
     * 每次发射后的「掉速 → 满占空比回升」自动成为辨识样本，不需要额外做阶跃实验。
     *
     * <p>判读：{@code J/Jref} 是与标定基准（{@code InertiaEstimator.gRef}）的比值，
     * 换飞轮后它应当按质量/半径的变化而变；{@code tau_p} 是同一份数据算出的对象时间常数，
     * 它与惯量严格成正比，可用来交叉验证。{@code n} 是累计成功求解次数，{@code cf} 是置信度。
     * 无解时显示 {@code lastReject} 的原因，便于判断是「还没打够」还是「数据不合规」。
     */
    private void emitInertia() {
        telemetry.addLine("--- Flywheel inertia (online) ---");
        emitInertiaLine("big", inertiaBig);
        emitInertiaLine("small", inertiaSmall);
    }

    private void emitInertiaLine(String tag, InertiaEstimator est) {
        if (est.hasResult) {
            telemetry.addData(tag + " J/Jref / tau_p(s)", "%.3f / %.3f", est.jRel, est.tauP);
            telemetry.addData(tag + " J abs (kgm2) / n", "%.3e / %d", est.jAbs, est.okCount);
            telemetry.addData(tag + " G / a1 / Kd", "%.1f / %.3f / %.0f", est.gainG, est.a1, est.kd);
            telemetry.addData(tag + " R2 / conf", "%.4f / %.2f", est.r2, est.confidence);
            // route：coastPair(有滑行段，对预热漂移免疫) / physics(单段退化时的 β 约束解) /
            // segStat(两点比值+分段统计)。β 是反推的机械阻尼，正常 0.09~0.21。
            telemetry.addData(tag + " route / beta", "%s / %.3f",
                    est.fromCoastPair ? "coastPair" : (est.fromPhysics ? "physics" : "segStat"),
                    est.betaOut);
        } else {
            telemetry.addData(tag + " J/Jref", "n/a (%s)", est.lastReject);
        }
    }

    /**
     * 列出运行时记录的全部发射样本（大/小各若干行，一行一条），置于遥测最下方。
     * 时间戳折算为距最早样本的秒数，便于对照发射顺序。
     */
    private void emitAllShots() {
        long base = Long.MAX_VALUE;
        if (!shotsBig.isEmpty()) {
            base = Math.min(base, shotsBig.get(0).timeMs);
        }
        if (!shotsSmall.isEmpty()) {
            base = Math.min(base, shotsSmall.get(0).timeMs);
        }
        telemetry.addLine(String.format(Locale.US,
                "--- Shot log (big=%d, small=%d) ---", shotsBig.size(), shotsSmall.size()));
        emitShotLines("Big", shotsBig, base);
        emitShotLines("Small", shotsSmall, base);
    }

    private void emitShotLines(String tag, List<ShotSample> shots, long base) {
        for (int i = 0; i < shots.size(); i++) {
            ShotSample s = shots.get(i);
            // 每条样本直接给出回归所需字段：球种 / 舵机位置 / 仰角 / 仰角余切 /
            // 目标转速 / 实际转速 / 射程，以及转速平方与射程平方（对应 speed² = k·R² + n 回归）
            telemetry.addLine(String.format(Locale.US,
                    "%s#%d t=%.1fs ball=%s pos=%.3f pitch=%.1fdeg cot=%.3f "
                            + "vTgt=%d vAct=%.0f range=%.1fin "
                            + "vTgt2=%d vAct2=%.0f range2=%.1f "
                            + "err=%.1f %s %.1fV",
                    tag, i + 1, (s.timeMs - base) / 1000.0,
                    tag.toUpperCase(Locale.US),
                    s.pitch, s.pitchDeg, s.cotPitch,
                    s.targetSpeed, s.actualSpeed, s.range,
                    (long) s.targetSpeed * s.targetSpeed,
                    s.actualSpeed * s.actualSpeed,
                    s.range * s.range,
                    s.aimErrorDeg,
                    s.ready ? "RDY" : "-", s.busV));
        }
    }

    // ==================== 视觉校准（与 FullTest 相同） ====================

    /**
     * 启动阶段的强制视觉均值校准：等待按 A 后采集 {@link #CALIB_DURATION_MS} 毫秒内的 MT1
     * 均值位姿（位置算术平均，朝向圆周平均）。
     *
     * <p>采样窗口内没有任何有效帧时提示重按 A，不会退回 {@link #resetPose()}。
     * 校准期间底盘保持静止，但仍每帧调用 {@link RobotPosition#update()}，
     * 由融合定位器内部推进 Pinpoint 并拉取最新 MT1 结果。
     */
    /**
     * 把两个炮台当前物理位置定义为 yaw = 0（就地零位标定）。
     * 新方式：以绝对编码器角度为基准，直接令 {@code bigEncoderZeroRad / smallEncoderZeroRad}
     * 等于当前编码器角度（先 {@code getMeasuredYaw()} 触发一次采样，再读 {@code getEncoderAngle()}）。
     */
    private void zeroTurretHere() {
        YawController bigYc = turretBig.yawController;
        bigYc.getMeasuredYaw();
        YawController.bigEncoderZeroRad = bigYc.getEncoderAngle();
        YawController smallYc = turretSmall.yawController;
        smallYc.getMeasuredYaw();
        YawController.smallEncoderZeroRad = smallYc.getEncoderAngle();
    }

    private Pose2d calibrateViaVision() throws InterruptedException {
        MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
        List<Pose2d> samples = new ArrayList<>();
        boolean prevA = false;

        while (opModeIsActive()) {
            chassis.stop();
            chassis.update(0, 0, 0);
            RobotPosition.getInstance().update();

            // 标定前：GP1 左摇杆 X 手动平转（与 FullTest 相同：推右→顺时针，回中即停在当前角度）
            double yawRate = -gamepad1.left_stick_x * Math.toRadians(maxYawRateDegPerSec);
            turretBig.updateManual(yawRate, clamp01(pitchBig), 0, false);
            turretSmall.updateManual(yawRate, clamp01(pitchSmall), 0, false);

            // 与 EKF 门控同口径：解算成功且未被拒（MIDDLE / 对侧 TAG 帧的位姿不进均值）
            boolean usable = mt1.isValid() && mt1.isHiveEstimated() && !mt1.isEkfUpdateRejected();
            addCalibrationTelemetry(mt1, usable ? mt1.getPose() : null, samples, -1);

            boolean a = gamepad1.a;
            if (a && !prevA) {
                // 同时校准：炮台就地零位（当前位置 → yaw=0），随后采样期间持续保持 0
                zeroTurretHere();
                Pose2d mean = sampleVisionMean(true);
                if (mean != null) {
                    telemetry.addData("Calibrated start pose", formatPose(mean));
                    telemetry.update();
                    return mean;
                }
                telemetry.addLine("No valid samples, press A to retry");
            }
            prevA = a;
            turretBig.setTelemetry();
            turretSmall.setTelemetry();
            telemetry.update();
            sleep(LOOP_PERIOD_MS);
        }
        // OpMode 被停止时才会执行到这里
        return resetPose();
    }

    /**
     * 立即采集 {@link #CALIB_DURATION_MS} 毫秒的视觉均值位姿（不等待按键）。
     *
     * <p>采样期间底盘保持静止，但仍每帧调用 {@link RobotPosition#update()}，由融合定位器
     * 内部推进 Pinpoint 并拉取最新 MT1 结果。
     *
     * @return 位置算术平均 / 朝向圆周平均的位姿；采样窗口内无任何 HIVE 有效帧时返回
     *         {@code null}（调用方应保持原位姿）
     */
    private Pose2d sampleVisionMean() throws InterruptedException {
        return sampleVisionMean(false);
    }

    /**
     * {@link #sampleVisionMean()} 的带炮台保持版本。
     *
     * @param holdTurretZero true 时采样期间持续下发炮台 yaw=0（A 键“定位+炮台同时校准”，
     *                       调用前已就地零位）；GP1.X 中途重校时传 false
     */
    private Pose2d sampleVisionMean(boolean holdTurretZero) throws InterruptedException {
        MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
        List<Pose2d> samples = new ArrayList<>();
        long startMs = System.currentTimeMillis();

        while (opModeIsActive()) {
            // 采样期间底盘必须静止：持续下发零速并推进里程计
            chassis.stop();
            chassis.update(0, 0, 0);
            if (holdTurretZero) {
                // 已在按下 A 时就地零位，这里以 0 为目标保持两个炮台不动
                turretBig.update(0.0, clamp01(pitchBig), 0, false);
                turretSmall.update(0.0, clamp01(pitchSmall), 0, false);
            }
            RobotPosition.getInstance().update();

            long elapsed = System.currentTimeMillis() - startMs;
            // 与 EKF 门控同口径：解算成功且未被拒（MIDDLE / 对侧 TAG 帧的位姿不进均值）
            boolean usable = mt1.isValid() && mt1.isHiveEstimated() && !mt1.isEkfUpdateRejected();
            if (usable && elapsed < CALIB_DURATION_MS) {
                samples.add(mt1.getPose());
            }
            addCalibrationTelemetry(mt1, usable ? mt1.getPose() : null, samples, elapsed);

            if (elapsed >= CALIB_DURATION_MS) {
                break;
            }
            turretBig.setTelemetry();
            turretSmall.setTelemetry();
            telemetry.update();
            sleep(LOOP_PERIOD_MS);
        }
        return samples.isEmpty() ? null : computeMeanPose(samples);
    }

    /**
     * 校准界面遥测。
     *
     * @param usablePose 本帧可用的 MT1 位姿，不可用传 {@code null}
     * @param elapsedMs  采样已进行的毫秒数；{@code < 0} 表示尚未开始采样
     */
    private void addCalibrationTelemetry(MT1Localizer mt1, Pose2d usablePose,
                                         List<Pose2d> samples, long elapsedMs) {
        telemetry.addLine("=== Vision Calibration (MT1) ===");
        if (usablePose != null) {
            telemetry.addData("Live pose", formatPose(usablePose));
        } else {
            telemetry.addLine("No valid pose (need valid + hiveEstimated + not EKF-rejected)");
        }
        telemetry.addData("Tag Count", mt1.getTagCount());
        telemetry.addData("Tag Ids", mt1.getTagIds());
        telemetry.addData("Ambiguity (m)", "%.4f", mt1.getAmbiguity());
        telemetry.addData("Hive State", mt1.getHiveState());
        telemetry.addData("Hive Angle (deg)", "%.2f", Math.toDegrees(mt1.getHiveAngle()));
        telemetry.addData("Pitch Check Err (deg)", "%.2f", mt1.getHivePitchCheckErrDeg());
        if (elapsedMs < 0) {
            telemetry.addLine("GP1 left stick X: rotate turret (hold = stay)");
            telemetry.addLine("Press A: calibrate pose AND zero turret here");
        } else {
            telemetry.addData("Recording", "Active");
            telemetry.addData("Samples", samples.size());
            telemetry.addData("Time left (ms)", Math.max(0, CALIB_DURATION_MS - elapsedMs));
        }
    }

    /** 位置算术平均，朝向圆周平均。 */
    private static Pose2d computeMeanPose(List<Pose2d> samples) {
        double sumX = 0, sumY = 0;
        double sumSin = 0, sumCos = 0;
        for (Pose2d p : samples) {
            sumX += p.position.x;
            sumY += p.position.y;
            sumSin += Math.sin(p.heading.toDouble());
            sumCos += Math.cos(p.heading.toDouble());
        }
        return new Pose2d(sumX / samples.size(), sumY / samples.size(), Math.atan2(sumSin, sumCos));
    }

    private static String formatPose(Pose2d pose) {
        return String.format(Locale.US, "(%.2f, %.2f, %.1f°)",
                pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
    }

    // ==================== 工具 ====================

    private static int clamp(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** 仰角舵机位置钳到行程 [0, 1] */
    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}
