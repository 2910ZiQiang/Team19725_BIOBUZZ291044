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
 * 每次扳机释放（上升沿）自动记录「位姿 + 射程 + 指令/实际转速 + 仰角 + 瞄准偏差 + 是否已稳定」，
 * 随后用主控按键把某发标记为「命中」。
 *
 * <p><b>回归在程序外完成</b>：程序不做拟合，只把记录逐条打到 telemetry（可导出 CSV）；
 * 在 Excel/Python 中拟合 {@code speed = speedSlope·range + speedIntercept} 后，
 * 把系数填入 Dashboard 的 {@link #speedSlopeBig}/{@link #speedInterceptBig} 等输入项，
 * 由 GP1.dpad_up 装填。本程序<b>不</b>写回 {@code Shooter} 静态参数。
 *
 * <p><b>主控（gamepad1）</b>
 * <ul>
 *   <li>左摇杆 → 底盘平移；右摇杆 X → 底盘旋转</li>
 *   <li>LT / RT（按住） → 与 {@code FullTest} 相同的底盘瞄准：车头自动指向
 *       AudienceDown / AudienceUp 侧球门（按 {@link #teamColor} 取对应场地的球门）</li>
 *   <li>GP1 十字键右（{@code dpad_right}，按下） → 切换有头/无头模式</li>
 *   <li>LB / RB → 集球器吃球 / 输出</li>
 *   <li>A / B → 把最近一发「大球 / 小球」标为命中（未标记的样本不参与回归）</li>
 *   <li>X → 重新做 {@link #CALIB_DURATION_MS} 毫秒视觉均值校准并重置定位
 *       （与 {@code FullTest} 相同；无有效视觉帧时保持原位姿，不退回 ResetPose）</li>
 *   <li>Y → 撤销最近一条样本（两个发射器按时间取最新）</li>
 * </ul>
 *
 * <p><b>飞轮与发射（不使用副控）</b>
 * <ul>
 *   <li>飞轮目标转速 → Dashboard 的 {@link #targetSpeedBig} / {@link #targetSpeedSmall} 直接输入
 *       (tick/s)，下发前按各自 {@code speedMax} 钳制</li>
 *   <li>GP1 十字键下（{@code dpad_down}，按住） → 同时释放大球与小球扳机
 *       （启动后需先松开一次才允许发射）；每次上升沿两个发射器各记一发</li>
 *   <li>GP1 十字键上（{@code dpad_up}，按下） → 按 Dashboard 手工填入的模型系数，
 *       把两路飞轮目标转速设为当前射程下的计算结果（写入 {@link #targetSpeedBig}/{@link #targetSpeedSmall}）</li>
 *   <li>GP1 十字键左（{@code dpad_left}，按下） → 切换炮台：保持 0° ⇄ 指向球门</li>
 * </ul>
 * 炮台平转由 GP1 十字键左切换两种模式：<b>保持 0°</b>（相对车头朝正前方，默认）与
 * <b>指向球门</b>（取当前球门，与自动瞄准相同的两发射器劣角平分线；超出
 * {@link YawController#yawRange} 时钳制）。
 * 送球联动与 {@code FullTest} 相同：扳机释放期间集球器强制 {@code setGiveBall()}，
 * 忽略一操的吃球/吐出；扳机复位后恢复 GP1 LB 吃球 &gt; RB 吐出 &gt; 均未按则停转。
 * <b>仰角可实时调节</b>：大球与小球的仰角舵机位置分别由 Dashboard 的 {@link #pitchBig} /
 * {@link #pitchSmall} 给定，<b>运行中修改立即生效</b>（校准阶段与打点主循环都用当前值）。
 * 记录样本时用现有插值模型（大球 M3 / 小球 M6，见 {@code Shooter.PitchInterpModel}）把
 * {@code pitchPos} 换算成物理仰角，同时记录仰角与其余切，供程序外拟合
 * {@code cot α = a·R + b} 与 {@code speed = k·R + n}。
 * <b>使用顺序</b>：先用 {@code PitchInterpCalibration} 标定 M3/M6，再运行本程序采样本。
 *
 * <p><b>启动流程</b>：{@code waitForStart()} 之后先执行一次与 {@code FullTest} 完全相同的
 * 强制视觉均值校准——按 A 触发，采集 {@link #CALIB_DURATION_MS} 毫秒的 MT1 有效位姿并
 * 用均值覆盖当前定位；采样窗口内没有有效帧时提示重按 A，不进入打点主循环。
 *
 * <p><b>现场流程</b>：Dashboard → Logging → Start → 按 A 做视觉校准 → 打点 → Stop → 导出 CSV；
 * 在程序外拟合后把系数填回 Dashboard，再按 dpad_up 验证装填（可选写回 {@code Shooter} 静态块）。
 *
 * <p><b>定位可视化</b>：主循环每帧向 Dashboard 的 Field 视图发送一个位姿包，画出当前融合位姿
 * （{@link RobotPosition#getPose2d()} 半径 9 in 的圆 + 朝向箭头），用于核对标定过程中机器人
 * 是否确实停在预期位置；校准期间（A 采样窗口）不绘制。
 *
 * <p><b>飞轮惯量在线估计</b>：主循环每帧把两个飞轮的转速/占空比/母线电压/目标转速喂给
 * {@link InertiaEstimator}（只读，不改控制行为），在 {@code turret.setTelemetry()} 之后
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
     * 外部分析后手工填入的转速模型（大球）：{@code speed = speedSlope * range + speedIntercept}，
     * 射程先钳到 [{@code minRange}, {@code maxRange}]。由 GP1.dpad_up 装填到
     * {@link #targetSpeedBig}；{@code speedSlope <= 0} 视为未填、不装填。
     */
    public static double speedSlopeBig = 0.0;
    public static double speedInterceptBig = 0.0;
    public static double minRangeBig = 0.0;
    public static double maxRangeBig = 200.0;

    /** 外部分析后手工填入的转速模型（小球），语义同大球。 */
    public static double speedSlopeSmall = 0.0;
    public static double speedInterceptSmall = 0.0;
    public static double minRangeSmall = 0.0;
    public static double maxRangeSmall = 200.0;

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
     * 实际下发给飞轮的转速（运行时状态，非 Dashboard 输入）。
     *
     * <p>与 {@link #targetSpeedBig} 解耦的原因：{@code @Config} 字段若在运行期被程序写入，
     * 会与 Dashboard 的配置快照形成双向同步冲突（写入被回退、之后手动改也失效）。
     * 因此 dpad_up 只改这里，Dashboard 输入只作为「手动覆盖」按差值检测后同步到这里。
     */
    private int appliedSpeedBig = 0;
    private int appliedSpeedSmall = 0;
    /** 上一帧看到的 Dashboard 输入值，用于检测手动改动（差值触发，避免与程序写入互相覆盖） */
    private int lastSeenTargetSpeedBig = 0;
    private int lastSeenTargetSpeedSmall = 0;

    /** 每个发射器保留的最大样本数（超出丢最旧） */
    public static int maxShotsKept = 60;

    // ==================== 部件 ====================

    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turret;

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
    /** GP1.dpad_right（切换有头/无头）的上一帧状态，用于上升沿 */
    private boolean lastDpadRight = false;

    /** GP1.dpad_up（按当前模型装填发射参数）的上一帧状态，用于上升沿 */
    private boolean lastDpadUp = false;
    /** GP1.dpad_left（切换炮台模式）的上一帧状态，用于上升沿 */
    private boolean lastDpadLeft = false;
    /** 炮台模式：false = 保持相对车头 0°，true = 指向球门 */
    private boolean turretAimAtGoal = false;

    /** 扳机"已武装"：启动后必须先松开 GP1.dpad_down 再按下，才允许发射 */
    private boolean fireArmed = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ActionRunner actionRunner = new ActionRunner();
        // 初始位姿是视觉校准失败/未采到有效帧时的回退值：上电时请把车放在 ResetPose 位置
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, resetPose());
        sweeper = new Sweeper(hardwareMap, telemetry);
        turret = new Turret(hardwareMap, telemetry);
        sweeper.setStop();
        sweeper.update();
        turret.stop();

        telemetry.addLine("AimModelCalibration: team=" + teamColor);
        telemetry.addLine("A (after start): forced 2 s vision calibration");
        telemetry.addLine("GP1: drive | LB/RB eat/output | A/B mark HIT big/small | X vision recalibrate | Y undo");
        telemetry.addLine("GP1 dpad_down (hold): fire both triggers (forces feed)");
        telemetry.addLine("GP1 dpad_up: load speed from Dashboard model coefficients");
        telemetry.addLine("GP1 dpad_left: toggle turret 0 deg <-> point at goal");
        telemetry.addLine("GP1 dpad_right: toggle head / no-head mode");
        telemetry.addLine("Pre-calibration: GP1 left stick X rotates turret (hold = stay)");
        telemetry.addLine("Press A: calibrate pose AND zero turret at current position");
        telemetry.addLine("Dashboard: pitchBig/pitchSmall (live) + targetSpeedBig/Small (tick/s)");
        telemetry.addLine("Dashboard pitchBig / pitchSmall: 两路仰角实时可调");
        telemetry.update();

        waitForStart();

        // ==== 强制视觉均值校准（与 FullTest 启动逻辑相同）====
        Pose2d calibratedPose = calibrateViaVision();
        RobotPosition.getInstance().ResetPoseTo(calibratedPose);

        // 校准结束时若 A 仍被按住，需等其松开，避免主循环的 A 上升沿误标「命中」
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
            // 无头模式切换：GP1.dpad_right 上升沿（X 已用于视觉重同步）
            if (gamepad1.dpad_right && !lastDpadRight) {
                chassis.exchangeUseNoHeadMode();
            }
            lastDpadRight = gamepad1.dpad_right;

            // ---- DPAD_UP：把飞轮目标转速设为「当前模型」在该射程下的计算结果 ----
            // 仰角由 Dashboard 实时给定、不参与转速模型；样本不足时不做任何改动
            if (gamepad1.dpad_up && !lastDpadUp) {
                applyModelTargets(pose, goalPose());
            }
            lastDpadUp = gamepad1.dpad_up;

            // ---- 飞轮目标转速：Dashboard 手动改动 → 覆盖实际下发值（差值检测）----
            if (targetSpeedBig != lastSeenTargetSpeedBig) {
                appliedSpeedBig = clamp(targetSpeedBig, 0, Shooter.BIG_PARAMS.flywheel.speedMax);
                lastSeenTargetSpeedBig = targetSpeedBig;
            }
            if (targetSpeedSmall != lastSeenTargetSpeedSmall) {
                appliedSpeedSmall = clamp(targetSpeedSmall, 0, Shooter.SMALL_PARAMS.flywheel.speedMax);
                lastSeenTargetSpeedSmall = targetSpeedSmall;
            }
            int speedBig = appliedSpeedBig;
            int speedSmall = appliedSpeedSmall;

            // ---- 炮台模式切换：GP1.dpad_left 上升沿在「保持 0°」与「指向球门」间切换 ----
            if (gamepad1.dpad_left && !lastDpadLeft) {
                turretAimAtGoal = !turretAimAtGoal;
            }
            lastDpadLeft = gamepad1.dpad_left;
            double turretYaw = turretAimAtGoal ? aimYawAtGoal(pose) : 0.0;

            // ---- 下发炮台目标：GP1.dpad_down 松开过一次才武装，按住它同时释放两个扳机 ----
            if (!gamepad1.dpad_down) {
                fireArmed = true;
            }
            boolean triggerBig = gamepad1.dpad_down && fireArmed;
            boolean triggerSmall = triggerBig;
            // 开放环下发平转目标（测试重载）：yaw 已在 aimYawAtGoal 内按 yawRange 钳制；
            // 两路仰角每帧从 Dashboard 读取，运行中修改立即生效
            turret.update(turretYaw, clamp01(pitchBig), clamp01(pitchSmall),
                    speedBig, speedSmall, triggerBig, triggerSmall);

            // ---- 飞轮惯量在线估计：喂控制器本来就在用的四个量，只读不写 ----
            // Turret.update 刚刚推进过两个 Shooter，此刻读到的转速/占空比是同一帧的。
            double now = Time.seconds();
            if (Double.isNaN(estT0)) {
                estT0 = now;
            }
            double estT = now - estT0;
            inertiaBig.update(estT, turret.shooterBig.getVelocity(), turret.shooterBig.getPower(),
                    turret.shooterBig.getBusVoltage(), turret.shooterBig.getCalculator().isSettled(),
                    turret.shooterBig.getTargetSpeed());
            inertiaSmall.update(estT, turret.shooterSmall.getVelocity(), turret.shooterSmall.getPower(),
                    turret.shooterSmall.getBusVoltage(), turret.shooterSmall.getCalculator().isSettled(),
                    turret.shooterSmall.getTargetSpeed());

            // ---- 送球联动：扳机释放 → 强制供球，其余时间由 GP1 LB/RB 控制（与 FullTest 一致）----
            if (triggerBig) {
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

            // ---- 命中标记 / 撤销 / 视觉重同步 ----
            if (gamepad1.a && !lastA) {
                markLastHit(shotsBig);
            }
            if (gamepad1.b && !lastB) {
                markLastHit(shotsSmall);
            }
            if (gamepad1.y && !lastY) {
                undoLatest();
            }
            if (gamepad1.x && !lastX) {
                // 与 FullTest 相同：采集 CALIB_DURATION_MS 的视觉均值覆盖当前定位；
                // 无有效视觉帧时保持原位姿（不退回 ResetPose）
                Pose2d calibrated = sampleVisionMean();
                if (calibrated != null) {
                    RobotPosition.getInstance().ResetPoseTo(calibrated);
                }
            }
            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastY = gamepad1.y;
            lastX = gamepad1.x;

            // ---- 遥测：运行状态 + 已记录的发射参数（回归在程序外完成）----
            telemetry.addLine("--- AimModelCalibration (team " + teamColor + ") ---");
            emitStatus(pose);
            emitAllShots();
            turret.setTelemetry();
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

        // ---- 结束：停硬件，最后再打一次完整发射记录（供导出/抄录）----
        chassis.stop();
        chassis.update(0, 0, 0);
        turret.stop();
        telemetry.addLine("========== FINAL ==========");
        emitAllShots();
        turret.setTelemetry();
        telemetry.update();
    }

    // ==================== 样本采集 ====================

    /** 单发样本；{@link #hit} 由操作手事后标记（未标记的样本不参与回归） */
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
        boolean hit = false;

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

        Shooter shooter = big ? turret.shooterBig : turret.shooterSmall;
        double bearing = Math.atan2(goal.position.y - shooterPos.getY(),
                goal.position.x - shooterPos.getX());
        double aimErrorDeg = Math.toDegrees(Vector2D.normalizeAngle(
                bearing - (pose.heading.toDouble() + turret.yawController.getCurrentYaw())));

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

    /**
     * 按 Dashboard 手工填入的模型系数装填两路飞轮目标转速（GP1.dpad_up 触发）。
     *
     * <p>写入 {@link #targetSpeedBig} / {@link #targetSpeedSmall}（Dashboard 上可直接看到），
     * 可再手动微调。仰角由 {@link #pitchBig} / {@link #pitchSmall} 实时给定，不参与装填。
     */
    private void applyModelTargets(Pose2d pose, Pose2d goal) {
        applyModelTarget(true, rangeToGoal(true, pose, goal));
        applyModelTarget(false, rangeToGoal(false, pose, goal));
    }

    /**
     * 单路装填：射程钳到模型区间后用 {@code s = slope·R + intercept} 算转速。
     * 模型系数由操作手在程序外拟合后填入 Dashboard；{@code slope <= 0} 视为未填、不装填。
     */
    private void applyModelTarget(boolean big, double range) {
        double slope = big ? speedSlopeBig : speedSlopeSmall;
        if (!(slope > 0)) {
            return;
        }
        double minRange = big ? minRangeBig : minRangeSmall;
        double maxRange = big ? maxRangeBig : maxRangeSmall;
        double intercept = big ? speedInterceptBig : speedInterceptSmall;
        double r = Math.max(minRange, Math.min(maxRange, range));
        int speed = clamp((int) Math.round(slope * r + intercept),
                0, big ? Shooter.BIG_PARAMS.flywheel.speedMax
                        : Shooter.SMALL_PARAMS.flywheel.speedMax);
        if (big) {
            appliedSpeedBig = speed;
        } else {
            appliedSpeedSmall = speed;
        }
    }

    /** @return {@link RobotPosition} 由 HIVE 状态解出的当前球门（炮台 GOAL 模式使用同一来源） */
    private Pose2d goalPose() {
        return RobotPosition.getInstance().getGoalPose();
    }

    /**
     * 炮台「指向球门」时的目标平转角（车体相对，逆时针为正）。
     *
     * <p>取两发射器方位角的劣角平分线（与 {@code Turret} 自动瞄准一致）；夹角超限退化时
     * 退回大球方位。结果按 {@link YawController#yawRange} 钳制——开放环 {@code Turret.update}
     * 本身不做行程钳制。
     */
    private double aimYawAtGoal(Pose2d pose) {
        Pose2d goal = goalPose();
        if (pose == null || goal == null) {
            return 0.0;
        }
        double yawBig = AimGeometry.bodyYawToGoal(pose, goal, Turret.RelPosBig);
        double yawSmall = AimGeometry.bodyYawToGoal(pose, goal, Turret.RelPosSmall);
        double bisector = AimGeometry.bisectorYaw(yawBig, yawSmall, Turret.maxShooterYawSpread);
        double yaw = Double.isNaN(bisector) ? yawBig : bisector;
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

    private static void markLastHit(List<ShotSample> shots) {
        if (shots.isEmpty()) {
            return;
        }
        shots.get(shots.size() - 1).hit = true;
    }

    private void undoLatest() {
        ShotSample lastBig = shotsBig.isEmpty() ? null : shotsBig.get(shotsBig.size() - 1);
        ShotSample lastSmall = shotsSmall.isEmpty() ? null : shotsSmall.get(shotsSmall.size() - 1);
        if (lastBig == null && lastSmall == null) {
            return;
        }
        if (lastSmall == null || (lastBig != null && lastBig.timeMs >= lastSmall.timeMs)) {
            shotsBig.remove(shotsBig.size() - 1);
        } else {
            shotsSmall.remove(shotsSmall.size() - 1);
        }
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

        // ---- 两路发射器：速度 / 功率 / 仰角 / 发射距离 ----
        Pose2d goal = goalPose();
        emitShooter("shooterBig", turret.shooterBig, true, pose, goal);
        emitShooter("shooterSmall", turret.shooterSmall, false, pose, goal);

        // ---- 实际下发转速 / 模型系数（dpad_up 装填后应在此更新）----
        telemetry.addData("Applied speed B/S (tick/s)", "%d / %d", appliedSpeedBig, appliedSpeedSmall);
        telemetry.addData("Model slope B/S", "%.2f / %.2f", speedSlopeBig, speedSlopeSmall);

        // ---- 已记录样本数 ----
        telemetry.addData("Shots big", "%d (%d hit)", shotsBig.size(), countHits(shotsBig));
        telemetry.addData("Shots small", "%d (%d hit)", shotsSmall.size(), countHits(shotsSmall));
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
            telemetry.addLine(String.format(Locale.US,
                    "%s#%d t=%.1fs r=%.1f v=%d/%.0f p=%.3f a=%.1f ct=%.3f err=%.1f %s %s %.1fV",
                    tag, i + 1, (s.timeMs - base) / 1000.0,
                    s.range, s.targetSpeed, s.actualSpeed, s.pitch,
                    s.pitchDeg, s.cotPitch, s.aimErrorDeg,
                    s.hit ? "HIT" : "MISS", s.ready ? "RDY" : "-", s.busV));
        }
    }

    private static int countHits(List<ShotSample> shots) {
        int n = 0;
        for (ShotSample s : shots) {
            if (s.hit) {
                n++;
            }
        }
        return n;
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
     * 把炮台当前物理位置定义为 yaw = 0（就地零位标定）。
     * 当前原始 tick = yawZeroTicks + 实测 yaw × tickPerRad，把它设为新零点即可。
     */
    private void zeroTurretHere() {
        YawController yc = turret.yawController;
        YawController.yawZeroTicks = YawController.yawZeroTicks
                + yc.getMeasuredYaw() * YawController.tickPerRad;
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
            turret.updateManual(yawRate, clamp01(pitchBig), clamp01(pitchSmall), 0, 0, false, false);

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
            turret.setTelemetry();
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
                // 已在按下 A 时就地零位，这里以 0 为目标保持炮台不动
                turret.update(0.0, clamp01(pitchBig), clamp01(pitchSmall), 0, 0, false, false);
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
            turret.setTelemetry();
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
