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
import org.firstinspires.ftc.teamcode.utility.Algebra.LinearStatistics;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 瞄准线性回归模型的自动标定台。
 *
 * <p>操作手手动驾驶底盘、手动控制集球器与炮台，按不同射程/仰角/飞轮转速逐发打门；
 * 每次扳机释放（上升沿）自动记录「位姿 + 射程 + 指令/实际转速 + 仰角 + 瞄准偏差 + 是否已稳定」，
 * 随后用主控按键把某发标记为「命中」。程序对命中样本做一元线性回归
 * {@code speed = slope·range + intercept}，区间由实测射程两侧外扩得到，
 * 最终以 telemetry（FTC Dashboard Logging）输出建议值。
 *
 * <p>本程序<b>不</b>写回 {@code Shooter} 的静态参数：结果需人工抄回静态块。
 *
 * <p><b>主控（gamepad1）</b>
 * <ul>
 *   <li>左摇杆 → 底盘平移；右摇杆 X → 底盘旋转</li>
 *   <li>LT / RT（按住） → 与 {@code FullTest} 相同的底盘瞄准：车头自动指向
 *       AudienceDown / AudienceUp 侧球门（按 {@link #teamColor} 取对应场地的球门）</li>
 *   <li>左摇杆按下 → 切换无头模式（{@code FullTest} 中该功能为 X 键，本程序 X 已用于视觉重同步）</li>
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
 *   <li>GP1 十字键上（{@code dpad_up}，按下） → 按「当前模型」把两路飞轮目标转速与仰角
 *       设为当前射程下的计算结果（写入 Dashboard 的四个输入项，可再手动微调）</li>
 *   <li>GP1 十字键左（{@code dpad_left}，按下） → 切换炮台：保持 0° ⇄ 指向球门</li>
 * </ul>
 * 炮台平转由 GP1 十字键左切换两种模式：<b>保持 0°</b>（相对车头朝正前方，默认）与
 * <b>指向球门</b>（取当前球门，与自动瞄准相同的两发射器劣角平分线；超出
 * {@link YawController#yawRange} 时钳制）。
 * 送球联动与 {@code FullTest} 相同：扳机释放期间集球器强制 {@code setGiveBall()}，
 * 忽略一操的吃球/吐出；扳机复位后恢复 GP1 LB 吃球 &gt; RB 吐出 &gt; 均未按则停转。
 * <b>每次运行只标定一个仰角</b>：仰角舵机位置由 Dashboard 的 {@link #measurePitch} 在
 * <b>init 之前</b>设定，启动时读取一次并固定（大球与小球共用）；{@code Shooter} 里
 * {@code PitchModel} 自带的 {@code pitchPos} 与射程区间完全不参与档位划分，
 * 换仰角就重开一次 OpMode。
 *
 * <p><b>启动流程</b>：{@code waitForStart()} 之后先执行一次与 {@code FullTest} 完全相同的
 * 强制视觉均值校准——按 A 触发，采集 {@link #CALIB_DURATION_MS} 毫秒的 MT1 有效位姿并
 * 用均值覆盖当前定位；采样窗口内没有有效帧时提示重按 A，不进入打点主循环。
 *
 * <p><b>现场流程</b>：Dashboard → Logging → Start → 按 A 做视觉校准 → 打点 → Stop → 导出 CSV；
 * 同时检查 Driver Station 上的 {@code >>>} 建议行，按格式抄回 {@code Shooter} 静态块。
 *
 * <p><b>定位可视化</b>：主循环每帧向 Dashboard 的 Field 视图发送一个位姿包，画出当前融合位姿
 * （{@link RobotPosition#getPose2d()} 半径 9 in 的圆 + 朝向箭头），用于核对标定过程中机器人
 * 是否确实停在预期位置；校准期间（A 采样窗口）不绘制。
 */
@Config
@TeleOp(name = "AimModelCalibration", group = "Tuning")
public class AimModelCalibrationTuner extends LinearOpMode {

    // ==================== Dashboard 可调参数 ====================

    /** 球门与定位 pipeline 使用的颜色；<b>改动后需重新 Init</b>（Chassis 在 init 阶段读取） */
    public static TeamColor teamColor = TeamColor.RED;

    /** 样本参与回归的最大瞄准偏差（度）；超过视为"没瞄准"，不参与回归 */
    public static double aimToleranceDeg = 2.0;
    /** true = 只接受发射瞬间飞轮已稳定（{@code Shooter.isReady()}）的样本 */
    public static boolean requireSettled = true;

    /**
     * 本次标定的唯一仰角（俯仰舵机位置 [0,1]），<b>须在 init 前于 Dashboard 设定</b>：
     * 启动时读取一次并固定，运行中再改不生效。大球与小球共用该值；
     * 代码里 {@code PitchModel} 自带的 {@code pitchPos} 不再参与档位划分。
     */
    public static double measurePitch = 0.5;

    /** 视觉校准采样时长（毫秒），GP1.X 触发 */
    public static int CALIB_DURATION_MS = 2000;

    /** 校准前手动平转：GP1 左摇杆 X 满偏对应的角速度（度/秒），与 FullTest 一致 */
    public static double maxYawRateDegPerSec = 120.0;

    /** 俯仰舵机位置匹配到现有档位的容差（舵机单位） */
    public static double pitchMatchTol = 0.02;

    /** 大球飞轮目标转速 (tick/s)，Dashboard 直接输入；下发前按 speedMax 钳制 */
    public static int targetSpeedBig = 0;
    /** 小球飞轮目标转速 (tick/s)，Dashboard 直接输入；下发前按 speedMax 钳制 */
    public static int targetSpeedSmall = 0;

    /** 拟合所需最小射程跨度（英寸） */
    public static double minSpanIn = 8.0;
    /** 首/末档边界向观测极值外扩的裕量（英寸） */
    public static double edgeMarginIn = 5.0;
    /** 每个发射器保留的最大样本数（超出丢最旧） */
    public static int maxShotsKept = 60;

    // ==================== 部件 ====================

    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turret;

    // ==================== 运行时状态 ====================

    private final List<ShotSample> shotsBig = new ArrayList<>();
    private final List<ShotSample> shotsSmall = new ArrayList<>();

    private boolean lastTriggerBig = false;
    private boolean lastTriggerSmall = false;
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;
    /** 左摇杆按下（无头模式切换）的上一帧状态，用于上升沿 */
    private boolean lastStickButton = false;

    /** GP1.dpad_up（按当前模型装填发射参数）的上一帧状态，用于上升沿 */
    private boolean lastDpadUp = false;
    /** GP1.dpad_left（切换炮台模式）的上一帧状态，用于上升沿 */
    private boolean lastDpadLeft = false;
    /** 炮台模式：false = 保持相对车头 0°，true = 指向球门 */
    private boolean turretAimAtGoal = false;

    /** 启动时锁定的标定仰角（{@link #measurePitch} 的快照），运行中不再变化 */
    private double measurePitchPos = 0.5;
    /** 扳机"已武装"：启动后必须先松开 GP1.dpad_down 再按下，才允许发射 */
    private boolean fireArmed = false;

    @Override
    public void runOpMode() {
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
        telemetry.addLine("GP1 dpad_up: load speed/pitch from current model at this range");
        telemetry.addLine("GP1 dpad_left: toggle turret 0 deg <-> point at goal");
        telemetry.addLine("Pre-calibration: GP1 left stick X rotates turret (hold = stay)");
        telemetry.addLine("Press A: calibrate pose AND zero turret at current position");
        telemetry.addLine("Dashboard: measurePitch (set BEFORE init) + targetSpeedBig/Small (tick/s)");
        telemetry.addLine("One pitch per run: PitchModel 自带的 pitchPos 不参与档位划分");
        telemetry.update();

        waitForStart();

        // 标定仰角在此锁定：本次运行只测这一个仰角（init 前在 Dashboard 设定）
        measurePitchPos = Math.max(0.0, Math.min(1.0, measurePitch));

        // ==== 强制视觉均值校准（与 FullTest 启动逻辑相同）====
        Pose2d calibratedPose = calibrateViaVision();
        RobotPosition.getInstance().ResetPoseTo(calibratedPose);

        // 校准结束时若 A 仍被按住，需等其松开，避免主循环的 A 上升沿误标「命中」
        while (opModeIsActive() && gamepad1.a) {
            idle();
        }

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
            // 无头模式切换：FullTest 用 GP1.X，此处 X 已是「视觉重同步」，改用左摇杆按下（上升沿）
            if (gamepad1.left_stick_button && !lastStickButton) {
                chassis.exchangeUseNoHeadMode();
            }
            lastStickButton = gamepad1.left_stick_button;

            // ---- DPAD_UP：把飞轮目标转速设为「当前模型」在该射程下的计算结果 ----
            // 仰角已由 measurePitch 固定，模型只剩一个档位；样本不足时不做任何改动
            if (gamepad1.dpad_up && !lastDpadUp) {
                // 只在该上升沿重算一次模型，避免每帧多跑两遍回归
                applyModelTargets(fitBands(shotsBig, Shooter.BIG_PARAMS, measurePitchPos),
                        fitBands(shotsSmall, Shooter.SMALL_PARAMS, measurePitchPos), pose, goalPose());
            }
            lastDpadUp = gamepad1.dpad_up;

            // ---- 飞轮目标转速：Dashboard 直接输入，下发前按各自 speedMax 钳制 ----
            int speedBig = clamp(targetSpeedBig, 0, Shooter.BIG_PARAMS.flywheel.speedMax);
            int speedSmall = clamp(targetSpeedSmall, 0, Shooter.SMALL_PARAMS.flywheel.speedMax);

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
            // 开放环下发平转目标（测试重载）：yaw 已在 aimYawAtGoal 内按 yawRange 钳制
            turret.update(turretYaw, measurePitchPos, measurePitchPos,
                    speedBig, speedSmall, triggerBig, triggerSmall);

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

            // ---- 回归（单一仰角，n 很小，每帧重算开销可忽略）----
            BandFit[] fitsBig = fitBands(shotsBig, Shooter.BIG_PARAMS, measurePitchPos);
            BandFit[] fitsSmall = fitBands(shotsSmall, Shooter.SMALL_PARAMS, measurePitchPos);

            // ---- 遥测：定位 / 视觉 / 两路发射器 / 样本 / 模型 ----
            telemetry.addLine("--- AimModelCalibration (team " + teamColor + ") ---");
            emitStatus(pose);
            emitLastShot("Big", shotsBig);
            emitLastShot("Small", shotsSmall);
            emitBandFits("big", fitsBig);
            emitBandFits("small", fitsSmall);
            addSuggestionLines("BIG", fitsBig);
            addSuggestionLines("SMALL", fitsSmall);
            emitAllShots();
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

        // ---- 结束：再算一次最终建议（不再访问硬件）----
        chassis.stop();
        chassis.update(0, 0, 0);
        turret.stop();
        BandFit[] finalBig = fitBands(shotsBig, Shooter.BIG_PARAMS, measurePitchPos);
        BandFit[] finalSmall = fitBands(shotsSmall, Shooter.SMALL_PARAMS, measurePitchPos);
        telemetry.addLine("========== FINAL ==========");
        addSuggestionLines("BIG", finalBig);
        addSuggestionLines("SMALL", finalSmall);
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
        final double aimErrorDeg;
        final boolean ready;
        final double busV;
        boolean hit = false;

        ShotSample(long timeMs, double range, int targetSpeed, double actualSpeed,
                   double pitch, double aimErrorDeg, boolean ready, double busV) {
            this.timeMs = timeMs;
            this.range = range;
            this.targetSpeed = targetSpeed;
            this.actualSpeed = actualSpeed;
            this.pitch = pitch;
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

        ShotSample sample = new ShotSample(
                System.currentTimeMillis(),
                range,
                shooter.getTargetSpeed(),
                shooter.getVelocity(),
                shooter.getTargetPitch(),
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
     * 按「当前模型」装填两路飞轮目标转速（GP1.dpad_up 触发）。
     *
     * <p>写入 {@link #targetSpeedBig} / {@link #targetSpeedSmall}（Dashboard 上可直接看到），
     * 可再手动微调。仰角由 {@link #measurePitch} 固定，不参与装填。
     */
    private void applyModelTargets(BandFit[] fitsBig, BandFit[] fitsSmall,
                                   Pose2d pose, Pose2d goal) {
        applyModelTarget(true, fitsBig, rangeToGoal(true, pose, goal));
        applyModelTarget(false, fitsSmall, rangeToGoal(false, pose, goal));
    }

    /**
     * 单路装填：射程钳到本次标定模型的区间后用 {@code s = slope·R + intercept} 算转速。
     *
     * @param fits 该路的单档模型；样本不足（{@code valid == false}）时不装填
     */
    private void applyModelTarget(boolean big, BandFit[] fits, double range) {
        BandFit band = bandFor(fits, range);
        if (band == null || !band.valid) {
            return;
        }
        double r = Math.max(band.minRange, Math.min(band.maxRange, range));
        int speed = clamp((int) Math.round(band.slope * r + band.intercept),
                0, big ? Shooter.BIG_PARAMS.flywheel.speedMax
                        : Shooter.SMALL_PARAMS.flywheel.speedMax);
        if (big) {
            targetSpeedBig = speed;
        } else {
            targetSpeedSmall = speed;
        }
    }

    /**
     * 选覆盖该射程的档；都不覆盖时取区间距离最近的一档
     * （与 {@code Shooter.selectPitchModel} 的兜底规则一致）。
     *
     * @return 选中的档；{@code fits} 为空时返回 {@code null}（无可用模型）
     */
    private static BandFit bandFor(BandFit[] fits, double range) {
        BandFit best = null;
        double bestDist = Double.POSITIVE_INFINITY;
        for (BandFit f : fits) {
            if (f == null) {
                continue;
            }
            if (range >= f.minRange && range <= f.maxRange) {
                return f;
            }
            double d = range < f.minRange
                    ? f.minRange - range
                    : range - f.maxRange;
            if (d < bestDist) {
                bestDist = d;
                best = f;
            }
        }
        return best;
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

    // ==================== 回归与边界推断 ====================

    /** 单仰角标定的拟合结果与建议射程区间 */
    private static final class BandFit {
        final double pitchPos;
        final boolean valid;
        final int n;
        final double slope;
        final double intercept;
        final double r2;
        final double obsMin;
        final double obsMax;
        double minRange;
        double maxRange;
        String note;

        BandFit(double pitchPos, boolean valid, int n, double slope, double intercept,
                double r2, double obsMin, double obsMax, double minRange, double maxRange,
                String note) {
            this.pitchPos = pitchPos;
            this.valid = valid;
            this.n = n;
            this.slope = slope;
            this.intercept = intercept;
            this.r2 = r2;
            this.obsMin = obsMin;
            this.obsMax = obsMax;
            this.minRange = minRange;
            this.maxRange = maxRange;
            this.note = note;
        }
    }

    /**
     * 拟合本次标定仰角 {@code pitchPos} 下的转速模型（<b>只有一档</b>）。
     *
     * <p>样本筛选：命中、飞轮到位（{@link #requireSettled}）、瞄准偏差在容差内，
     * 且该发的俯仰目标与 {@code pitchPos} 相差不超过 {@link #pitchMatchTol}。
     * {@code Shooter.Params.pitchModels} 自带的 {@code pitchPos} 与射程区间
     * <b>完全不参与</b> —— 区间由实测射程两侧各外扩 {@link #edgeMarginIn} 得到。
     *
     * @return 长度恒为 1 的数组；样本不足/跨度不够/斜率非正时 {@code valid == false}，
     *         调用方不得据此装填发射参数
     */
    private static BandFit[] fitBands(List<ShotSample> samples, Shooter.Params params,
                                      double pitchPos) {
        LinearStatistics stats = new LinearStatistics();
        int n = 0;
        double obsMin = Double.POSITIVE_INFINITY;
        double obsMax = Double.NEGATIVE_INFINITY;

        for (ShotSample s : samples) {
            if (!s.hit) {
                continue;
            }
            if (requireSettled && !s.ready) {
                continue;
            }
            if (Math.abs(s.aimErrorDeg) > aimToleranceDeg) {
                continue;
            }
            if (Math.abs(s.pitch - pitchPos) > pitchMatchTol) {
                continue;
            }
            stats.add(s.range, s.targetSpeed);
            n++;
            if (s.range < obsMin) {
                obsMin = s.range;
            }
            if (s.range > obsMax) {
                obsMax = s.range;
            }
        }

        // 少于 2 点无法回归，给占位值（valid=false，不会被装填）
        double slope = n >= 2 ? stats.weight() : 0.0;
        double intercept = n >= 2 ? stats.bias() : 0.0;
        double r2 = n >= 2 ? stats.calculateR2() : 0.0;
        boolean valid = true;
        String note = "";
        if (n < 2) {
            valid = false;
            note = "样本不足(n<2)";
        } else if (obsMax - obsMin < minSpanIn) {
            valid = false;
            note = "射程跨度不足";
        } else if (slope <= 0) {
            valid = false;
            note = "斜率非正";
        } else if (slope * obsMax + intercept > params.flywheel.speedMax) {
            note = "末段将撞speedMax";
        }

        // 单档区间：实测射程极值各外扩 edgeMarginIn；无样本时退化为空区间
        double minRange = n > 0 ? Math.max(0.0, obsMin - edgeMarginIn) : 0.0;
        double maxRange = n > 0 ? obsMax + edgeMarginIn : 0.0;

        return new BandFit[]{new BandFit(pitchPos, valid, n, slope, intercept, r2,
                obsMin, obsMax, minRange, maxRange, note)};
    }

    // ==================== 遥测 ====================

    private void emitStatus(Pose2d pose) {
        Pose2d goal = goalPose();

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
        emitShooter("Big", turret.shooterBig, true, pose, goal);
        emitShooter("Small", turret.shooterSmall, false, pose, goal);

        // ---- 已记录样本数 ----
        telemetry.addData("Shots big", "%d (%d hit)", shotsBig.size(), countHits(shotsBig));
        telemetry.addData("Shots small", "%d (%d hit)", shotsSmall.size(), countHits(shotsSmall));
    }

    /**
     * 单个发射器的实时状态。
     *
     * <p>俯仰舵机没有位置反馈（见 {@code Shooter} 类注释），故「仰角」一栏显示的是
     * <b>目标舵机位置</b>；真实发射仰角还需另行标定 {@code alpha(pitchPos)} 映射。
     */
    private void emitShooter(String tag, Shooter shooter, boolean big, Pose2d pose, Pose2d goal) {
        telemetry.addData(tag + " speed tgt/act", "%d / %.0f",
                shooter.getTargetSpeed(), shooter.getVelocity());
        telemetry.addData(tag + " power / ready", "%.2f / %s",
                shooter.getPower(), shooter.isReady() ? "RDY" : "-");
        telemetry.addData(tag + " pitchPos", "%.3f", shooter.getTargetPitch());
        telemetry.addData(tag + " range", "%.1f", rangeToGoal(big, pose, goal));
    }

    /** 当前模型（本次仰角只有一档）：射程区间、回归式、样本数与 R² */
    private void emitBandFits(String tag, BandFit[] fits) {
        for (BandFit f : fits) {
            String key = "Model " + tag;
            if (f.n == 0) {
                telemetry.addData(key, "p=%.3f  no samples", f.pitchPos);
                continue;
            }
            telemetry.addData(key, "p=%.3f r=[%.1f, %.1f] s=%.2fR+%.1f n=%d R2=%.2f%s",
                    f.pitchPos, f.minRange, f.maxRange,
                    f.slope, f.intercept, f.n, f.r2,
                    f.note.isEmpty() ? "" : " (" + f.note + ")");
        }
    }

    /** 最近一发样本（每路一行） */
    private void emitLastShot(String tag, List<ShotSample> shots) {
        String key = "Last " + tag.toLowerCase(Locale.US);
        if (shots.isEmpty()) {
            telemetry.addData(key, "none");
            return;
        }
        ShotSample s = shots.get(shots.size() - 1);
        telemetry.addData(key, "r=%.1f v=%d/%.0f p=%.3f err=%.1f %s %s",
                s.range, s.targetSpeed, s.actualSpeed, s.pitch, s.aimErrorDeg,
                s.hit ? "HIT" : "MISS", s.ready ? "RDY" : "");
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
                    "%s#%d t=%.1fs r=%.1f v=%d/%.0f p=%.3f err=%.1f %s %s %.1fV",
                    tag, i + 1, (s.timeMs - base) / 1000.0,
                    s.range, s.targetSpeed, s.actualSpeed, s.pitch, s.aimErrorDeg,
                    s.hit ? "HIT" : "MISS", s.ready ? "RDY" : "-", s.busV));
        }
    }

    private void addSuggestionLines(String tag, BandFit[] fits) {
        if (fits.length == 0) {
            return;
        }
        for (BandFit f : fits) {
            if (!f.valid) {
                telemetry.addLine(String.format(Locale.US,
                        ">>> %s_MODEL 未拟合（%s），n=%d", tag,
                        f.note.isEmpty() ? "无有效样本" : f.note, f.n));
                continue;
            }
            telemetry.addLine(String.format(Locale.US,
                    ">>> %s_MODEL new PitchModel(%.3f, %.1f, %.1f, %.2f, %.1f)  n=%d R2=%.2f",
                    tag, f.pitchPos, f.minRange, f.maxRange, f.slope, f.intercept,
                    f.n, f.r2));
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

    private Pose2d calibrateViaVision() {
        MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
        List<Pose2d> samples = new ArrayList<>();
        boolean prevA = false;

        while (opModeIsActive()) {
            chassis.stop();
            chassis.update(0, 0, 0);
            RobotPosition.getInstance().update();

            // 标定前：GP1 左摇杆 X 手动平转（与 FullTest 相同：推右→顺时针，回中即停在当前角度）
            double yawRate = -gamepad1.left_stick_x * Math.toRadians(maxYawRateDegPerSec);
            turret.updateManual(yawRate, measurePitchPos, measurePitchPos, 0, 0, false, false);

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
    private Pose2d sampleVisionMean() {
        return sampleVisionMean(false);
    }

    /**
     * {@link #sampleVisionMean()} 的带炮台保持版本。
     *
     * @param holdTurretZero true 时采样期间持续下发炮台 yaw=0（A 键“定位+炮台同时校准”，
     *                       调用前已就地零位）；GP1.X 中途重校时传 false
     */
    private Pose2d sampleVisionMean(boolean holdTurretZero) {
        MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
        List<Pose2d> samples = new ArrayList<>();
        long startMs = System.currentTimeMillis();

        while (opModeIsActive()) {
            // 采样期间底盘必须静止：持续下发零速并推进里程计
            chassis.stop();
            chassis.update(0, 0, 0);
            if (holdTurretZero) {
                // 已在按下 A 时就地零位，这里以 0 为目标保持炮台不动
                turret.update(0.0, measurePitchPos, measurePitchPos, 0, 0, false, false);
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
}
