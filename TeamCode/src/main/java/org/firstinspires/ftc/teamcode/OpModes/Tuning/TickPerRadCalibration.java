

package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import org.firstinspires.ftc.teamcode.utility.LynxBulkCache;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Controllers.Turret.YawController;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AimGeometry;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * tickPerRad 标定程序（炮台「追瞄」法）。
 *
 * <p><b>原理</b>：炮台始终指向同一球门时，炮台相对车体的转角满足
 * {@code yaw_rel = bearing_field − heading}。若参考时刻炮台相对转角为 0
 * （炮台与车头平行，也即指向球门），之后车体转过 Δθ、炮台编码器变化 ΔT，则
 * {@code tickPerRad = ΔT / yaw_rel}。一次操作得到一个样本，多次操作取均值。
 *
 * <p><b>操作流程</b>
 * <ol>
 *   <li>按住 <b>RT</b>：底盘自动指向 AudienceUp 球门；用 <b>右摇杆 X</b> 把炮台调到
 *       相对车头 0°（视觉上炮台与车头平行，此时也指向球门）；</li>
 *   <li><b>松开 RT</b>：程序冻结参考点（编码器 tick + 航向），并提示开始旋转；</li>
 *   <li>用 <b>左摇杆 X</b> 原地旋转底盘，同时用 <b>右摇杆 X</b> 反向旋转炮台，
 *       使炮台始终指向同一球门；</li>
 *   <li>相对转角达到 {@link #minYawDeg} 后按 <b>Y</b>：记录一个 tickPerRad 样本；</li>
 *   <li>重复上述流程多次，按 <b>B</b>：显示样本均值与标准差，手动填入
 *       {@link YawController#tickPerRad}。</li>
 *   <li>定位漂移时按 <b>A</b>：采集 {@link #CALIB_DURATION_MS} 的 MT1 有效位姿均值并覆盖定位；
 *       复位后参考点作废，需重新执行 RT 流程。</li>
 * </ol>
 *
 * <p>本程序只读定位与编码器，<b>不会</b>修改 {@link YawController#tickPerRad}。
 */
@Config
@TeleOp(name = "TickPerRadCalibration", group = "Tuning")
public class TickPerRadCalibration extends LinearOpMode {

    // ==================== Dashboard 可调参数 ====================

    /** 球门颜色：决定 RT 瞄准的 AudienceUp 球门（改后需重新 Init） */
    public static TeamColor teamColor = TeamColor.RED;

    /** 标定期间炮台俯仰（舵机位置 [0,1]），与 tickPerRad 无关，只为让炮口姿态稳定 */
    public static double pitchBig = 0.5;
    public static double pitchSmall = 0.5;

    /** 右摇杆 X 满偏对应的炮台角速度 (deg/s)：需不小于底盘原地旋转速度，才追得住 */
    public static double maxYawRateDegPerSec = 90.0;

    /** 单个样本要求的最小相对转角 (deg)：太小则编码器量化与视觉噪声占比过高 */
    public static double minYawDeg = 15.0;

    /** 最多保留的样本数（超出丢最旧） */
    public static int maxSamples = 50;

    /** 按 A 视觉复位时的 MT1 均值采样时长 (ms) */
    public static int CALIB_DURATION_MS = 2000;

    /** 视觉复位采样循环周期 (ms)：20 ms≈50 Hz，降低 USB/总线压力 */
    private static final int LOOP_PERIOD_MS = 20;

    // ==================== 部件 ====================

    private Chassis chassis;
    private Turret turret;

    // ==================== 运行时状态 ====================

    /** 单次测量样本 */
    private static final class Sample {
        final double tickPerRad;
        final double deltaTicks;
        final double yawDeg;

        Sample(double tickPerRad, double deltaTicks, double yawDeg) {
            this.tickPerRad = tickPerRad;
            this.deltaTicks = deltaTicks;
            this.yawDeg = yawDeg;
        }
    }

    private final List<Sample> samples = new ArrayList<>();
    private double meanTickPerRad = Double.NaN;
    private double stdTickPerRad = Double.NaN;

    /** 参考点：RT 最后一个按住帧的编码器 tick */
    private double refTicks = Double.NaN;
    /** 参考已冻结，可以按 Y 记录 */
    private boolean refArmed = false;
    /** 上一帧是否按住 RT，用于检测松开（冻结参考） */
    private boolean wasAiming = false;

    private boolean lastY = false;
    private boolean lastB = false;
    private boolean lastA = false;
    private String hint = "Hold RT to aim chassis";

    @Override
    public void runOpMode() throws InterruptedException {
        LynxBulkCache.installAuto(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        chassis = new Chassis(hardwareMap, teamColor, new ActionRunner(), telemetry, resetPose());
        turret = new Turret(hardwareMap, telemetry);
        turret.stop();

        telemetry.addLine("=== TickPerRad Calibration ===");
        telemetry.addLine("1) Hold RT: chassis aims at goal; right stick X -> turret to 0deg");
        telemetry.addLine("2) Release RT: reference frozen");
        telemetry.addLine("3) Left stick X: rotate chassis; right stick X: keep turret on goal");
        telemetry.addLine("4) Press Y: record sample; Press B: average");
        telemetry.addLine("A: reset pose to vision mean (clears reference)");
        telemetry.update();

        waitForStart();
        turret.stop();

        while (opModeIsActive()) {
            Pose2d pose = RobotPosition.getInstance().update();
            Pose2d goal = teamGoal();
            double rawTicks = turret.yawController.motor.getCurrentPosition();
            double heading = pose.heading.toDouble();

            boolean aiming = gamepad1.right_trigger > 0.5;

            // ---- 底盘：RT 按住 → 自动指向球门；松开 → 左摇杆 X 原地旋转 ----
            if (aiming) {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, goal);
            } else {
                chassis.update(0, 0, gamepad1.left_stick_x);
            }

            // ---- 炮台：右摇杆 X 手动旋转（归零 / 追瞄共用）----
            double yawRate = -gamepad1.right_stick_x * Math.toRadians(maxYawRateDegPerSec);
            turret.updateManual(yawRate, clamp01(pitchBig), clamp01(pitchSmall), 0, 0, false, false);

            // ---- 参考点：按住 RT 时持续刷新；松开的瞬间冻结 ----
            if (aiming) {
                refTicks = rawTicks;
                refArmed = false;
                wasAiming = true;
            } else if (wasAiming) {
                refArmed = true;
                wasAiming = false;
                hint = "Reference frozen: rotate chassis + turret, then Y";
            }

            // ---- 当前所需相对转角（由位姿/球门解算，不依赖编码器）----
            double yawReq = turretYawRequired(pose, goal);
            double yawReqDeg = Math.toDegrees(yawReq);
            double deltaTicks = Double.isNaN(refTicks) ? Double.NaN : rawTicks - refTicks;

            // ---- Y：记录一个样本 ----
            if (gamepad1.y && !lastY) {
                if (aiming) {
                    hint = "Release RT before pressing Y";
                } else if (!refArmed || Double.isNaN(refTicks)) {
                    hint = "No reference: hold RT, set turret to 0, then release RT";
                } else if (Math.abs(yawReqDeg) < minYawDeg) {
                    hint = String.format(Locale.US,
                            "Rotate more: |yaw|=%.1fdeg < %.1fdeg",
                            Math.abs(yawReqDeg), minYawDeg);
                } else if (Math.abs(yawReqDeg) > Math.toDegrees(YawController.yawRange) * 0.98) {
                    hint = "Beyond turret range: rotate the other way";
                } else if (!Double.isFinite(deltaTicks) || Math.abs(deltaTicks) < 1e-6) {
                    hint = "Invalid sample: encoder did not move";
                } else {
                    double tpr = deltaTicks / yawReq;
                    if (Double.isFinite(tpr)) {
                        samples.add(new Sample(tpr, deltaTicks, yawReqDeg));
                        while (samples.size() > maxSamples) {
                            samples.remove(0);
                        }
                        hint = String.format(Locale.US, "Recorded #%d: tickPerRad=%.2f",
                                samples.size(), tpr);
                    } else {
                        hint = "Invalid sample: tickPerRad not finite";
                    }
                    // 本次结束：清参考，下一轮需重新 RT
                    refTicks = Double.NaN;
                    refArmed = false;
                }
            }

            // ---- B：取均值 ----
            if (gamepad1.b && !lastB) {
                computeMean();
                hint = samples.isEmpty()
                        ? "No samples yet"
                        : String.format(Locale.US, "Mean tickPerRad=%.2f (n=%d)",
                        meanTickPerRad, samples.size());
            }
            // ---- A：视觉复位（采样 MT1 均值覆盖定位）----
            if (gamepad1.a && !lastA) {
                if (resetPoseToVision()) {
                    // 位姿被覆盖，旧参考点失效，必须重新执行 RT 流程
                    refTicks = Double.NaN;
                    refArmed = false;
                    wasAiming = false;
                    hint = "Pose reset to vision: re-run RT reference";
                } else {
                    hint = "Vision reset failed: no valid MT1 frames";
                }
            }
            lastY = gamepad1.y;
            lastB = gamepad1.b;
            lastA = gamepad1.a;

            // ---- 遥测 ----
            telemetry.addLine("=== TickPerRad Calibration ===");
            telemetry.addData("Pose", "%.1f, %.1f, %.1f deg",
                    pose.position.x, pose.position.y, Math.toDegrees(heading));
            telemetry.addData("Goal (AudienceUp)", "(%.1f, %.1f)",
                    goal.position.x, goal.position.y);
            telemetry.addData("RT", aiming ? "AIMING (set turret to 0)" : "released");
            telemetry.addData("Raw ticks", "%.0f", rawTicks);
            telemetry.addData("Ref ticks", Double.isNaN(refTicks)
                    ? "n/a" : String.format(Locale.US, "%.0f", refTicks));
            telemetry.addData("Delta ticks", Double.isNaN(deltaTicks)
                    ? "n/a" : String.format(Locale.US, "%.0f", deltaTicks));
            telemetry.addData("Yaw required (deg)", "%.1f", yawReqDeg);

            double live = Double.NaN;
            if (refArmed && Double.isFinite(deltaTicks)
                    && Math.abs(yawReqDeg) >= minYawDeg) {
                live = deltaTicks / yawReq;
            }
            telemetry.addData("Live tickPerRad", Double.isFinite(live)
                    ? String.format(Locale.US, "%.2f", live) : "n/a");
            telemetry.addData("Samples", samples.size());
            telemetry.addData("Mean / std", samples.isEmpty()
                    ? "n/a" : String.format(Locale.US, "%.2f / %.2f",
                    meanTickPerRad, stdTickPerRad));
            telemetry.addData("Current YawController.tickPerRad", "%.2f",
                    YawController.tickPerRad);
            telemetry.addData("Hint", hint);

            int from = Math.max(0, samples.size() - 6);
            for (int i = from; i < samples.size(); i++) {
                Sample s = samples.get(i);
                telemetry.addData("Sample " + (i + 1), "%.2f (dT=%.0f, yaw=%.1fdeg)",
                        s.tickPerRad, s.deltaTicks, s.yawDeg);
            }
            turret.setTelemetry();
            telemetry.update();
        }

        chassis.stop();
        chassis.update(0, 0, 0);
        turret.stop();
        telemetry.addLine("========== FINAL ==========");
        telemetry.addData("Mean / std", samples.isEmpty()
                ? "n/a" : String.format(Locale.US, "%.2f / %.2f",
                meanTickPerRad, stdTickPerRad));
        telemetry.update();
    }

    // ==================== 计算 ====================

    /**
     * 炮台继续指向球门所需的相对车体转角（rad，逆时针为正）。
     *
     * <p>观察点取两发射器安装点的中点（与 {@code Turret} BOTH 模式的中心同口径），
     * 只需位姿与球门坐标，不需要编码器，因此与当前 tickPerRad 无关。
     */
    private static double turretYawRequired(Pose2d pose, Pose2d goal) {
        Vector2D big = AimGeometry.shooterGroundPos(pose, Turret.RelPosBig);
        Vector2D small = AimGeometry.shooterGroundPos(pose, Turret.RelPosSmall);
        double cx = (big.getX() + small.getX()) * 0.5;
        double cy = (big.getY() + small.getY()) * 0.5;
        double bearing = Math.atan2(goal.position.y - cy, goal.position.x - cx);
        return Vector2D.normalizeAngle(bearing - pose.heading.toDouble());
    }

    /**
     * 按 A：采集 {@link #CALIB_DURATION_MS} 毫秒内 MT1 有效位姿的均值并覆盖当前定位
     * （与 {@code AimModelCalibrationTuner} 同口径：有效 = {@code isValid && hiveEstimated
     * && !isEkfUpdateRejected}）。采样期间底盘与炮台保持静止。
     *
     * @return true = 已用均值复位；false = 窗口内无有效帧，位姿保持不变
     */
    private boolean resetPoseToVision() throws InterruptedException {
        MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
        List<Pose2d> poses = new ArrayList<>();
        long startMs = System.currentTimeMillis();

        while (opModeIsActive()) {
            chassis.stop();
            chassis.update(0, 0, 0);
            // 保持当前炮台目标（零角速度），避免采样期间炮台继续转动
            turret.updateManual(0, clamp01(pitchBig), clamp01(pitchSmall), 0, 0, false, false);
            RobotPosition.getInstance().update();

            long elapsed = System.currentTimeMillis() - startMs;
            boolean usable = mt1.isValid() && mt1.isHiveEstimated() && !mt1.isEkfUpdateRejected();
            if (usable && elapsed < CALIB_DURATION_MS) {
                poses.add(mt1.getPose());
            }

            telemetry.addLine("=== Vision reset (MT1) ===");
            telemetry.addData("Usable frame", usable);
            telemetry.addData("Samples", poses.size());
            telemetry.addData("Time left (ms)", Math.max(0, CALIB_DURATION_MS - elapsed));
            turret.setTelemetry();
            telemetry.update();

            if (elapsed >= CALIB_DURATION_MS) {
                break;
            }
            sleep(LOOP_PERIOD_MS);
        }

        if (poses.isEmpty()) {
            return false;
        }
        RobotPosition.getInstance().ResetPoseTo(computeMeanPose(poses));
        return true;
    }

    /** 位置算术平均，朝向圆周平均 */
    private static Pose2d computeMeanPose(List<Pose2d> samples) {
        double sumX = 0, sumY = 0, sumSin = 0, sumCos = 0;
        for (Pose2d p : samples) {
            sumX += p.position.x;
            sumY += p.position.y;
            sumSin += Math.sin(p.heading.toDouble());
            sumCos += Math.cos(p.heading.toDouble());
        }
        return new Pose2d(sumX / samples.size(), sumY / samples.size(),
                Math.atan2(sumSin, sumCos));
    }

    /** 样本均值 / 样本标准差（n − 1） */
    private void computeMean() {
        if (samples.isEmpty()) {
            meanTickPerRad = Double.NaN;
            stdTickPerRad = Double.NaN;
            return;
        }
        double sum = 0;
        for (Sample s : samples) {
            sum += s.tickPerRad;
        }
        double mean = sum / samples.size();
        double var = 0;
        for (Sample s : samples) {
            double d = s.tickPerRad - mean;
            var += d * d;
        }
        meanTickPerRad = mean;
        stdTickPerRad = samples.size() > 1 ? Math.sqrt(var / (samples.size() - 1)) : 0.0;
    }

    // ==================== 工具 ====================

    /** @return RT 瞄准的球门：本队 AudienceUp */
    private static Pose2d teamGoal() {
        return teamColor == TeamColor.BLUE
                ? HypParams.BlueAudienceUp : HypParams.RedAudienceUp;
    }

    private Pose2d resetPose() {
        return teamColor == TeamColor.RED ? HypParams.ResetPoseRed : HypParams.ResetPoseBlue;
    }

    /** 仰角舵机位置钳到行程 [0, 1] */
    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}
