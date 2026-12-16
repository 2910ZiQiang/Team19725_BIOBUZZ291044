package org.firstinspires.ftc.teamcode.OpModes.CompetitionOpmode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Turret.YawController;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 红方整车完整功能测试：平台逻辑与 {@link TeleOpRed} 完全相同
 * （继承 {@link TeleOpMainBase}，底盘 / 吃球 / 炮台自动与手动瞄准 / 发射），
 * 唯一区别是<b>启动后先做一次校准</b>，再进入正常遥操循环。
 *
 * <p><b>启动校准（与 {@code AimModelCalibrationTuner} 相同的方法）</b>
 * <ol>
 *   <li>启动后底盘保持静止，可用 GP1 左摇杆 X 将炮台平转到机械正前方
 *       （推右=顺时针，回中即停在当前角度）；</li>
 *   <li>按 A：把炮台<b>就地零位</b>（当前指向 = yaw 0），随后在采样窗口内保持炮台为 0；</li>
 *   <li>同一时刻采集 {@link #CALIB_DURATION_MS} 毫秒内所有 HIVE 有效的 MT1 位姿均值
 *       （位置算术平均 / 朝向圆周平均），作为初始位姿写入 {@link RobotPosition}；</li>
 *   <li>采样窗口内无任何有效帧时提示重按 A；校准返回后进入正常 TeleOp 循环。</li>
 * </ol>
 */
@TeleOp(name = "TeleOpRedCalibrated", group = "TeleOp")
public class TeleOpRedCalibrated extends TeleOpMainBase {

    /** 视觉均值采样时长（毫秒） */
    public static int CALIB_DURATION_MS = 2000;
    /** 校准期间下发的俯仰舵机位置（不参与校准，仅保持机构静止） */
    private static final double CALIB_PITCH = 0.5;
    /** 校准循环节拍（毫秒），避免压垮 Limelight/Pinpoint 总线 */
    private static final int LOOP_PERIOD_MS = 20;

    public TeleOpRedCalibrated() {
        super(TeamColor.RED);
    }

    @Override
    protected Pose2d defaultStopPose() {
        return HypParams.StopPoseRed;
    }

    @Override
    protected Pose2d aimGoal(boolean leftTrigger) {
        // 左扳机 → Red_Audience_Down；右扳机 → Red_Audience_Up
        return leftTrigger ? HypParams.RedAudienceDown : HypParams.RedAudienceUp;
    }

    /**
     * 复位键无有效视觉时保持当前定位：启动校准已建立初始位姿，
     * 运行中短暂丢视野不应让定位跳回默认起始点。
     */
    @Override
    protected boolean keepPoseWhenNoVisionOnReset() {
        return true;
    }

    // ==================== 启动校准 ====================

    /**
     * 启动校准：GP1 左摇杆 X 手动平转炮台 → 按 A 同时做「炮台就地零位 + 视觉均值定位」。
     */
    @Override
    protected void onStartCalibration() throws InterruptedException {
        MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
        boolean prevA = false;

        telemetry.addLine("=== Boot Calibration (vision pose + turret zero) ===");
        telemetry.addLine("GP1 left stick X: rotate turret (release = stay)");
        telemetry.addLine("Press A: calibrate pose AND zero turret here");
        telemetry.update();

        while (opModeIsActive()) {
            // 校准期间底盘必须静止：持续下发零速并推进里程计
            chassis.stop();
            chassis.update(0, 0, 0);
            RobotPosition.getInstance().update();

            // 标定前：GP1 左摇杆 X 手动平转（推右→顺时针，回中即停在当前角度）
            double yawRate = -gamepad1.left_stick_x * Math.toRadians(maxYawRateDegPerSec);
            turretBig.updateManual(yawRate, CALIB_PITCH, 0, false);
            turretSmall.updateManual(yawRate, CALIB_PITCH, 0, false);

            // 与 EKF 门控同口径：解算成功且未被拒（MIDDLE / 对侧 TAG 帧的位姿不进均值）
            boolean usable = mt1.isValid() && mt1.isHiveEstimated() && !mt1.isEkfUpdateRejected();
            addCalibrationTelemetry(mt1, usable, 0, -1);

            boolean a = gamepad1.a;
            if (a && !prevA) {
                // 同时校准：炮台就地零位（当前位置 → yaw=0），采样期间持续保持 0
                zeroTurretHere();
                Pose2d mean = sampleVisionMean(true);
                if (mean != null) {
                    RobotPosition.getInstance().ResetPoseTo(mean);
                    telemetry.addData("Calibrated start pose", formatPose(mean));
                    telemetry.update();
                    return;
                }
                telemetry.addLine("No valid samples, press A to retry");
            }
            prevA = a;
            turretBig.setTelemetry();
            turretSmall.setTelemetry();
            telemetry.update();
            sleep(LOOP_PERIOD_MS);
        }
    }

    /**
     * 采集 {@link #CALIB_DURATION_MS} 毫秒的视觉均值位姿，期间底盘静止；
     * {@code holdTurretZero} 为 true 时以 yaw=0 保持炮台不动。
     *
     * @return 位置算术平均 / 朝向圆周平均；窗口内无有效帧返回 {@code null}
     */
    private Pose2d sampleVisionMean(boolean holdTurretZero) throws InterruptedException {
        MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
        List<Pose2d> samples = new ArrayList<>();
        long startMs = System.currentTimeMillis();

        while (opModeIsActive()) {
            chassis.stop();
            chassis.update(0, 0, 0);
            if (holdTurretZero) {
                // 已在按下 A 时就地零位，这里以 0 为目标保持炮台不动
                turretBig.update(0.0, CALIB_PITCH, 0, false);
                turretSmall.update(0.0, CALIB_PITCH, 0, false);
            }
            RobotPosition.getInstance().update();

            long elapsed = System.currentTimeMillis() - startMs;
            boolean usable = mt1.isValid() && mt1.isHiveEstimated() && !mt1.isEkfUpdateRejected();
            if (usable && elapsed < CALIB_DURATION_MS) {
                samples.add(mt1.getPose());
            }
            addCalibrationTelemetry(mt1, usable, samples.size(), elapsed);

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
     * 把两个炮台当前物理位置分别定义为 yaw = 0（就地零位标定）：
     * 以当前绝对编码器角度作为各自的 {@code encoderZeroRad}。
     */
    private void zeroTurretHere() {
        turretBig.yawController.getMeasuredYaw();
        turretSmall.yawController.getMeasuredYaw();
        YawController.bigEncoderZeroRad = turretBig.yawController.getEncoderAngle();
        YawController.smallEncoderZeroRad = turretSmall.yawController.getEncoderAngle();
    }

    /** 校准界面遥测。{@code elapsedMs < 0} 表示尚未开始采样。 */
    private void addCalibrationTelemetry(MT1Localizer mt1, boolean usable, int sampleCount, long elapsedMs) {
        telemetry.addLine("=== Vision Calibration (MT1) ===");
        if (usable) {
            telemetry.addData("Live pose", formatPose(mt1.getPose()));
        } else {
            telemetry.addLine("No valid pose (need valid + hiveEstimated + not EKF-rejected)");
        }
        telemetry.addData("Tag Count", mt1.getTagCount());
        telemetry.addData("Tag Ids", mt1.getTagIds());
        telemetry.addData("Ambiguity (m)", "%.4f", mt1.getAmbiguity());
        telemetry.addData("Hive State", mt1.getHiveState());
        if (elapsedMs < 0) {
            telemetry.addLine("GP1 left stick X: rotate turret");
            telemetry.addLine("Press A: calibrate pose AND zero turret here");
        } else {
            telemetry.addData("Recording", "Active");
            telemetry.addData("Samples", sampleCount);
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
}
