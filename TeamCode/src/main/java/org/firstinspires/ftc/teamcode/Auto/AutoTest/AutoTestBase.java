package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.DashboardFieldPublisher;

/**
 * AutoTest 测试族公共骨架（<b>非比赛程序</b>）。
 *
 * <p>子类只提供：测试名、红/蓝侧开关、是否启用视觉融合、以及一条 Road Runner 轨迹。
 * 本类负责初始化、逐帧推进定位、遥测、超时保护与视觉校准。
 *
 * <p><b>两种模式</b>：
 * <ul>
 *   <li><b>纯规划路径</b>（{@link #visionMode()} = false）：直接构造
 *       {@link MecanumDrive}(Pinpoint 内置里程计)，不依赖 Limelight；</li>
 *   <li><b>规划路径 + 视觉融合</b>（= true）：用 {@link RobotPosition} 初始化
 *       Pinpoint + Limelight + 自适应 EKF；运行中若扫到 AprilTag，立刻用视觉解算位姿
 *       校准自身定位（{@link RobotPosition#ResetPoseTo}），<b>但不改变动作队列</b>——
 *       轨迹照常执行，不会停车或重新规划。</li>
 * </ul>
 */
public abstract class AutoTestBase extends LinearOpMode {

    /** 测试名（遥测与 Dashboard 显示） */
    protected abstract String testName();

    /** true = 启用视觉融合 + AprilTag 即时校准 */
    protected abstract boolean visionMode();

    /** true = 蓝方半场（起始位姿与路径按 x 轴镜像） */
    protected abstract boolean blueSide();

    /** 构建本测试的轨迹（起点由基类按红/蓝给定） */
    protected abstract Action buildRoute(MecanumDrive drive, Pose2d start, boolean blue);

    // ---------------- 运行时状态 ----------------
    private MecanumDrive drive;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean visionActive;
    private String visionNote = "";

    private double maxSpeed;
    private int visionFixes;
    private int visionRejected;
    private int lastTagCount;
    private double lastFixMs = -1e9;
    private double lastFixIn;
    private double lastFixDeg;

    private static final PoseVelocity2d STOP = new PoseVelocity2d(new Vector2d(0, 0), 0);

    @Override
    public final void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        final boolean blue = blueSide();
        final Pose2d start = blue ? HypParams.startPoseBlue : HypParams.startPoseRed;
        final boolean wantVision = visionMode();

        MecanumDrive.useAutoProfile();
        initDrive(start, blue, wantVision);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("==== " + testName() + " ====");
            telemetry.addLine("组别：" + (wantVision ? "规划路径 + 视觉融合定位" : "规划路径（Pinpoint 里程计）"));
            telemetry.addLine("场地：比赛场地，红/蓝" + (blue ? "蓝" : "红") + "方半场");
            telemetry.addLine();
            telemetry.addLine("请将机器人摆在起始位姿：");
            telemetry.addLine(String.format("  x=%.1f  y=%.1f  heading=%.1f°",
                    start.position.x, start.position.y, Math.toDegrees(start.heading.toDouble())));
            telemetry.addLine();
            telemetry.addLine("按 START 开始；测试中请勿触碰机器人");
            telemetry.addLine("保护超时：" + AutoTestConfig.TIME_LIMIT_S + " s");
            if (visionActive) {
                telemetry.addLine("视觉：已启用（扫到 AprilTag 即校准，不打断轨迹）");
            } else if (wantVision) {
                telemetry.addLine("视觉不可用：" + visionNote);
                telemetry.addLine("已退回 Pinpoint 里程计，测试继续");
            }
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        timer.reset();
        updatePose();

        Action route = buildRoute(drive, start, blue);
        TelemetryPacket packet = new TelemetryPacket();
        boolean done = false;

        while (opModeIsActive()) {
            updatePose();
            if (visionActive) {
                maybeCorrectVision(timer.milliseconds());
            }
            if (!done) {
                // Road Runner Action.run：true = 仍在运行，false = 已完成。
                done = !route.run(packet);
                packet = new TelemetryPacket();
            }
            trackSpeed();

            double elapsed = timer.seconds();
            showTelemetry(elapsed, done);

            if (done) {
                holdPositions();
                break;
            }
            if (elapsed > AutoTestConfig.TIME_LIMIT_S) {
                drive.setDrivePowers(STOP);
                telemetry.addLine("!! 超过保护超时，已停车 !!");
                telemetry.update();
                break;
            }
        }

        drive.setDrivePowers(STOP);
    }

    /** 初始化底盘：视觉组走融合定位，失败或纯路径组走 Pinpoint 内置里程计。 */
    private void initDrive(Pose2d start, boolean blue, boolean wantVision) {
        // 每次 init 都清空 Dashboard 轨迹历史，防止上一局（包括 Vision 组）的灰色 polyline 残留
        DashboardFieldPublisher.reset();

        if (wantVision) {
            try {
                RobotPosition.RobotPositioninit(
                        hardwareMap, start, blue ? TeamColor.BLUE : TeamColor.RED);
                drive = RobotPosition.getInstance().getDrive();
                if (drive == null) {
                    throw new IllegalStateException("RobotPositioninit 未创建 drive");
                }
                visionActive = true;
                return;
            } catch (RuntimeException e) {
                visionNote = e.getClass().getSimpleName()
                        + (e.getMessage() != null ? ": " + e.getMessage() : "");
                RobotLog.ee("AutoTest", "融合定位初始化失败：" + visionNote, e);
            }
        }
        drive = new MecanumDrive(hardwareMap, start);
        visionActive = false;
    }

    /**
     * 逐帧推进定位 + 发布 Dashboard Field。
     * 融合组走 RobotPosition（publish 已在 update() 末尾），纯路径组直接
     * 推进 MecanumDrive 后在本方法补 publish。
     */
    private void updatePose() {
        if (visionActive) {
            RobotPosition.getInstance().update();
        } else {
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            PoseVelocity2d v = drive.getLastVelocity();
            if (v != null) {
                double theta = pose.heading.toDouble();
                double vxB = v.linearVel.x, vyB = v.linearVel.y;
                double vxF = vxB * Math.cos(theta) - vyB * Math.sin(theta);
                double vyF = vxB * Math.sin(theta) + vyB * Math.cos(theta);
                DashboardFieldPublisher.publish(pose, v, vxF, vyF);
            } else {
                DashboardFieldPublisher.publish(pose, v, 0, 0);
            }
        }
    }

    /**
     * 扫到 AprilTag 时立即校准自身定位。
     *
     * <p><b>不影响底盘移动</b>：只回写定位器位姿（{@link RobotPosition#ResetPoseTo}），
     * 不改动作队列、不停车、不重新规划；当前轨迹继续按原计划执行。
     */
    private void maybeCorrectVision(double nowMs) {
        MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
        lastTagCount = mt1.getTagCount();
        if (!mt1.isValid() || lastTagCount < AutoTestConfig.VISION_MIN_TAGS) {
            return;
        }
        if (!mt1.isReliable(AutoTestConfig.VISION_MAX_AMBIGUITY)) {
            visionRejected++;
            return;
        }
        if (nowMs - lastFixMs < AutoTestConfig.VISION_REFRESH_MS) {
            return;
        }
        Pose2d visionPose = mt1.getPose();
        if (visionPose == null) {
            return;
        }
        Pose2d current = drive.localizer.getPose();
        double dist = Math.hypot(
                visionPose.position.x - current.position.x,
                visionPose.position.y - current.position.y);
        double dThetaDeg = Math.toDegrees(normalizeRad(
                visionPose.heading.toDouble() - current.heading.toDouble()));
        if (dist > AutoTestConfig.VISION_MAX_SNAP_IN
                || Math.abs(dThetaDeg) > AutoTestConfig.VISION_MAX_SNAP_DEG) {
            // 修正量过大：多半是标签误识别或坐标跳变，拒绝本次，避免把定位带偏
            visionRejected++;
            return;
        }
        RobotPosition.getInstance().ResetPoseTo(visionPose);
        visionFixes++;
        lastFixMs = nowMs;
        lastFixIn = dist;
        lastFixDeg = dThetaDeg;
    }

    private void trackSpeed() {
        PoseVelocity2d v = drive.getLastVelocity();
        if (v != null) {
            double s = Math.hypot(v.linearVel.x, v.linearVel.y);
            if (s > maxSpeed) {
                maxSpeed = s;
            }
        }
    }

    /** 轨迹结束后保持遥测 1.2 s（不驱动），便于观察停稳过程与最终位姿。 */
    private void holdPositions() {
        drive.setDrivePowers(STOP);
        double t0 = timer.seconds();
        while (opModeIsActive() && timer.seconds() - t0 < 1.2) {
            updatePose();
            showTelemetry(timer.seconds(), true);
            sleep(20);
        }
    }

    private void showTelemetry(double elapsed, boolean done) {
        Pose2d pose = drive.localizer.getPose();
        PoseVelocity2d v = drive.getLastVelocity();
        double speed = v == null ? 0 : Math.hypot(v.linearVel.x, v.linearVel.y);
        double omega = v == null ? 0 : v.angVel;

        telemetry.addLine("==== " + testName() + (done ? " · 已完成" : "") + " ====");
        telemetry.addData("Elapsed(s)", String.format("%.2f / %.0f", elapsed, AutoTestConfig.TIME_LIMIT_S));
        telemetry.addData("Pose x,y", String.format("%.1f, %.1f", pose.position.x, pose.position.y));
        telemetry.addData("Heading(deg)", String.format("%.1f", Math.toDegrees(pose.heading.toDouble())));
        telemetry.addData("Speed(in/s)", String.format("%.1f", speed));
        telemetry.addData("Speed max(in/s)", String.format("%.1f", maxSpeed));
        telemetry.addData("Omega(rad/s)", String.format("%.2f", omega));
        telemetry.addData("Mode", visionActive ? "Fusion + AprilTag" : "Pinpoint");
        if (visionActive) {
            telemetry.addData("Vision tags", lastTagCount);
            telemetry.addData("Vision fixes / rejected", visionFixes + " / " + visionRejected);
            telemetry.addData("Last fix in / deg", String.format("%.1f / %.1f", lastFixIn, lastFixDeg));
        }
        telemetry.update();

        TelemetryPacket p = new TelemetryPacket();
        p.put("x", pose.position.x);
        p.put("y", pose.position.y);
        p.put("heading_deg", Math.toDegrees(pose.heading.toDouble()));
        p.put("speed", speed);
        p.put("speed_max", maxSpeed);
        p.put("vision_fixes", visionFixes);
        FtcDashboard.getInstance().sendTelemetryPacket(p);
    }

    /** 角度归一化到 (-π, π]。 */
    private static double normalizeRad(double rad) {
        double r = rad % (2 * Math.PI);
        if (r > Math.PI) {
            r -= 2 * Math.PI;
        } else if (r <= -Math.PI) {
            r += 2 * Math.PI;
        }
        return r;
    }
}
