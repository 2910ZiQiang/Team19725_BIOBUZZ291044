package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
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
import org.firstinspires.ftc.teamcode.RoadRunner.Drawing;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.DashboardFieldPublisher;
//import org.firstinspires.ftc.teamcode.utility.DriverStationTelemetry;

import com.acmerobotics.dashboard.config.Config;

import java.util.ArrayList;
import java.util.List;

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
@Config
public abstract class AutoTestBase extends LinearOpMode {

    /**
     * 测试名（遥测与 Dashboard 显示）
     */
    protected abstract String testName();

    /**
     * true = 启用视觉融合 + AprilTag 即时校准
     */
    protected abstract boolean visionMode();

    /**
     * true = 蓝方半场（起始位姿与路径按 x 轴镜像）
     */
    protected abstract boolean blueSide();

    /**
     * 构建本测试的轨迹（起点由基类按红/蓝给定）
     */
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

    /**
     * 最近实际走过的轨迹点（给 Dashboard Field 灰色 polyline 用，上限 150 ≈ 3 s）
     */
    private static final int TRAIL_MAX_FRAMES = 150;
    private static final double MIN_SEG_INCH = 0.2;
    private final List<Pose2d> trail = new ArrayList<>(TRAIL_MAX_FRAMES + 1);
    private Pose2d lastTrailPose = null;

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
        trail.clear();
        lastTrailPose = null;
        boolean done = false;

        while (opModeIsActive()) {
            // 1. 推进定位（纯路径组在本方法末尾用 publish 发这一帧的实际轨迹 + 位姿）
            updatePose();
            if (visionActive) {
                maybeCorrectVision(timer.milliseconds());
            }
            trackSpeed();

            // 2. 构造这一帧的 packet —— 统一承载：规划轨迹 + 实际轨迹 + 当前位姿 + 遥测数值
            TelemetryPacket packet = new TelemetryPacket();
            Canvas c = packet.fieldOverlay();

            // 2a. 画规划轨迹（Road Runner 自带的彩色 polyline）
            //     preview() 的语义就是「把 planned path 画到 fieldOverlay 上」，
            //     独立于 run()；ActionRunner 里也这么调。
            route.preview(c);

            // 2b. 推进轨迹（若还没跑完）
            if (!done) {
                // Road Runner Action.run：true = 仍在运行，false = 已完成。
                done = !route.run(packet);
            }

            // 2c. 画实际走过的灰色轨迹 + 当前机器人位姿
            drawActualTrail(c);
            Pose2d pose = drive.localizer.getPose();
            c.setStroke("#3F51B5");
            Drawing.drawRobot(c, pose);

            // 2d. 本帧遥测数值（Chart 视图用）
            PoseVelocity2d v = drive.getLastVelocity();
            double speed = v == null ? 0 : Math.hypot(v.linearVel.x, v.linearVel.y);
            packet.put("x", pose.position.x);
            packet.put("y", pose.position.y);
            packet.put("heading_deg", Math.toDegrees(pose.heading.toDouble()));
            packet.put("speed", speed);
            packet.put("speed_max", maxSpeed);
            packet.put("vision_fixes", visionFixes);

            // 3. 这一帧的所有 fieldOverlay 与遥测数值一次性发出
            FtcDashboard.getInstance().sendTelemetryPacket(packet);

            // 4. Driver Station 遥测（独立 MultipleTelemetry 链路，不影响 Dashboard Field）
            double elapsed = timer.seconds();
            showDriverStationTelemetry(elapsed, done);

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

    /**
     * 初始化底盘：视觉组走融合定位，失败或纯路径组走 Pinpoint 内置里程计。
     */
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
     * 逐帧推进定位 + 把当前位姿记入实际轨迹历史。
     *
     * <p>纯路径组直接推进 MecanumDrive.updatePoseEstimate()；视觉组走 RobotPosition.update()
     * （内部同样推进里程计 + EKF + 可选视觉校准）。两组最后都在这里把当前 pose 记入 trail——
     * 主循环里的统一 packet 会把 trail 画成灰色 polyline、当前 pose 画成蓝色机器人。
     *
     * <p>注意：本方法<b>不再</b>单独 send TelemetryPacket；所有 fieldOverlay 操作统一在主循环
     * 的同一个 packet 里完成，避免覆盖。
     */
    private void updatePose() {
        if (visionActive) {
            RobotPosition.getInstance().update();
        } else {
            drive.updatePoseEstimate();
        }
        // 两组都在这里记录实际走过的轨迹（用于主循环的 drawActualTrail）
        Pose2d pose = drive.localizer.getPose();
        if (lastTrailPose == null
                || pose.position.minus(lastTrailPose.position).norm() >= MIN_SEG_INCH) {
            trail.add(new Pose2d(pose.position, pose.heading));
            lastTrailPose = pose;
            while (trail.size() > TRAIL_MAX_FRAMES) {
                trail.remove(0);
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

    /**
     * 轨迹结束后保持遥测 1.2 s（不驱动），便于观察停稳过程与最终位姿。
     */
    private void holdPositions() {
        drive.setDrivePowers(STOP);
        double t0 = timer.seconds();
        while (opModeIsActive() && timer.seconds() - t0 < 1.2) {
            updatePose();
            showDriverStationTelemetry(timer.seconds(), true);
            sleep(20);
        }
    }

    /**
     * 把最近实际走过的轨迹（灰色 polyline）画到 Dashboard Field overlay 上。
     */
    private void drawActualTrail(Canvas c) {
        int n = trail.size();
        if (n < 2) {
            return;
        }
        double[] xs = new double[n];
        double[] ys = new double[n];
        for (int i = 0; i < n; i++) {
            Pose2d p = trail.get(i);
            xs[i] = p.position.x;
            ys[i] = p.position.y;
        }
        c.setStroke("#BDC3C7");   // 浅灰 —— 与规划轨迹的彩色形成对比
        c.setStrokeWidth(2);
        c.strokePolyline(xs, ys);
    }

    /**
     * Driver Station 遥测（独立 MultipleTelemetry 链路，不影响 Dashboard Field）。
     */
    private void showDriverStationTelemetry(double elapsed, boolean done) {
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
    }

    /**
     * 角度归一化到 (-π, π]。
     */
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
