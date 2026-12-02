package org.firstinspires.ftc.teamcode.Auto.AutoPathTest;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RoadRunner.Drawing;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

import java.util.Locale;

/**
 * 路径测试程序基类：<b>只测路径</b>，不碰任何机构，<b>只用 Pinpoint</b>。
 *
 * <h2>为什么不用 {@code Actions.runBlocking}</h2>
 * 本类自己跑主循环，是为了在每一帧把三样东西画进<b>同一个</b> {@link TelemetryPacket}：
 * <ol>
 *   <li><b>路径规划</b>——{@link Action#preview(Canvas)} 画出全部规划轨迹
 *       （半透明绿 {@code #4CAF507A}）；</li>
 *   <li><b>当前位置</b>——{@link Action#run(TelemetryPacket)} 内部画出实际机器人
 *       （蓝 {@code #3F51B5}）、目标机器人（绿 {@code #4CAF50}）与已走过的轨迹
 *       （青 {@code #00BCD4}）；</li>
 *   <li><b>自检指标</b>——本帧规划图元数、定位图元数、累计帧数。</li>
 * </ol>
 *
 * <p><b>为什么必须同包发送：</b>FTC Dashboard 场地图每帧只渲染<b>最后收到</b>的那个
 * packet 的 {@code fieldOverlay}，任何第二个 packet（包括
 * {@code FtcDashboard.getTelemetry().update()} 发出的空包）都会把已经画好的
 * 轨迹和机器人覆盖掉。所以本类：
 * <ul>
 *   <li>每帧<b>只发一个</b> {@code sendTelemetryPacket}；</li>
 *   <li>文本遥测走 Driver Station 的 {@code telemetry}，<b>不</b>混进
 *       {@code MultipleTelemetry}（否则 {@code update()} 会发空包擦掉场地图）。</li>
 * </ul>
 *
 * <h2>起点任意</h2>
 * 起点由 {@link #START_X_IN} / {@link #START_Y_IN} / {@link #START_HEADING_DEG}
 * 给出，可以在 FTC Dashboard 的 {@code PathTestBase} 面板里改。路径本身以起点为
 * 原点展开，与比赛起始位姿无关，也不需要任何赛前标定。
 *
 * <h2>只用 Pinpoint</h2>
 * 定位器由 {@code new MecanumDrive(hardwareMap, startPose)} 内部构造为
 * {@code PinpointLocalizer}，<b>不启用</b> Limelight / 视觉融合。
 */
@Config
public abstract class PathTestBase extends LinearOpMode {

    /** 起点 X 坐标（英寸，世界系）。任意填，程序会把车头先摆到世界 +X 方向。 */
    public static double START_X_IN = 0.0;

    /** 起点 Y 坐标（英寸，世界系）。 */
    public static double START_Y_IN = 0.0;

    /** 起点航向（度，逆时针为正）。 */
    public static double START_HEADING_DEG = 0.0;

    /** 单次运行的最长时间（秒），超时强制停车。 */
    public static double TIME_LIMIT_S = 60.0;

    /** init 阶段是否把规划路径预画到 Dashboard 场地图上。 */
    public static boolean PREVIEW_ON_INIT = true;

    /** 测试结束时保持位姿的时长（秒）。 */
    public static double HOLD_S = 1.5;

    private static final String TAG = "PathTest";

    private static final PoseVelocity2d STOP =
            new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0);

    /** 测试名，用于遥测与日志。 */
    protected abstract String testName();

    /** 构建本测试的路径（纯路径，不含任何机构动作）。 */
    protected abstract Action buildRoute(MecanumDrive drive, Pose2d start);

    /** 起点位姿。 */
    protected Pose2d startPose() {
        return new Pose2d(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG));
    }

    @Override
    public final void runOpMode() throws InterruptedException {
        final FtcDashboard dashboard = FtcDashboard.getInstance();
        final Pose2d start = startPose();

        // 自动限速档（轮速 60 in/s），与比赛自动程序一致
        MecanumDrive.useAutoProfile();

        // 只用 Pinpoint：构造器内部 new PinpointLocalizer(hardwareMap, inPerTick, pose)
        final MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        final Action route = buildRoute(drive, start);

        // 预先算一遍规划图元，用于 init 展示与自检基线
        final Canvas planCanvas = new TelemetryPacket().fieldOverlay();
        route.preview(planCanvas);
        final int planOps = planCanvas.getOperations().size();
        final boolean fitsField = PathTestPaths.fitsQuarterField();

        // ---------------- init 阶段 ----------------
        while (!isStarted() && !isStopRequested()) {
            Pose2d now = drive.getPoseEstimate();
            telemetry.addLine("== PathTest: " + testName() + " ==");
            telemetry.addData("start", fmt(start));
            telemetry.addData("pose", fmt(now));
            telemetry.addData("plan ops", planOps);
            telemetry.addData("quarter field", fitsField ? "OK" : "OUT OF RANGE");
            telemetry.addData("time limit", TIME_LIMIT_S + " s");
            telemetry.addLine("起点可在 Dashboard 的 PathTestBase 面板里改");
            telemetry.update();

            if (PREVIEW_ON_INIT) {
                sendInitPacket(dashboard, drive, now, planCanvas, planOps, fitsField);
            }
            sleep(40);
        }
        if (isStopRequested()) {
            return;
        }

        // ---------------- 运行阶段 ----------------
        final ElapsedTime timer = new ElapsedTime();
        timer.reset();

        int frame = 0;
        int planFrames = 0;
        int poseFrames = 0;
        boolean running = true;
        double maxSpeed = 0.0;

        while (opModeIsActive() && !isStopRequested()) {
            // 1) 先推进 Pinpoint，避免 Action 内部重复推进
            PoseVelocity2d vel = drive.updatePoseEstimate();
            Pose2d pose = drive.getPoseEstimate();

            // 2) 每帧只建一个 packet，所有绘制都画在它上面
            TelemetryPacket packet = new TelemetryPacket();
            Canvas c = packet.fieldOverlay();

            // 2a) 路径规划（全部轨迹，半透明绿）
            route.preview(c);
            int opsAfterPreview = c.getOperations().size();
            boolean planSent = opsAfterPreview > 0;

            // 2b) 当前位置（实际机器人 + 目标机器人 + 已走轨迹）
            if (running) {
                running = route.run(packet);
            }
            int opsAfterRun = c.getOperations().size();
            boolean poseSent = opsAfterRun > opsAfterPreview;

            // 2c) 动作结束后继续把当前位置与历史轨迹留在图上
            if (!running) {
                drive.drawPoseHistory(c);
                c.setStroke("#3F51B5");
                Drawing.drawRobot(c, pose);
                poseSent = true;
            }

            if (planSent) {
                planFrames++;
            }
            if (poseSent) {
                poseFrames++;
            }
            frame++;

            double speed = Math.hypot(vel.linearVel.x, vel.linearVel.y);
            maxSpeed = Math.max(maxSpeed, speed);

            // 3) 自检指标 + 状态，全部塞进同一个 packet
            packet.put("test", testName());
            packet.put("frame", frame);
            packet.put("plan_ops", opsAfterPreview);
            packet.put("plan_sent", planSent);
            packet.put("pose_sent", poseSent);
            packet.put("plan_frames", planFrames);
            packet.put("pose_frames", poseFrames);
            packet.put("check", planFrames > 0 && poseFrames > 0 ? "PLAN+POSE OK" : "MISSING");
            packet.put("running", running);
            packet.put("fits_quarter_field", fitsField);
            packet.put("pose_x (in)", pose.position.x);
            packet.put("pose_y (in)", pose.position.y);
            packet.put("pose_heading (deg)", Math.toDegrees(pose.heading.toDouble()));
            packet.put("speed (in/s)", speed);
            packet.put("max_speed (in/s)", maxSpeed);
            packet.put("elapsed (s)", timer.seconds());

            dashboard.sendTelemetryPacket(packet);

            // 4) 文本遥测只走 Driver Station（不混 Dashboard，避免空包擦场地图）
            telemetry.addData("test", testName());
            telemetry.addData("pose", fmt(pose));
            telemetry.addData("speed (in/s)", String.format(Locale.US, "%.1f / max %.1f", speed, maxSpeed));
            telemetry.addData("plan/pose frames", planFrames + " / " + poseFrames);
            telemetry.addData("check", planFrames > 0 && poseFrames > 0 ? "PLAN+POSE OK" : "MISSING");
            telemetry.addData("elapsed (s)", String.format(Locale.US, "%.1f / %.1f", timer.seconds(), TIME_LIMIT_S));
            telemetry.update();

            if (!running) {
                break;
            }
            if (timer.seconds() > TIME_LIMIT_S) {
                RobotLog.ee(TAG, testName() + " 超时 " + TIME_LIMIT_S + " s，强制停车");
                break;
            }
        }

        // ---------------- 收尾 ----------------
        drive.setDrivePowers(STOP);

        // 保持阶段：继续发图，让 Dashboard 上留下最终位姿
        double holdEnd = timer.seconds() + HOLD_S;
        while (opModeIsActive() && !isStopRequested() && timer.seconds() < holdEnd) {
            drive.updatePoseEstimate();
            Pose2d pose = drive.getPoseEstimate();

            TelemetryPacket packet = new TelemetryPacket();
            Canvas c = packet.fieldOverlay();
            route.preview(c);
            drive.drawPoseHistory(c);
            c.setStroke("#3F51B5");
            Drawing.drawRobot(c, pose);

            packet.put("test", testName());
            packet.put("done", true);
            packet.put("check", planFrames > 0 && poseFrames > 0 ? "PLAN+POSE OK" : "MISSING");
            packet.put("plan_frames", planFrames);
            packet.put("pose_frames", poseFrames);
            packet.put("pose_x (in)", pose.position.x);
            packet.put("pose_y (in)", pose.position.y);
            packet.put("pose_heading (deg)", Math.toDegrees(pose.heading.toDouble()));
            packet.put("elapsed (s)", timer.seconds());
            dashboard.sendTelemetryPacket(packet);
            sleep(30);
        }

        // ---------------- 结论 ----------------
        boolean planOk = planFrames > 0;
        boolean poseOk = poseFrames > 0;
        String verdict = (planOk && poseOk)
                ? "PLAN+POSE OK"
                : "MISSING: plan=" + planOk + " pose=" + poseOk;
        RobotLog.ii(TAG, testName() + " 结论 " + verdict
                + " | planFrames=" + planFrames
                + " poseFrames=" + poseFrames
                + " planOps=" + planOps
                + " fits=" + fitsField
                + " maxSpeed=" + maxSpeed);

        telemetry.addLine("== " + testName() + " 结束 ==");
        telemetry.addData("check", verdict);
        telemetry.addData("plan frames", planFrames);
        telemetry.addData("pose frames", poseFrames);
        telemetry.addData("plan ops", planOps);
        telemetry.addData("max speed (in/s)", String.format(Locale.US, "%.1f", maxSpeed));
        telemetry.addData("fits quarter field", fitsField ? "OK" : "OUT OF RANGE");
        telemetry.update();
    }

    /** init 阶段把「起点 + 规划路径」画到 Dashboard 场地图，供摆放确认。 */
    private void sendInitPacket(FtcDashboard dashboard, MecanumDrive drive, Pose2d now,
                                Canvas planCanvas, int planOps, boolean fitsField) {
        TelemetryPacket packet = new TelemetryPacket();
        Canvas c = packet.fieldOverlay();

        // 规划路径：直接复制预计算的图元
        c.getOperations().addAll(planCanvas.getOperations());

        // 当前位置
        drive.drawPoseHistory(c);
        c.setStroke("#3F51B5");
        Drawing.drawRobot(c, now);

        packet.put("init", true);
        packet.put("test", testName());
        packet.put("plan_ops", planOps);
        packet.put("fits_quarter_field", fitsField);
        packet.put("pose_x (in)", now.position.x);
        packet.put("pose_y (in)", now.position.y);
        packet.put("pose_heading (deg)", Math.toDegrees(now.heading.toDouble()));
        dashboard.sendTelemetryPacket(packet);
    }

    private static String fmt(Pose2d p) {
        return String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                p.position.x, p.position.y, Math.toDegrees(p.heading.toDouble()));
    }
}
