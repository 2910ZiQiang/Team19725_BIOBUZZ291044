package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 铲尖入球速度标定程序。
 *
 * <p><b>用途</b>：铲子前端为弧形，取球时受球体阻力影响，速度为 0 时无法进入取球点。
 * 本程序自动标定「铲尖刚好完全进入取球点边框」时机器所保持的最小线速度。
 *
 * <p><b>重要说明</b>：本标定程序是独立工具，**不修改任何其他代码**。
 * 所有底盘动作的末速度保持 Road Runner 默认的 0。标定结果仅作为将来优化
 * 取球段轨迹 profile 的参考值（例如给自动取球段设置一个保持速度下限）。
 *
 * <p><b>流程</b>（以红队 EatPoint1 = (24, -72) 为例）：
 * <ol>
 *   <li>先开到取球点 approachDistIn（默认 30 in）外，车头朝向取球点方向</li>
 *   <li>放下铲子，等 shovelWaitMs（默认 800 ms）让伺服到位</li>
 *   <li>以 calibSpeed（默认 15 in/s）profile 速度直线驶向取球点</li>
 *   <li>每帧计算铲尖坐标：tipX = chassisX + cos(heading) × shovelDownHalfLengthIn()，
 *       铲尖与取球点距离 < tipToleranceIn（默认 0.8 in ≈ 2 cm）时触发</li>
 *   <li>触发瞬间读取 MecanumDrive.getLastVelocity().linearVel.norm() → Dashboard 显示，停车结束</li>
 * </ol>
 *
 * <p><b>Dashboard 可调参数</b>（本类已 {@code @Config}）：
 * <ul>
 *   <li>{@code TEAM} — 0 = RED, 1 = BLUE</li>
 *   <li>{@code EAT_POINT_INDEX} — 1 或 2</li>
 *   <li>{@code approachDistIn} — approach 起点到取球点距离，默认 30 in</li>
 *   <li>{@code calibSpeed} — 标定段 profile 速度 in/s，默认 15，从大到小试</li>
 *   <li>{@code tipToleranceIn} — 铲尖到达判定容差，默认 0.8 in</li>
 *   <li>{@code shovelWaitMs} — 放铲后伺服等待时间，默认 800 ms</li>
 * </ul>
 */
@Config
@Autonomous(name = "EatPointSpeedCalib", group = "Calib")
public class EatPointSpeedCalib extends LinearOpMode {

    // ==================== Dashboard 参数 ====================

    /** 0 = RED, 1 = BLUE */
    public static int TEAM = 0;

    /** 取球点序号（队伍侧的两个取球点）：1 或 2 */
    public static int EAT_POINT_INDEX = 1;

    /** approach 起点到取球点的直线距离（英寸），默认 30 in */
    public static double approachDistIn = 30.0;

    /** 标定段 profile 速度（in/s），默认 15。从大到小逐步降低，找到刚好能进的最低速度 */
    public static double calibSpeed = 15.0;

    /** 铲尖到取球点的到达判定容差（英寸）。默认 0.8 in ≈ 2 cm */
    public static double tipToleranceIn = 0.8;

    /** 放下铲子后等待伺服到位的时间（毫秒） */
    public static long shovelWaitMs = 800;

    // ==================== 状态机 ====================

    private enum CalibState {
        GO_TO_APPROACH,
        WAIT_SERVO,
        CALIB_RUN,
        DONE
    }

    // ==================== 运行时字段 ====================

    private TeamColor teamColor;
    private MecanumDrive drive;
    private Sweeper sweeper;
    private RobotPosition rp;

    private Vector2D targetEatPoint;
    private Pose2d approachStartPose;
    private double shovelTipOffset;
    private Pose2d calibStartPose;

    /** 到达瞬间记录的线速度（in/s）；-1 表示 forward 轨迹跑完铲尖仍未到达 */
    private double recordedSpeed = -1;

    @Override
    public void runOpMode() {
        teamColor = (TEAM == 1) ? TeamColor.BLUE : TeamColor.RED;
        rp = RobotPosition.getInstance();
        drive = rp.getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        shovelTipOffset = HypParams.shovelDownHalfLengthIn();

        targetEatPoint = pickEatPoint(teamColor, EAT_POINT_INDEX);
        approachStartPose = computeApproachStart(teamColor, targetEatPoint, approachDistIn, shovelTipOffset);

        telemetry.addLine("===== EatPointSpeedCalib =====");
        telemetry.addData("Team", teamColor);
        telemetry.addData("EatPoint", targetEatPoint);
        telemetry.addData("ApproachStart", approachStartPose);
        telemetry.addData("ShovelTipOffset(in)", shovelTipOffset);
        telemetry.addData("CalibSpeed(in/s)", calibSpeed);
        telemetry.addData("TipTol(in)", tipToleranceIn);
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) return;

        CalibState state = CalibState.GO_TO_APPROACH;
        long waitStartMs = 0;

        while (opModeIsActive()) {
            drive.updatePoseEstimate();
            Pose2d current = rp.getPose2d();
            sweeper.update();
            reportRealtime(current, targetEatPoint);

            switch (state) {
                case GO_TO_APPROACH: {
                    MecanumDrive.PARAMS.maxWheelVel = 80;
                    MecanumDrive.PARAMS.minProfileAccel = -80;
                    MecanumDrive.PARAMS.maxProfileAccel = 80;
                    Action toApproach = drive.actionBuilder(current, 80)
                            .strafeToLinearHeading(approachStartPose.position, approachStartPose.heading.toDouble())
                            .build();
                    runActionBlocking(toApproach);
                    state = CalibState.WAIT_SERVO;
                    waitStartMs = System.currentTimeMillis();
                    break;
                }

                case WAIT_SERVO: {
                    sweeper.setShovelDown();
                    sweeper.update();
                    if (System.currentTimeMillis() - waitStartMs >= shovelWaitMs) {
                        calibStartPose = rp.getPose2d();
                        state = CalibState.CALIB_RUN;
                    }
                    break;
                }

                case CALIB_RUN: {
                    // 设定标定段 profile 速度
                    MecanumDrive.PARAMS.maxWheelVel = calibSpeed;
                    MecanumDrive.PARAMS.minProfileAccel = -calibSpeed;
                    MecanumDrive.PARAMS.maxProfileAccel = calibSpeed;

                    // 构造足够长的 forward 轨迹（overshoot 余量），每帧检查铲尖到达
                    double overshoot = approachDistIn + 6.0;
                    double heading = calibStartPose.heading.toDouble();
                    double endX = calibStartPose.position.x + Math.cos(heading) * overshoot;
                    double endY = calibStartPose.position.y + Math.sin(heading) * overshoot;
                    Pose2d forwardEnd = new Pose2d(endX, endY, heading);

                    Action forward = drive.actionBuilder(calibStartPose, calibSpeed)
                            .strafeToLinearHeading(forwardEnd.position, forwardEnd.heading.toDouble())
                            .build();

                    TelemetryPacket pkt = new TelemetryPacket();
                    while (opModeIsActive()) {
                        drive.updatePoseEstimate();
                        Pose2d c = rp.getPose2d();

                        double tipX = c.position.x + Math.cos(c.heading.toDouble()) * shovelTipOffset;
                        double tipY = c.position.y + Math.sin(c.heading.toDouble()) * shovelTipOffset;
                        double distTip = Math.hypot(tipX - targetEatPoint.getX(), tipY - targetEatPoint.getY());
                        double speed = drive.getLastVelocity().linearVel.norm();

                        pkt.put("Calib DistTip(in)", Math.round(distTip * 100) / 100.0);
                        pkt.put("Calib Speed(in/s)", Math.round(speed * 100) / 100.0);
                        pkt.put("Calib TipX", Math.round(tipX * 100) / 100.0);
                        pkt.put("Calib TipY", Math.round(tipY * 100) / 100.0);

                        if (distTip <= tipToleranceIn) {
                            recordedSpeed = speed;
                            break;
                        }
                        if (!forward.run(pkt)) {
                            recordedSpeed = -1;
                            break;
                        }

                        telemetry.addData("DistTipToTarget(in)", Math.round(distTip * 100) / 100.0);
                        telemetry.addData("Speed(in/s)", Math.round(speed * 100) / 100.0);
                        telemetry.update();
                    }
                    state = CalibState.DONE;
                    break;
                }

                case DONE: {
                    // 恢复默认 profile
                    MecanumDrive.PARAMS.maxWheelVel = 80;
                    MecanumDrive.PARAMS.minProfileAccel = -80;
                    MecanumDrive.PARAMS.maxProfileAccel = 80;
                    drive.updatePoseEstimate();

                    telemetry.addLine("===== CALIBRATION RESULT =====");
                    telemetry.addData("Team", teamColor);
                    telemetry.addData("EatPoint", EAT_POINT_INDEX);
                    if (recordedSpeed >= 0) {
                        telemetry.addData("ReachSpeed(in/s)", Math.round(recordedSpeed * 100) / 100.0);
                        telemetry.addData("ReachSpeed(cm/s)", Math.round(recordedSpeed * 2.54 * 100) / 100.0);
                        telemetry.addLine("⚠️ 仅作为参考值！当前所有底盘末速度保持 0，" +
                                "未自动应用此结果到任何 OpMode");
                    } else {
                        telemetry.addLine("⚠️ 铲尖未到达取球点！");
                        telemetry.addLine("提高 calibSpeed 或检查 heading 对准");
                    }
                    telemetry.update();

                    sleep(3000);
                    return;
                }
            }
        }
    }

    // ==================== 辅助方法 ====================

    private static Vector2D pickEatPoint(TeamColor team, int index) {
        boolean red = (team == TeamColor.RED);
        if (index == 1) return red ? HypParams.EatPoint1 : HypParams.EatPoint1Blue;
        return red ? HypParams.EatPoint2 : HypParams.EatPoint2Blue;
    }

    /**
     * 计算 approach 起点（底盘中心位姿）：
     * 铲尖位于距离取球点 {@code dist} 处、车头朝向取球点方向。
     */
    private static Pose2d computeApproachStart(TeamColor team, Vector2D eatPoint,
                                                double dist, double shovelTipOffset) {
        double x = eatPoint.getX(), y = eatPoint.getY();

        // 边框判定：取球点在场地边框（|x|/|y| = fieldHalfSizeIn = 72.0）上，
        // 用 fieldHalfSizeIn - 1.0 做 1 in 容错（防止坐标浮点误差漏判）
        double borderThreshold = HypParams.fieldHalfSizeIn - 1.0;

        // 边框法向（单位向量，从场内指向边框）
        double nx, ny;
        if (Math.abs(y) >= borderThreshold) {        // 上下边框
            nx = 0; ny = Math.signum(y);
        } else if (Math.abs(x) >= borderThreshold) { // 左右边框
            nx = Math.signum(x); ny = 0;
        } else {
            nx = -1; ny = 0;
        }

        // 铲尖起点 = 取球点沿 -法向方向向场内 dist
        double tipStartX = x - nx * dist;
        double tipStartY = y - ny * dist;

        // heading = 法向方向（铲尖从场内 dist 处朝边框内的取球点）
        double heading = Math.atan2(ny, nx);

        // 底盘中心 = 铲尖起点 - heading 方向 × shovelTipOffset
        double cx = tipStartX - nx * shovelTipOffset;
        double cy = tipStartY - ny * shovelTipOffset;

        return new Pose2d(cx, cy, heading);
    }

    private void runActionBlocking(Action action) {
        TelemetryPacket pkt = new TelemetryPacket();
        while (opModeIsActive() && action.run(pkt)) {
            drive.updatePoseEstimate();
        }
    }

    private void reportRealtime(Pose2d current, Vector2D target) {
        double tipX = current.position.x + Math.cos(current.heading.toDouble()) * shovelTipOffset;
        double tipY = current.position.y + Math.sin(current.heading.toDouble()) * shovelTipOffset;
        double distTip = Math.hypot(tipX - target.getX(), tipY - target.getY());
        double speed = drive.getLastVelocity().linearVel.norm();

        TelemetryPacket pkt = new TelemetryPacket();
        pkt.put("Calib CurrentX", Math.round(current.position.x * 10) / 10.0);
        pkt.put("Calib CurrentY", Math.round(current.position.y * 10) / 10.0);
        pkt.put("Calib TipX", Math.round(tipX * 10) / 10.0);
        pkt.put("Calib TipY", Math.round(tipY * 10) / 10.0);
        pkt.put("Calib DistTip(in)", Math.round(distTip * 10) / 10.0);
        pkt.put("Calib Speed(in/s)", Math.round(speed * 10) / 10.0);
    }
}
