package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.SplineMoveAction;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.ChassisGeometry;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

import java.util.ArrayList;
import java.util.List;

/**
 * 蓝队自动阶段 —— <b>样线路径 PathOnly（仅底盘路径规划，无 Turret/Sweeper）</b>。
 *
 * <p>与 {@link org.firstinspires.ftc.teamcode.Auto.AutoRoutine.AutoRedFullSpline} 流程相同，
 * 但所有行驶段改用 RoadRunner {@code splineTo} 生成平滑样线，且剥离了所有 accessory 代码
 * （Turret、Sweeper、发射、吃球），仅保留纯底盘运动和路径规划，方便在添加 accessory 前验证路线。
 *
 * <pre>
 *   起点原地瞄准发射 × {@link #START_SHOTS}（PathOnly：跳过）
 *     → 样线：起点 → (-24,36) → 取球点1（PathOnly：仅底盘移动）
 *     → 吃球（PathOnly：跳过）→ 样线：(-48,12) → 原地瞄准（PathOnly：跳过）
 *     → 样线：(-48,12) → (24,0) → 取球点2（PathOnly：仅底盘移动）
 *     → 吃球（PathOnly：跳过）→ 样线：(48,12) → 原地瞄准（PathOnly：跳过）
 *     → 前往固定停靠位姿
 * </pre>
 */
@Config
@Autonomous(name = "AutoBlueFullSpline PathOnly", group = "AutoPath/AutoRoutine")
public class AutoBlueFullSplinePathOnly extends LinearOpMode {

    /** 开局发射的发数（仅 PathOnly 展示用，不实际发射） */
    public static int START_SHOTS = 4;

    /** 蓝队起始位姿 */
    private final Pose2d startPose = HypParams.startPoseBlue;
    /** 蓝队固定停靠位姿 */
    private final Pose2d stopPose = HypParams.StopPoseBlue;
    /** 队伍颜色 */
    private final TeamColor teamColor = TeamColor.BLUE;

    // ===== 用户指定的途经点 / 发射点（Blue 中心对称版本） =====
    /** 第一次绕开 Hive 禁线的途经点 */
    public static double WAYPOINT_1_X = -24, WAYPOINT_1_Y = 36;
    /** 第一次样线的切线航向（朝上方取球点平滑转弯） */
    public static double WAYPOINT_1_HEADING = Math.PI / 2;

    /** 第一发射区域目标点（样线终点） */
    public static double SHOOT_1_X = -48, SHOOT_1_Y = 12;
    /** 第一发射区域到达航向（朝右侧 BlueAudienceUp 球门） */
    public static double SHOOT_1_HEADING = 0;

    /** 第二次经 Hive 底部的途经点 */
    public static double WAYPOINT_2_X = 24, WAYPOINT_2_Y = 0;
    /** 第二次样线的切线航向（朝右上方取球点平滑转弯） */
    public static double WAYPOINT_2_HEADING = 0;

    /** 第二发射区域目标点（样线终点） */
    public static double SHOOT_2_X = 48, SHOOT_2_Y = 12;
    /** 第二发射区域到达航向（朝左侧 BlueAudienceDown 球门） */
    public static double SHOOT_2_HEADING = Math.PI;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    /** 取球点 1 底盘中心目标（铲尖对准 HypParams.EatPoint1Blue） */
    private Pose2d eat1Target;
    /** 取球点 2 底盘中心目标（铲尖对准 HypParams.EatPoint2Blue） */
    private Pose2d eat2Target;

    private enum State { START_SHOOT, TO_EAT_1, EAT_1, TO_SHOOT_1, AIM_1,
                         TO_EAT_2, EAT_2, TO_SHOOT_2, AIM_2, PARKING, STOP }

    private State currentState = State.START_SHOOT;
    private int shotsFired;
    private boolean parkScheduled;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, true);
        drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "Full Spline PathOnly [PATH ONLY]");
        telemetry.update();

        // 预先计算两个取球点的底盘中心目标位姿
        Pose2d cur = RobotPosition.getInstance().getPose2d();
        eat1Target = ChassisGeometry.centerPoseFromShovelFrontTarget(
                HypParams.EatPoint1Blue.getX(), HypParams.EatPoint1Blue.getY(),
                cur.position.x, cur.position.y);
        eat2Target = ChassisGeometry.centerPoseFromShovelFrontTarget(
                HypParams.EatPoint2Blue.getX(), HypParams.EatPoint2Blue.getY(),
                cur.position.x, cur.position.y);

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Start Shoot (GP1.X)", AutoStartOptions.startShoot());
            telemetry.update();
        }
        waitForStart();

        final boolean startShoot = AutoStartOptions.startShoot();
        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && currentState != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;
            Pose2d pose = RobotPosition.getInstance().getPose2d();

            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, stopPose,
                        RoutineRoutes.outerLaneVia(teamColor, pose, stopPose)));
                parkScheduled = true;
                currentState = State.PARKING;
            }

            if (!actionRunner.isBusy()) {
                switch (currentState) {
                    case START_SHOOT:
                        // PathOnly：跳过发射，直接前往取球点1
                        if (startShoot && shotsFired < START_SHOTS) {
                            shotsFired = START_SHOTS;
                        }
                        currentState = State.TO_EAT_1;
                        break;

                    case TO_EAT_1:
                        actionRunner.add(new SplineMoveAction(eat1Target, null,
                                SplineMoveAction.path(
                                        SplineMoveAction.Segment.of(WAYPOINT_1_X, WAYPOINT_1_Y, WAYPOINT_1_HEADING),
                                        SplineMoveAction.Segment.of(eat1Target.position.x, eat1Target.position.y, eat1Target.heading.toDouble())
                                )));
                        currentState = State.EAT_1;
                        break;

                    case EAT_1:
                        // PathOnly：跳过吃球动作，直接前往发射点1
                        currentState = State.TO_SHOOT_1;
                        break;

                    case TO_SHOOT_1:
                        Pose2d shoot1Pose = new Pose2d(SHOOT_1_X, SHOOT_1_Y, SHOOT_1_HEADING);
                        actionRunner.add(new SplineMoveAction(shoot1Pose, null,
                                SplineMoveAction.path(
                                        SplineMoveAction.Segment.of(SHOOT_1_X, SHOOT_1_Y, SHOOT_1_HEADING)
                                )));
                        currentState = State.AIM_1;
                        break;

                    case AIM_1:
                        // PathOnly：跳过瞄准发射，直接前往取球点2
                        currentState = State.TO_EAT_2;
                        break;

                    case TO_EAT_2:
                        List<SplineMoveAction.Segment> segs = new ArrayList<>();
                        segs.add(SplineMoveAction.Segment.of(WAYPOINT_2_X, WAYPOINT_2_Y, WAYPOINT_2_HEADING));
                        segs.add(SplineMoveAction.Segment.of(eat2Target.position.x, eat2Target.position.y, eat2Target.heading.toDouble()));
                        actionRunner.add(new SplineMoveAction(eat2Target, null, segs));
                        currentState = State.EAT_2;
                        break;

                    case EAT_2:
                        // PathOnly：跳过吃球动作，直接前往发射点2
                        currentState = State.TO_SHOOT_2;
                        break;

                    case TO_SHOOT_2:
                        Pose2d shoot2Pose = new Pose2d(SHOOT_2_X, SHOOT_2_Y, SHOOT_2_HEADING);
                        actionRunner.add(new SplineMoveAction(shoot2Pose, null,
                                SplineMoveAction.path(
                                        SplineMoveAction.Segment.of(SHOOT_2_X, SHOOT_2_Y, SHOOT_2_HEADING)
                                )));
                        currentState = State.AIM_2;
                        break;

                    case AIM_2:
                        // PathOnly：跳过瞄准发射，直接前往停靠位姿
                        if (!parkScheduled) {
                            actionRunner.add(new GoToStopPose(teamColor, drive, stopPose,
                                    RoutineRoutes.outerLaneVia(teamColor, RobotPosition.getInstance().getPose2d(), stopPose)));
                            parkScheduled = true;
                        }
                        currentState = State.PARKING;
                        break;

                    case PARKING:
                    case STOP:
                    default:
                        break;
                }
            }

            actionRunner.update();

            telemetry.addData("State", currentState);
            telemetry.addData("Shots", shotsFired + "/" + START_SHOTS);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("x / y / heading(deg)",
                    "%.1f / %.1f / %.0f",
                    pose.position.x, pose.position.y,
                    Math.toDegrees(pose.heading.toDouble()));
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());
        chassis.stop();
        chassis.update(0, 0, 0);
    }
}
