package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.PathJsonData;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 红队自动阶段 —— PathOnly（仅底盘路径规划，无 Turret/Sweeper）。
 *
 * <p>路径与分支逻辑与 {@code AutoRedRoutine} 完全一致，只是所有发射相关动作跳过：
 * <pre>
 *   （开局发射跳过）
 *     → path.pp.json path[0]+[1] 到第二发射点 (45, 120)
 *       ├─ 检测到 HIVE 抬升侧 → （发射跳过）→ path.pp.json path[2-4]
 *       └─ 未检测到抬升侧 → path2.pp.json 去第一发射点 (56, 18)
 *                            → （发射跳过）→ path2.pp.json 原路返回 → path[2-4]
 *     → 停靠
 * </pre>
 */
@Config
@Autonomous(name = "AutoRedRoutine PathOnly", group = "AutoPath/AutoRoutine")
public class AutoRedRoutinePathOnly extends LinearOpMode {

    /** PathOnly 规定路线状态机 */
    private enum RoutineState {
        /** 起点原地瞄准发射（PathOnly：跳过） */
        START_SHOOT,
        /** path.pp.json path[0]+[1] → 第二发射点 (45, 120) */
        PATH_TO_SHOOT_2,
        /** 到达第二发射点后原地瞄准发射（PathOnly：跳过，仅用于抬升侧分支） */
        AIM_SHOOT_2,
        /** path2.pp.json → 第一发射点 (56, 18) */
        PATH_TO_SHOOT_1,
        /** 到达第一发射点后原地瞄准发射（PathOnly：跳过） */
        AIM_SHOOT_1,
        /** path2.pp.json 原路返回第二发射点 (45, 120) */
        PATH_BACK,
        /** path.pp.json path[2-4] 继续走到终点 */
        PATH_CONTINUE,
        /** 前往固定停靠位姿 */
        PARKING,
        /** 结束 */
        STOP
    }

    /** 开局发射的发数（PathOnly 中 START_SHOOT 为 no-op，仅展示） */
    public static int START_SHOTS = 4;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    /** 队伍颜色（红方） */
    private final TeamColor teamColor = TeamColor.RED;
    /** path.pp.json 起点（替代 HypParams.startPoseRed） */
    private final Pose2d startPose = PathJsonData.START_POSE;
    /** 红队固定停靠位姿 */
    private final Pose2d stopPose = HypParams.StopPoseRed;

    private RoutineState currentState = RoutineState.START_SHOOT;
    private boolean parkScheduled = false;
    /** 是否正在执行禁区脱困 */
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, true);
        drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "path.pp.json [PATH ONLY]");
        telemetry.addData("Start Pose", "(" + startPose.position.x + "," + startPose.position.y
                + ") heading=" + Math.toDegrees(startPose.heading.toDouble()) + "°");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Start Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.update();
        }
        waitForStart();
        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && currentState != RoutineState.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                startParking();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor, pose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive,
                        AutoParams.nearestSafePose(teamColor, pose, matchMs),
                        RoutineRoutes.outerLaneVia(teamColor, pose,
                                AutoParams.nearestSafePose(teamColor, pose, matchMs))));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }

            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (currentState) {
                    case START_SHOOT:
                        // PathOnly：跳过发射，直接开始第一路径段
                        currentState = RoutineState.PATH_TO_SHOOT_2;
                        break;

                    case PATH_TO_SHOOT_2:
                        actionRunner.add(PathJsonData.buildPathToSecondShoot());
                        currentState = RoutineState.AIM_SHOOT_2;
                        break;

                    case AIM_SHOOT_2: {
                        // PathOnly：不发射，但仍需读 HIVE 抬升侧决定后续走哪条路径
                        MT1Localizer.HiveState hs = RobotPosition.getInstance().getHiveState();
                        boolean liftedSide = hs == MT1Localizer.HiveState.AUDIENCE_UP
                                || hs == MT1Localizer.HiveState.AUDIENCE_DOWN;
                        if (liftedSide) {
                            currentState = RoutineState.PATH_CONTINUE;
                        } else {
                            currentState = RoutineState.PATH_TO_SHOOT_1;
                        }
                        break;
                    }

                    case PATH_TO_SHOOT_1:
                        actionRunner.add(PathJsonData.buildPath2ToFirstShoot());
                        currentState = RoutineState.AIM_SHOOT_1;
                        break;

                    case AIM_SHOOT_1:
                        // PathOnly：跳过发射
                        currentState = RoutineState.PATH_BACK;
                        break;

                    case PATH_BACK:
                        actionRunner.add(PathJsonData.buildPath2BackToSecondShoot());
                        currentState = RoutineState.PATH_CONTINUE;
                        break;

                    case PATH_CONTINUE:
                        actionRunner.add(PathJsonData.buildPathContinue());
                        currentState = RoutineState.PARKING;
                        break;

                    case PARKING:
                        if (!parkScheduled) {
                            startParking();
                        } else {
                            currentState = RoutineState.STOP;
                        }
                        break;

                    case STOP:
                    default:
                        break;
                }
            }

            actionRunner.update();

            telemetry.addData("State", currentState);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("HiveState", RobotPosition.getInstance().getHiveState());
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        chassis.stop();
        chassis.update(0, 0, 0);
    }

    /** 清空动作队列并前往固定停靠位姿（只执行一次）。 */
    private void startParking() {
        actionRunner.clear();
        actionRunner.add(new GoToStopPose(teamColor, drive, stopPose,
                RoutineRoutes.outerLaneVia(teamColor,
                        RobotPosition.getInstance().getPose2d(), stopPose)));
        parkScheduled = true;
        currentState = RoutineState.PARKING;
    }
}
