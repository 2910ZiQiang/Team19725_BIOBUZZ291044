package org.firstinspires.ftc.teamcode.Auto.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.PathJsonData;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoAimAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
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
 * 红队自动阶段 —— 规定路线（AutoRoutine）。
 *
 * <p><b>路线取自 {@code Auto/AutoAllPath/path.pp.json} 与 {@code path2.pp.json}</b>：
 * <pre>
 *   开局原地瞄准发射 × START_SHOTS
 *     → path.pp.json path[0]+[1] 到第二发射点 (45, 120)
 *       ├─ 检测到 HIVE 抬升侧 → 原地瞄准发射 → path.pp.json path[2-4]
 *       └─ 未检测到抬升侧 → path2.pp.json 去第一发射点 (56, 18) → 原地瞄准发射
 *                            → path2.pp.json 原路返回 (45, 120) → path.pp.json path[2-4]
 *     → 停靠
 * </pre>
 *
 * <p>路径数据集中在 {@link PathJsonData}；盟友禁区守卫、时间阈值停靠逻辑沿用旧版。
 */
@Config
@Autonomous(name = "AutoRedRoutine", group = "AutoRoutine")
public class AutoRedRoutine extends LinearOpMode {

    /** 规定路线状态机 */
    private enum RoutineState {
        /** 起点原地瞄准发射 */
        START_SHOOT,
        /** path.pp.json path[0]+[1] → 第二发射点 (45, 120) */
        PATH_TO_SHOOT_2,
        /** 到达第二发射点后原地瞄准发射 */
        AIM_SHOOT_2,
        /** path2.pp.json → 第一发射点 (56, 18) */
        PATH_TO_SHOOT_1,
        /** 到达第一发射点后原地瞄准发射 */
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

    /** 开局发射的发数（等于预载球数），Dashboard 可实时调整 */
    public static int START_SHOTS = 4;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /** 队伍颜色（红方） */
    private final TeamColor teamColor = TeamColor.RED;
    /** path.pp.json 起点（替代 HypParams.startPoseRed） */
    private final Pose2d startPose = PathJsonData.START_POSE;
    /** 红队固定停靠位姿 */
    private final Pose2d stopPose = HypParams.StopPoseRed;

    private RoutineState currentState = RoutineState.START_SHOOT;
    private int shotsFired = 0;
    private boolean parkScheduled = false;
    /** 是否正在执行禁区脱困（脱困期间不投递常规动作） */
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, true);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "path.pp.json: shoot → path[0-1] → (45,120) 分支 → path[2-4] → park");
        telemetry.addData("Start Pose", "(" + startPose.position.x + "," + startPose.position.y
                + ") heading=" + Math.toDegrees(startPose.heading.toDouble()) + "°");
        telemetry.update();

        // ===== waitForStart 之前：gamepad1.X 切换「开局是否先发射」（默认 true）=====
        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Start Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.update();
        }
        waitForStart();

        final boolean startShoot = AutoStartOptions.startShoot();

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && currentState != RoutineState.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                startParking();
            }

            // ===== 盟友活动区守卫 =====
            Pose2d guardPose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor, guardPose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                turretBig.stop();
                turretSmall.stop();
                sweeper.setStop();
                sweeper.update();
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive,
                        AutoParams.nearestSafePose(teamColor, guardPose, matchMs),
                        RoutineRoutes.outerLaneVia(teamColor, guardPose,
                                AutoParams.nearestSafePose(teamColor, guardPose, matchMs))));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }

            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (currentState) {
                    case START_SHOOT:
                        if (startShoot && shotsFired < START_SHOTS) {
                            actionRunner.add(AutoAimAction.opening(drive, turretBig, turretSmall, sweeper));
                            shotsFired = START_SHOTS;
                        }
                        currentState = RoutineState.PATH_TO_SHOOT_2;
                        break;

                    case PATH_TO_SHOOT_2:
                        actionRunner.add(PathJsonData.buildPathToSecondShoot());
                        currentState = RoutineState.AIM_SHOOT_2;
                        break;

                    case AIM_SHOOT_2: {
                        // 判断 HIVE 是否处于抬升侧（AUDIENCE_UP / AUDIENCE_DOWN 任一）
                        MT1Localizer.HiveState hs = RobotPosition.getInstance().getHiveState();
                        boolean liftedSide = hs == MT1Localizer.HiveState.AUDIENCE_UP
                                || hs == MT1Localizer.HiveState.AUDIENCE_DOWN;
                        if (liftedSide) {
                            // 抬升侧：原地瞄准发射后继续走 path.pp.json 后半段
                            actionRunner.add(new AutoAimAction(drive, turretBig, turretSmall, sweeper));
                            currentState = RoutineState.PATH_CONTINUE;
                        } else {
                            // 非抬升侧：绕去 path2.pp.json 的第一发射点
                            currentState = RoutineState.PATH_TO_SHOOT_1;
                        }
                        break;
                    }

                    case PATH_TO_SHOOT_1:
                        actionRunner.add(PathJsonData.buildPath2ToFirstShoot());
                        currentState = RoutineState.AIM_SHOOT_1;
                        break;

                    case AIM_SHOOT_1:
                        // 到达第一发射点后原地瞄准发射一次
                        actionRunner.add(new AutoAimAction(drive, turretBig, turretSmall, sweeper));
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

            if (parkScheduled) {
                turretBig.updateStow();
                turretSmall.updateStow();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", currentState);
            telemetry.addData("Start Shoot", startShoot);
            telemetry.addData("Shots fired", shotsFired + "/" + START_SHOTS);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("HiveState", RobotPosition.getInstance().getHiveState());
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            turretBig.setTelemetry();
            turretSmall.setTelemetry();
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        sweeper.setStop();
        sweeper.update();
        turretBig.stop();
        turretSmall.stop();
        chassis.stop();
        chassis.update(0, 0, 0);
    }

    /** 清空动作队列并前往固定停靠位姿（只执行一次）。 */
    private void startParking() {
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        actionRunner.add(new GoToStopPose(teamColor, drive, stopPose,
                RoutineRoutes.outerLaneVia(teamColor,
                        RobotPosition.getInstance().getPose2d(), stopPose)));
        parkScheduled = true;
        currentState = RoutineState.PARKING;
    }
}
