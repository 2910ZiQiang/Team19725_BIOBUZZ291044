package org.firstinspires.ftc.teamcode.Auto.AutoRoutine;

import org.firstinspires.ftc.teamcode.utility.ApproachPreloadAction;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ChassisAimShootAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.EatAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToNearestShootAreaViaHiveAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.HiveRouteAction;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.ChassisGeometry;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 蓝队自动阶段 —— <b>MirrorY 规定路线 + HIVE 抬升侧对齐</b>。
 *
 * <p>与 {@link AutoBlueRoutineMirrorY} 路线完全一致，唯一新增逻辑：
 * 在每次到达发射点（{@code TO_SHOOT_2} 结束后、进入 {@code AIM} 前），
 * 检查 {@link RobotPosition#isGoalDown()} 对应的 HIVE 抬升侧，
 * 若与 areaCycleMode / secondCycleFirstArea 决定的计划发射区<b>不同侧</b>，
 * 则经 Hive 底部前往<b>抬升侧对应的正确发射区</b>再发射。
 *
 * <pre>
 *   经 Hive 前往第一发射区 → 原地瞄准发射 × {@link #START_SHOTS}
 *     → 吃球 1 → 前往计划发射区 —— 若 HIVE 侧不同则经 Hive 换区 → 发射
 *     → 吃球 2 → 前往计划发射区 —— 若 HIVE 侧不同则经 Hive 换区 → 发射
 *     → 前往固定停靠位姿
 * </pre>
 */
@Config
@Autonomous(name = "AutoBlueRoutineMirrorYHiveAlign", group = "AutoRoutine")
public class AutoBlueRoutineMirrorYHiveAlign extends LinearOpMode {

    private enum RoutineState {
        TO_SHOOT_1,
        AIM_SHOOT_1,
        TO_EAT,
        EATING,
        AIM,
        TO_SHOOT_2,
        PARKING,
        STOP
    }

    public static int START_SHOTS = 4;
    public static boolean SECOND_CYCLE_FIRST_AREA = false;
    public static int AREA_CYCLE_MODE = 0;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turret;

    private final TeamColor teamColor = TeamColor.BLUE;
    private final Pose2d startPose = HypParams.startPoseBlueMirrorY;
    private final Pose2d stopPose = HypParams.StopPoseBlue;
    private final Pose2d fixedGoal = HypParams.BlueAudienceUp;

    private RoutineState currentState = RoutineState.TO_SHOOT_1;
    private int shotsFired = 0;
    private boolean parkScheduled = false;
    /** 是否正在执行禁区脱困（脱困期间不投递常规动作） */
    private boolean zoneEscapeActive = false;
    private int round = 1;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turret = new Turret(hardwareMap, telemetry);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Start Pose (MirrorY)", startPose);
        telemetry.addData("Route", "MirrorY + HiveAlign: eat1 -> shoot2(check HIVE) -> eat2 -> shoot2(check HIVE) -> park");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Start Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.addData("2nd Cycle First Area (gamepad1.Y)",
                    SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea());
            telemetry.addData("Area Cycle Mode (gamepad1.A)", AutoStartOptions.areaCycleModeName(areaCycleMode()));
            telemetry.update();
        }
        waitForStart();

        // 开局融合定位复位：MT1 视觉均值重设位姿（无有效观测则退回已知起点位姿），
        // 之后的开局自动发射才会在正确位姿上瞄准、计算仰角与射速。
        RobotPosition.getInstance().resetWithVisionAtStart(startPose, 12);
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

            // ===== 盟友活动区（我方禁止活动区）守卫：闯入即中断当前动作并脱困 =====
            Pose2d guardPose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor, guardPose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                turret.stop();
                sweeper.setStop();
                sweeper.update();
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, AutoParams.nearestSafePose(teamColor, guardPose, matchMs),
                        RoutineRoutes.outerLaneVia(teamColor, guardPose, AutoParams.nearestSafePose(teamColor, guardPose, matchMs))));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }
            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (currentState) {
                    case TO_SHOOT_1:
                        if (startShoot) {
                            // 按 HIVE 抬升侧对齐选开局发射区
                            boolean goalDownInit = RobotPosition.getInstance().isGoalDown();
                            int initAreaIndex = correctAreaIndex(teamColor, goalDownInit);
                            Pose2d initGoal = goalDownInit ? HypParams.BlueAudienceDown : HypParams.BlueAudienceUp;
                            actionRunner.add(new GoToNearestShootAreaViaHiveAction(
                                    teamColor, initGoal, initAreaIndex, sweeper));
                            currentState = RoutineState.AIM_SHOOT_1;
                        } else {
                            currentState = RoutineState.TO_EAT;
                        }
                        break;

                    case AIM_SHOOT_1:
                        sweeper.raiseShovelIfNotUp();
                        if (shotsFired < START_SHOTS) {
                            actionRunner.add(new ChassisAimShootAction(drive, turret, sweeper));
                            shotsFired = START_SHOTS;
                        } else {
                            round = 1;
                            currentState = RoutineState.TO_EAT;
                        }
                        break;

                    case TO_EAT:
                        actionRunner.add(new RoutineMoveAction(teamColor,
                                fixedEatPose(round == 1 ? HypParams.EatPoint1Blue : HypParams.EatPoint2Blue),
                                sweeper));
                        currentState = RoutineState.EATING;
                        break;

                    case EATING:
                        actionRunner.add(new EatAction(sweeper));
                        currentState = RoutineState.TO_SHOOT_2;
                        break;

                    case AIM:
                        sweeper.raiseShovelIfNotUp();
                        actionRunner.add(new ChassisAimShootAction(drive, turret, sweeper));
                        if (round == 1) {
                            round = 2;
                            currentState = RoutineState.TO_EAT;
                        } else {
                            currentState = RoutineState.PARKING;
                        }
                        break;

                    case TO_SHOOT_2: {
                        sweeper.raiseShovelIfNotUp();
                        boolean toFirst = false;
                        int mode = areaCycleMode();
                        if (mode != AutoStartOptions.AREA_CYCLE_MODE_OFF) {
                            boolean isEven = round % 2 == 0;
                            switch (mode) {
                                case AutoStartOptions.AREA_CYCLE_MODE_EVEN:  toFirst = isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_ODD:   toFirst = !isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_EVERY: toFirst = isEven; break;
                            }
                        } else if (round >= 2 && secondCycleFirstArea()) {
                            toFirst = true;
                        }

                        // === HIVE 抬升侧对齐检查 ===
                        int plannedAreaIndex = toFirst ? HiveRouteAction.FIRST : HiveRouteAction.SECOND;
                        boolean goalDown = RobotPosition.getInstance().isGoalDown();
                        int correctAreaIndex = correctAreaIndex(teamColor, goalDown);

                        Pose2d hiveAlignedGoal = goalDown ? HypParams.BlueAudienceDown : HypParams.BlueAudienceUp;
                        if (plannedAreaIndex == correctAreaIndex) {
                            ConvexPolygon plannedArea = toFirst ? HypParams.ShootFirstAreaBlue : HypParams.ShootSecondAreaBlue;
                            Pose2d shootPose = fixedShootPose(plannedArea);
                            actionRunner.add(new ApproachPreloadAction(new RoutineMoveAction(teamColor, shootPose, null), turret, shootPose));
                        } else {
                            actionRunner.add(new GoToNearestShootAreaViaHiveAction(
                                    teamColor, hiveAlignedGoal, correctAreaIndex, sweeper));
                        }
                        currentState = RoutineState.AIM;
                        break;
                    }

                    case PARKING:
                        sweeper.raiseShovelIfNotUp();
                        // 停靠阶段炮台回正：yaw 朝车头 (0 rad)、两炮最低收纳仰角、飞轮停、扳机关
                        turret.updateStow();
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

            // 停靠阶段炮台复位：停靠一旦调度，每帧都把炮台压回收纳姿态。
            // 只在 PARKING 状态里下发一帧是无效的——停靠行驶全程炮台会保持瞄准位姿，
            // 而最后一帧的回正又会立刻被收尾的 turret.stop() / 循环退出吞掉
            // （yaw 是位置闭环，功率一归零就停在原处，只有舵机俯仰会被保持）。
            if (parkScheduled) {
                turret.updateStow();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", currentState);
            telemetry.addData("Start Shoot", startShoot);
            telemetry.addData("Shots fired", shotsFired + "/" + START_SHOTS);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.addData("goalDown(HiveAlign)", RobotPosition.getInstance().isGoalDown());
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        sweeper.setStop();
        sweeper.update();
        turret.stop();
        chassis.stop();
        chassis.update(0, 0, 0);
    }

    private int correctAreaIndex(TeamColor team, boolean goalDown) {
        if (team == TeamColor.RED) {
            return goalDown ? HiveRouteAction.SECOND : HiveRouteAction.FIRST;
        } else {
            return goalDown ? HiveRouteAction.FIRST : HiveRouteAction.SECOND;
        }
    }

    private Pose2d fixedEatPose(Vector2D eatPoint) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        return ChassisGeometry.centerPoseFromShovelFrontTarget(
                eatPoint.getX(), eatPoint.getY(),
                current.position.x, current.position.y);
    }

    private Pose2d fixedShootPose(ConvexPolygon area) {
        Vector2D nearest = area.getVertex(0);
        double minDistSq = nearest.getX() * nearest.getX() + nearest.getY() * nearest.getY();
        for (int i = 1; i < area.getVertexCount(); i++) {
            Vector2D v = area.getVertex(i);
            double distSq = v.getX() * v.getX() + v.getY() * v.getY();
            if (distSq < minDistSq) {
                minDistSq = distSq;
                nearest = v;
            }
        }
        double heading = Math.atan2(
                fixedGoal.position.y - nearest.getY(),
                fixedGoal.position.x - nearest.getX());
        return new Pose2d(nearest.getX(), nearest.getY(), heading);
    }

    private boolean secondCycleFirstArea() {
        return SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea();
    }

    private int areaCycleMode() {
        int opt = AutoStartOptions.getAreaCycleMode();
        return opt != AutoStartOptions.AREA_CYCLE_MODE_OFF ? opt : AREA_CYCLE_MODE;
    }

    private void startParking() {
        turret.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        actionRunner.add(new GoToStopPose(teamColor, drive, stopPose, RoutineRoutes.outerLaneVia(teamColor, RobotPosition.getInstance().getPose2d(), stopPose)));
        parkScheduled = true;
        currentState = RoutineState.PARKING;
    }
}
