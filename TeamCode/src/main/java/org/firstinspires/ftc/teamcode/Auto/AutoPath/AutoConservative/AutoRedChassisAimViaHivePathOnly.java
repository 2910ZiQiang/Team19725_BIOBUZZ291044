package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoConservative;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.ParkInZoneAction;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.GoToUnvisitedEatPointViaHiveAction;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.EatPointTracker;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 红队 PathOnly 自动程序 —— <b>第 4 组</b>（经 Hive 正下方 · 仅底盘移动）。
 *
 * <p>原始版本：{@code AutoRedChassisAimViaHive}。本版本剥离所有 Sweeper / Turret / Shooter 逻辑。
 * 原始「底盘辅助转向瞄准」的差异在 PathOnly 中被抹平（所有瞄准动作均跳过），
 * 本版本与第 2 组 PathOnly 版功能等价，但保留独立类以匹配原始命名体系。
 */
@Config
@Autonomous(name = "ConservativeAutoRedChassisAimViaHive PathOnly", group = "AutoPath/AutoConservative")
public class AutoRedChassisAimViaHivePathOnly extends LinearOpMode {

    private enum AutoState {
        START_SHOOT, TO_EAT_POINT, EATING, TO_SHOOT_AREA, AIM_SHOOT, CYCLE_END, PARKING, STOP
    }

    public static boolean SECOND_CYCLE_FIRST_AREA = false;
    public static int AREA_CYCLE_MODE = 0;
    public static int CYCLES = 2;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    private final TeamColor teamColor = TeamColor.RED;
    private final Pose2d startPose = HypParams.startPoseRed;

    private Pose2d currentGoal() {
        return RobotPosition.getInstance().getGoalPose();
    }

    private AutoState currentState = AutoState.START_SHOOT;
    private int cyclesDone = 0;
    private boolean parkScheduled = false;
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose);
        drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "via Hive");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("2nd Cycle First Area (gamepad1.Y)",
                    SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea());
            telemetry.addData("Area Cycle Mode (gamepad1.A)", AutoStartOptions.areaCycleModeName(areaCycleMode()));
            telemetry.update();
        }
        waitForStart();

        RobotPosition.getInstance().resetWithVisionAtStart(startPose, 12);
        RobotStateStore.clear();
        EatPointTracker.clear();

        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && currentState != AutoState.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                startParking(matchTime);
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor, pose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, AutoParams.nearestSafePose(teamColor, pose, matchMs)));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }

            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (currentState) {
                    case START_SHOOT:
                        currentState = AutoState.TO_EAT_POINT;
                        break;
                    case TO_EAT_POINT:
                        actionRunner.add(new GoToUnvisitedEatPointViaHiveAction(teamColor, null));
                        currentState = AutoState.EATING;
                        break;
                    case EATING:
                        currentState = AutoState.TO_SHOOT_AREA;
                        break;
                    case TO_SHOOT_AREA:
                        boolean toFirst = false;
                        int mode = areaCycleMode();
                        if (mode != AutoStartOptions.AREA_CYCLE_MODE_OFF) {
                            int currentCycle = cyclesDone + 1;
                            boolean isEven = currentCycle % 2 == 0;
                            switch (mode) {
                                case AutoStartOptions.AREA_CYCLE_MODE_EVEN:  toFirst = isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_ODD:   toFirst = !isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_EVERY: toFirst = isEven; break;
                            }
                        } else if (cyclesDone >= 1 && secondCycleFirstArea()) {
                            toFirst = true;
                        }
                        int targetArea = toFirst ? GoToShootAreaAction.FIRST : GoToShootAreaAction.SECOND;
                        actionRunner.add(new GoToShootAreaAction(teamColor, targetArea, currentGoal(), true, null, null));
                        currentState = AutoState.AIM_SHOOT;
                        break;
                    case AIM_SHOOT:
                        currentState = AutoState.CYCLE_END;
                        break;
                    case CYCLE_END:
                        cyclesDone++;
                        if (cyclesDone >= CYCLES) {
                            startParking(matchTime);
                        } else {
                            currentState = AutoState.TO_EAT_POINT;
                        }
                        break;
                    case PARKING:
                        currentState = AutoState.STOP;
                        break;
                    default:
                        break;
                }
            }

            actionRunner.update();

            telemetry.addData("State", currentState);
            telemetry.addData("Cycles done", cyclesDone + "/" + CYCLES);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("Active Zones", AutoParams.activeZoneNames(teamColor, matchMs));
            telemetry.addData("In Forbidden", conflict != null);
            telemetry.addData("In Forbidden Half", pose.position.y > 0);
            telemetry.addData("Escaping", zoneEscapeActive);
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());
        chassis.stop();
        chassis.update(0, 0, 0);
    }

    private boolean secondCycleFirstArea() {
        return SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea();
    }

    private int areaCycleMode() {
        int opt = AutoStartOptions.getAreaCycleMode();
        return opt != AutoStartOptions.AREA_CYCLE_MODE_OFF ? opt : AREA_CYCLE_MODE;
    }

    private void startParking(ElapsedTime matchTime) {
        actionRunner.clear();
        actionRunner.add(new ParkInZoneAction(drive, teamColor, matchTime,
                HypParams.AUTONOMOUS_DURATION_MS,
                HypParams.PARK_TIME_THRESHOLD_MS));
        parkScheduled = true;
        currentState = AutoState.PARKING;
    }
}
