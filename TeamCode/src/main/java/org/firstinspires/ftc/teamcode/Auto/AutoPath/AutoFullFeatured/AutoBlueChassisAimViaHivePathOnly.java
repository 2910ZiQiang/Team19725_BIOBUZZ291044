package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoFullFeatured;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ParkInZoneAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToUnvisitedEatPointViaHiveAction;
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
 * 蓝队自动阶段主程序 —— PathOnly ChassisAimViaHive 版（仅底盘移动 · 经 Hive 正下方）。
 *
 * <p>从 {@code AutoBlueChassisAimViaHive} 派生，剥离所有炮台 / 集球器 / 瞄准 / 发射代码，
 * 仅保留底盘路径规划与移动。
 *
 * <p><b>路径</b>：两段均经 Hive 正下方通过（与原 ChassisAimViaHive 版及 ViaHive 版一致）。
 *
 * <p>状态机：{@code START_SHOOT → TO_EAT_POINT → EATING → TO_SHOOT_AREA → AIM_SHOOT → CYCLE_END → … → PARKING → STOP}
 * （其中 START_SHOOT / EATING / AIM_SHOOT 为 no-op，直接流转）
 */
@Config
@Autonomous(name = "AutoBlueChassisAimViaHive PathOnly", group = "AutoPath/AutoFullFeatured")
public class AutoBlueChassisAimViaHivePathOnly extends LinearOpMode {

    private enum AutoState {
        START_SHOOT,
        TO_EAT_POINT,
        EATING,
        TO_SHOOT_AREA,
        AIM_SHOOT,
        CYCLE_END,
        PARKING,
        STOP
    }

    public static int START_SHOTS = 4;
    public static boolean SECOND_CYCLE_FIRST_AREA = false;
    public static int AREA_CYCLE_MODE = 0;
    public static int CYCLES = 2;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    private final TeamColor teamColor = TeamColor.BLUE;
    private final Pose2d startPose = HypParams.startPoseBlue;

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

        telemetry.addData("Status", "Initialized (PathOnly ChassisAimViaHive)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "via Hive");
        telemetry.addData("Mode", "PathOnly - chassis only");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("2nd Cycle First Area (gamepad1.Y)",
                    SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea());
            telemetry.addData("Area Cycle Mode (gamepad1.A)",
                    AutoStartOptions.areaCycleModeName(areaCycleMode()));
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
                        actionRunner.add(new GoToUnvisitedEatPointViaHiveAction(teamColor));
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
                                case AutoStartOptions.AREA_CYCLE_MODE_EVEN:
                                    toFirst = isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_ODD:
                                    toFirst = !isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_EVERY:
                                    toFirst = isEven; break;
                            }
                        } else if (cyclesDone >= 1 && secondCycleFirstArea()) {
                            toFirst = true;
                        }
                        int targetArea = toFirst ? GoToShootAreaAction.FIRST : GoToShootAreaAction.SECOND;
                        actionRunner.add(new GoToShootAreaAction(teamColor, targetArea, currentGoal(), true));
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

                    case STOP:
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
            telemetry.addData("In Forbidden Half", pose.position.y < 0);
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
