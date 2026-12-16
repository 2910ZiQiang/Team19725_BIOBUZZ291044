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
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 蓝队 ParkOnly MirrorY PathOnly —— 原地待机到最后 3s 然后停靠。
 */
@Config
@Autonomous(name = "AutoBlueParkOnlyMirrorY PathOnly", group = "AutoPath/AutoRoutine")
public class AutoBlueParkOnlyMirrorYPathOnly extends LinearOpMode {

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    private final TeamColor teamColor = TeamColor.BLUE;
    private final Pose2d startPose = HypParams.startPoseBlueMirrorY;
    private final Pose2d stopPose = HypParams.StopPoseBlueMirrorY;

    private enum State { IDLE, PARKING, STOP }
    private State state = State.IDLE;
    private boolean parkScheduled = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, true);
        drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Start Pose (MirrorY)", startPose);
        telemetry.addData("Route", "idle -> park [PATH ONLY]");
        telemetry.update();

        waitForStart();

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && state != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, stopPose,
                        RoutineRoutes.outerLaneVia(teamColor,
                                RobotPosition.getInstance().getPose2d(), stopPose)));
                parkScheduled = true;
                state = State.PARKING;
            }

            if (!actionRunner.isBusy()) {
                if (state == State.PARKING) {
                    state = State.STOP;
                }
            }

            actionRunner.update();

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", state);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        chassis.stop();
        chassis.update(0, 0, 0);
    }
}
