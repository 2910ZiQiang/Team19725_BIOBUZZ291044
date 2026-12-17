package org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.HiveRoutePlanner;

import java.util.List;

/**
 * 停车Action：前往 StopPose 并停车。
 *
 * <p>带队伍颜色的构造器会用 {@link HiveRoutePlanner#waypoints} 规划绕开 Hive 的途经点，
 * 避免起点到停靠点的直线穿越 Hive 禁线；未给队伍颜色时退化为单段直线（仅测试场景使用）。
 */
public class GoToStopPose implements Action {
    private final Action trajectoryAction;

    /** 单段直线版本（无 Hive 绕行，仅用于无队伍颜色的测试场景）。 */
    public GoToStopPose(MecanumDrive drive, Pose2d stopPose) {
        Pose2d currentPose = RobotPosition.getInstance().getPose2d();
        this.trajectoryAction = drive.actionBuilder(currentPose)
                .strafeToLinearHeading(stopPose.position, stopPose.heading.toDouble())
                .build();
    }

    /** 带 Hive 绕行的版本：沿外侧车道绕开 Hive 矩形后前往 StopPose。 */
    public GoToStopPose(TeamColor teamColor, MecanumDrive drive, Pose2d stopPose) {
        Pose2d currentPose = RobotPosition.getInstance().getPose2d();
        TrajectoryActionBuilder builder = drive.actionBuilder(currentPose);
        for (Pose2d wp : HiveRoutePlanner.waypoints(teamColor, currentPose, stopPose, false)) {
            builder = builder.strafeToLinearHeading(wp.position, wp.heading.toDouble());
        }
        this.trajectoryAction = builder.build();
    }

    /**
     * 固定途径点版本：严格按调用方给定的途经点行驶，不做任何自动判定 / 重规划。
     * 供 AutoRoutine 使用（{@code AutoRoutine.RoutineRoutes} 生成的固定路线）。
     */
    public GoToStopPose(TeamColor teamColor, MecanumDrive drive, Pose2d stopPose,
                        List<Pose2d> viaWaypoints) {
        Pose2d currentPose = RobotPosition.getInstance().getPose2d();
        TrajectoryActionBuilder builder = drive.actionBuilder(currentPose);
        for (Pose2d wp : viaWaypoints) {
            builder = builder.strafeToLinearHeading(wp.position, wp.heading.toDouble());
        }
        builder = builder.strafeToLinearHeading(stopPose.position, stopPose.heading.toDouble());
        this.trajectoryAction = builder.build();
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        packet.put("GoToStopPose", "Parking...");
        return trajectoryAction.run(packet);
    }
}
