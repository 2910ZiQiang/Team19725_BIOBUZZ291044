package org.firstinspires.ftc.teamcode.Auto.AutoPathTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 样条族测试：菱形路径（横向 33.5 in、纵向 14 in），4 个 {@code splineTo*} 方法各一段。
 */
@Config
@Autonomous(name = "PathTest: Spline", group = "PathTest")
public class PathTestSpline extends PathTestBase {

    @Override
    protected String testName() {
        return "样条族 splineTo";
    }

    @Override
    protected Action buildRoute(MecanumDrive drive, Pose2d start) {
        return PathTestPaths.spline(drive, start);
    }
}
