package org.firstinspires.ftc.teamcode.Auto.AutoPathTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 横移族测试：18 × 14 in 矩形，4 个 {@code strafeTo*} 方法各一段。
 */
@Config
@Autonomous(name = "PathTest: Strafe", group = "PathTest")
public class PathTestStrafe extends PathTestBase {

    @Override
    protected String testName() {
        return "横移族 strafeTo";
    }

    @Override
    protected Action buildRoute(MecanumDrive drive, Pose2d start) {
        return PathTestPaths.strafe(drive, start);
    }
}
