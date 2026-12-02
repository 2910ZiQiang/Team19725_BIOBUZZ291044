package org.firstinspires.ftc.teamcode.Auto.AutoPathTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 总测试：一次跑完五条路径，覆盖 Road Runner 1.0.1 全部 16 个路径方法与
 * {@code setTangent / setReversed / turn / turnTo}。
 *
 * <p>五条路径各自闭环回到起点，串联无位姿跳变。总里程约 409 in。
 */
@Config
@Autonomous(name = "PathTest: All", group = "PathTest")
public class PathTestAll extends PathTestBase {

    @Override
    protected String testName() {
        return "全部路径类型";
    }

    @Override
    protected Action buildRoute(MecanumDrive drive, Pose2d start) {
        return PathTestPaths.all(drive, start);
    }
}
