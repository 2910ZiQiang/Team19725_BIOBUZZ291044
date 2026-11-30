package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 测试：蛇形绕行（纯规划路径，Pinpoint 里程计）。
 *
 * <p>在 HIVE 下方开阔带连续 4 次反向 S 弯，考察连续换向时的横向跟踪与速度保持。
 */
@Config
@Autonomous(name = "Test: Slalom", group = "AutoTest")
public class AutoTestSlalom extends AutoTestBase {

    /** true = 蓝方半场（起始位姿与路径按 x 轴镜像） */
    public static boolean BLUE = false;

    @Override
    protected String testName() {
        return "蛇形绕行 Slalom";
    }

    @Override
    protected boolean visionMode() {
        return false;
    }

    @Override
    protected boolean blueSide() {
        return BLUE;
    }

    @Override
    protected Action buildRoute(MecanumDrive drive, Pose2d start, boolean blue) {
        return AutoTestPaths.slalom(drive, start, blue);
    }
}
