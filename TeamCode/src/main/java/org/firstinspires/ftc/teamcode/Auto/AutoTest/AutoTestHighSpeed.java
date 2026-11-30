package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 测试：全速直线 + 原地掉头 + 回程（纯规划路径，Pinpoint 里程计）。
 *
 * <p>考察加速能力、轮速上限、急停与原地 180° 掉头稳定性、往返一致性。
 */
@Config
@Autonomous(name = "Test: HighSpeed", group = "AutoTest")
public class AutoTestHighSpeed extends AutoTestBase {

    /** true = 蓝方半场（起始位姿与路径按 x 轴镜像） */
    public static boolean BLUE = false;

    @Override
    protected String testName() {
        return "全速直线 HighSpeed";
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
        return AutoTestPaths.highSpeedRun(drive, start, blue);
    }
}
