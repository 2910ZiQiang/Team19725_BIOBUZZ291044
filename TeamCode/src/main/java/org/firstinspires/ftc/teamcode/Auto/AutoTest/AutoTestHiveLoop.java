package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 测试：绕 HIVE 下方封闭环形（纯规划路径，Pinpoint 里程计）。
 *
 * <p>圆角矩形闭环、航向不变，考察麦轮横移/斜移、连续过弯与闭环回位精度。
 */
@Config
@Autonomous(name = "Test: HiveLoop", group = "AutoTest")
public class AutoTestHiveLoop extends AutoTestBase {

    /** true = 蓝方半场（起始位姿与路径按 x 轴镜像） */
    public static boolean BLUE = false;

    @Override
    protected String testName() {
        return "绕 HIVE 环形 HiveLoop";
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
        return AutoTestPaths.hiveLoop(drive, start, blue);
    }
}
