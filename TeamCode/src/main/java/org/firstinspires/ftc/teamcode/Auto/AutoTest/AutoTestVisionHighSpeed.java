package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 测试：全速直线 + 掉头 + 回程 + 视觉融合定位。
 *
 * <p>与 {@link AutoTestHighSpeed} 同一路径；扫到 AprilTag 立即校准位姿但不打断轨迹，
 * 可对照往返误差是否因视觉校准而减小。
 */
@Config
@Autonomous(name = "TestVision: HighSpeed", group = "AutoTest")
public class AutoTestVisionHighSpeed extends AutoTestBase {

    /** true = 蓝方半场（起始位姿与路径按 x 轴镜像） */
    public static boolean BLUE = false;

    @Override
    protected String testName() {
        return "全速直线 HighSpeed（视觉融合）";
    }

    @Override
    protected boolean visionMode() {
        return true;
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
