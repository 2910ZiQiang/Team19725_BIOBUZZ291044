package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 测试：绕 HIVE 闭环 + 视觉融合定位。
 *
 * <p>与 {@link AutoTestHiveLoop} 同一路径；闭环回到起点时若扫到标签，
 * 可直接从遥测读出「里程计闭环误差」与「视觉校准后的真实误差」。
 */
@Config
@Autonomous(name = "TestVision: HiveLoop", group = "AutoTest")
public class AutoTestVisionHiveLoop extends AutoTestBase {

    /** true = 蓝方半场（起始位姿与路径按 x 轴镜像） */
    public static boolean BLUE = false;

    @Override
    protected String testName() {
        return "绕 HIVE 环形 HiveLoop（视觉融合）";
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
        return AutoTestPaths.hiveLoop(drive, start, blue);
    }
}
