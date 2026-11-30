package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 测试：8 字轨迹 + 视觉融合定位。
 *
 * <p>与 {@link AutoTestFigureEight} 同一路径；视觉校准不打断轨迹，
 * 用于对比左右环对称性在「纯里程计」与「视觉校准」下的差异。
 */
@Config
@Autonomous(name = "TestVision: FigureEight", group = "AutoTest")
public class AutoTestVisionFigureEight extends AutoTestBase {

    /** true = 蓝方半场（起始位姿与路径按 x 轴镜像） */
    public static boolean BLUE = false;

    @Override
    protected String testName() {
        return "8 字 FigureEight（视觉融合）";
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
        return AutoTestPaths.figureEight(drive, start, blue);
    }
}
