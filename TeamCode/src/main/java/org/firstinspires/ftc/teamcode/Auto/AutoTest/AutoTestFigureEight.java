package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 测试：8 字轨迹（纯规划路径，Pinpoint 里程计）。
 *
 * <p>左环 + 交叉 + 右环，航向不变，考察小半径连续换向、左右对称性与交叉点重复精度。
 */
@Config
@Autonomous(name = "Test: FigureEight", group = "AutoTest")
public class AutoTestFigureEight extends AutoTestBase {

    /** true = 蓝方半场（起始位姿与路径按 x 轴镜像） */
    public static boolean BLUE = false;

    @Override
    protected String testName() {
        return "8 字 FigureEight";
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
        return AutoTestPaths.figureEight(drive, start, blue);
    }
}
