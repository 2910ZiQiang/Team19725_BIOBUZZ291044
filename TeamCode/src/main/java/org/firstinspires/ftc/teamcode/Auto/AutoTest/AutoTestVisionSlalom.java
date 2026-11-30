package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 测试：蛇形绕行 + 视觉融合定位。
 *
 * <p>与 {@link AutoTestSlalom} 同一路径；定位来自 Pinpoint + Limelight + 自适应 EKF，
 * 运行中扫到 AprilTag 立即校准位姿（{@code ResetPoseTo}），但<b>不打断轨迹</b>。
 */
@Config
@Autonomous(name = "TestVision: Slalom", group = "AutoTest")
public class AutoTestVisionSlalom extends AutoTestBase {

    /** true = 蓝方半场（起始位姿与路径按 x 轴镜像） */
    public static boolean BLUE = false;

    @Override
    protected String testName() {
        return "蛇形绕行 Slalom（视觉融合）";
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
        return AutoTestPaths.slalom(drive, start, blue);
    }
}
