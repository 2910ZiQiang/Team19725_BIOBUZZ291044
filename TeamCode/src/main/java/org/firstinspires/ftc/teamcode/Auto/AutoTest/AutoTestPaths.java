package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * AutoTest 路径库：全部按<b>红方场地坐标</b>（y ≤ 0）定义，蓝方按 x 轴镜像
 * （{@code (x, y, θ) → (x, -y, -θ)}）自动生成，与 `HypParams.startPoseRed/Blue` 的约定一致。
 *
 * <p><b>避障约束</b>（设计值，单位英寸）：
 * <ul>
 *   <li>HIVE 区域：x ∈ [-24, 24]，y ∈ [-25, -1]；</li>
 *   <li>本目录所有路径中心线 y ≤ -40（离 HIVE 下沿至少 15 in，扣掉机身半宽后仍有 ≥ 6.5 in 余量）；</li>
 *   <li>四条路径全部收在起始位姿附近：x ∈ [-66, 18]、y ∈ [-68, -40]，
 *       宽 84 in、高 28 in，完全落在 <b>3 × 4 块标准地垫（96 × 72 in）</b> 范围内，不需要整块比赛场地。</li>
 * </ul>
 *
 * <p><b>注意</b>：上述范围是路径中心线；实际可用面积还要加上机身外廓（约半长 9 in、半宽 8.5 in），
 * 3 × 4 块地垫已留出足够余量。
 *
 * <p>所有轨迹由 {@link MecanumDrive#actionBuilder(Pose2d)} 生成（首尾速度为 0、按
 * {@link MecanumDrive.Params#maxWheelVel} 限速），途经点之间不停车，用于考察：
 * <ul>
 *   <li><b>稳定性</b>：{@link #highSpeedRun} 的全速直线 + 原地掉头 + 回程；</li>
 *   <li><b>高速性</b>：长直线段可跑到轮速上限；</li>
 *   <li><b>连贯性</b>：{@link #slalom} / {@link #hiveLoop} / {@link #figureEight} 的连续曲线段。</li>
 * </ul>
 */
public final class AutoTestPaths {

    private AutoTestPaths() {
    }

    /**
     * 蛇形绕行：在起始位姿附近做 4 次反向 S 弯，最后原地转向。
     * 测试点：连续反向曲率下的横向跟踪与速度保持。
     */
    public static Action slalom(MecanumDrive drive, Pose2d start, boolean blue) {
        return drive.actionBuilder(start)
                .splineTo(v(-56, -40, blue), 0)
                .splineTo(v(-45, -66, blue), 0)
                .splineTo(v(-34, -40, blue), 0)
                .splineTo(v(-23, -66, blue), 0)
                .splineTo(v(-12, -40, blue), 0)
                .splineToLinearHeading(p(-12, -54, Math.PI / 2, blue), mirroredAngle(Math.PI / 2, blue))
                .build();
    }

    /**
     * 全速直线 + 原地 180° 掉头 + 全速回程。
     * 测试点：加速能力、最高速度、急停/掉头稳定性、往返一致性。
     */
    public static Action highSpeedRun(MecanumDrive drive, Pose2d start, boolean blue) {
        return drive.actionBuilder(start)
                .splineToLinearHeading(p(-66, -66, 0, blue), 0)
                .strafeToLinearHeading(v(18, -66, blue), 0)
                // 原地掉头：x 微移 0.1 in 保证段有实际位移（纯航向变化段在极端情况下可能有问题）
                .strafeToLinearHeading(v(18.1, -66, blue), mirroredAngle(Math.PI, blue))
                .strafeToLinearHeading(v(-66, -66, blue), mirroredAngle(Math.PI, blue))
                .build();
    }

    /**
     * 封闭环形（圆角矩形，航向保持不变）。
     * 测试点：麦轮横移/斜移能力、连续过弯的速度损失、闭环回位精度。
     */
    public static Action hiveLoop(MecanumDrive drive, Pose2d start, boolean blue) {
        return drive.actionBuilder(start)
                .splineTo(v(-62, -46, blue), Math.PI / 2)
                .splineTo(v(14, -46, blue), 0)
                .splineTo(v(18, -56, blue), -Math.PI / 2)
                .splineTo(v(14, -66, blue), Math.PI)
                .splineTo(v(-62, -66, blue), Math.PI)
                .splineTo(v(-66, -56, blue), Math.PI / 2)
                .splineTo(v(-62, -46, blue), 0)
                .build();
    }

    /**
     * 8 字：左环 + 交叉 + 右环，全程航向不变。
     * 测试点：小半径连续换向、左右对称性、交叉点的位置重复精度。
     */
    public static Action figureEight(MecanumDrive drive, Pose2d start, boolean blue) {
        return drive.actionBuilder(start)
                .splineTo(v(-34, -41, blue), 0)
                .splineTo(v(-20, -54, blue), -Math.PI / 2)
                .splineTo(v(-34, -67, blue), Math.PI)
                .splineTo(v(-48, -54, blue), Math.PI / 2)
                .splineTo(v(-34, -41, blue), 0)
                .splineTo(v(-20, -54, blue), -Math.PI / 2)
                .splineTo(v(-6, -67, blue), Math.PI)
                .splineTo(v(8, -54, blue), Math.PI / 2)
                .splineTo(v(-6, -41, blue), 0)
                .splineTo(v(-20, -54, blue), -Math.PI / 2)
                .build();
    }

    // ==================== 坐标镜像工具 ====================

    /** 位置点：蓝方按 x 轴镜像（y 取反）。 */
    private static Vector2d v(double x, double y, boolean blue) {
        return new Vector2d(x, blue ? -y : y);
    }

    /** 位姿：蓝方按 x 轴镜像（y 与航向同时取反）。 */
    private static Pose2d p(double x, double y, double headingRad, boolean blue) {
        return blue
                ? new Pose2d(x, -y, -headingRad)
                : new Pose2d(x, y, headingRad);
    }

    /** 纯航向镜像（用于 strafeToLinearHeading 的航向参数）。 */
    private static double mirroredAngle(double headingRad, boolean blue) {
        return blue ? -headingRad : headingRad;
    }
}
