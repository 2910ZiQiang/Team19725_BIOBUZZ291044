package org.firstinspires.ftc.teamcode.Auto.AutoAllPath;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 由 {@code Auto/AutoAllPath/path.pp.json} 与 {@code path2.pp.json} 导出的路径数据。
 *
 * <p>两个 JSON 均为 <b>Pedro Pathing</b> 坐标系（原点场地左下、144×144 in），本类按
 * {@code Auto/PedroPaths.md} 的约定在<b>构造期就转换为 Road Runner 场坐标系</b>：
 * <pre>
 *   x_rr      = 72 - y_pedro
 *   y_rr      = x_pedro - 72
 *   heading_rr = heading_pedro + 90°
 * </pre>
 *
 * <p><b>关于 {@code heading.reverse}</b>：按 {@code PedroPaths.md} 的约定，JSON 中的
 * {@code reverse} 只是「沿路径反向行驶」的元数据，headings 数值本身已经是绝对航向，
 * 因此本类<b>直接采用转换后的航向、忽略 reverse</b>，全程用 {@code strafeToLinearHeading}
 * 正向拼接（与项目既有路径构建方式一致）。
 *
 * <p>每条路径从<b>当前位姿</b>（{@link RobotPosition#getPose2d()}）出发构建，可安全拼接。
 */
public final class PathJsonData {

    // =====================================================================
    // 关键位姿（已从 Pedro 坐标转换为 RoadRunner 场坐标，单位英寸 / 弧度）
    // 注释中的 (x,y,headingDeg) 为 Pedro 原始值，便于与 JSON 对照。
    // =====================================================================

    /** path.pp.json startPoint：(59, 8.81968504, 90°) */
    public static final Pose2d START_POSE =
            new Pose2d(72 - 8.81968504, 59 - 72, Math.toRadians(90 + 90));

    /** 第二发射点 = path.pp.json line[1] 终点：(45, 120, -90°) */
    public static final Pose2d SECOND_SHOOT_POSE =
            new Pose2d(72 - 120, 45 - 72, Math.toRadians(-90 + 90));

    /** path.pp.json 终点 = line[4] 终点：(8.54330709, 96, 0°) */
    public static final Pose2d PATH_END_POSE =
            new Pose2d(72 - 96, 8.54330709 - 72, Math.toRadians(0 + 90));

    /** 第一发射点 = path2.pp.json line[0] 终点：(56, 18, 90°) */
    public static final Pose2d FIRST_SHOOT_POSE =
            new Pose2d(72 - 18, 56 - 72, Math.toRadians(90 + 90));

    private PathJsonData() {
    }

    /** 从当前位姿创建 builder（末速 0）。 */
    private static TrajectoryActionBuilder builder() {
        Pose2d start = RobotPosition.getInstance().getPose2d();
        return RobotPosition.getInstance().getDrive()
                .actionBuilder(start, MecanumDrive.PARAMS.maxWheelVel);
    }

    // =====================================================================
    // path.pp.json 各段
    // =====================================================================

    /**
     * path.pp.json line[0] + line[1]：起点 → 第二发射点 (45, 120)。
     *
     * <pre>
     *   line[0] Shoot1ToEat1: through(48,32) → end(13.111,48)   heading 90°→180°
     *   line[1] Pen Stroke:   end(45,120)                       heading 180°→-90°
     * </pre>
     */
    public static Action buildPathToSecondShoot() {
        return builder()
                // through (48, 32)，航向取 90°→180° 中点的转换值 ≈ -135°
                .strafeToLinearHeading(new Vector2d(72 - 32, 48 - 72), Math.toRadians(-135))
                // line[0] 终点 (13.111, 48)，航向 180°→270°（即 -90°）
                .strafeToLinearHeading(new Vector2d(72 - 48, 13.11102362 - 72), Math.toRadians(-90))
                // line[1] 终点 (45, 120) = 第二发射点，航向 -90°→0°
                .strafeToLinearHeading(SECOND_SHOOT_POSE.position, SECOND_SHOOT_POSE.heading.toDouble())
                .build();
    }

    /**
     * path.pp.json line[2] + line[3] + line[4]：第二发射点 → 路径终点。
     *
     * <pre>
     *   line[2]: (45,120) → (48,130.89)   constant 90°（reverse，忽略）
     *   line[3]: (48,130.89) → (48,120)   linear 90°→-90°
     *   line[4]: (48,120) → (8.54,96)     constant 0°（reverse，忽略），控制点 (36,98)
     * </pre>
     */
    public static Action buildPathContinue() {
        return builder()
                // line[2] 终点 (48, 130.89)，航向 90°→180°
                .strafeToLinearHeading(new Vector2d(72 - 130.88897638, 48 - 72), Math.toRadians(180))
                // line[3] 终点 (48, 120)，航向 180°→0°
                .strafeToLinearHeading(new Vector2d(72 - 120, 48 - 72), Math.toRadians(0))
                // line[4] 控制点 (36, 98) 作折线必经点，航向过渡 ≈ 45°
                .strafeToLinearHeading(new Vector2d(72 - 98, 36 - 72), Math.toRadians(45))
                // line[4] 终点 (8.54, 96)，航向 0°→90°
                .strafeToLinearHeading(PATH_END_POSE.position, PATH_END_POSE.heading.toDouble())
                .build();
    }

    // =====================================================================
    // path2.pp.json（第二发射点 ↔ 第一发射点，往返）
    // =====================================================================

    /**
     * path2.pp.json line[0]：第二发射点 (45,120) → 第一发射点 (56,18)。
     *
     * <pre>
     *   control (66,109) → end (56,18)   constant 90°→180°
     * </pre>
     */
    public static Action buildPath2ToFirstShoot() {
        return builder()
                // 控制点 (66, 109) 作折线必经点，航向保持 180°
                .strafeToLinearHeading(new Vector2d(72 - 109, 66 - 72), Math.toRadians(180))
                // 终点 (56, 18) = 第一发射点，航向 180°
                .strafeToLinearHeading(FIRST_SHOOT_POSE.position, FIRST_SHOOT_POSE.heading.toDouble())
                .build();
    }

    /**
     * path2.pp.json 原路返回：第一发射点 (56,18) → 第二发射点 (45,120)。
     */
    public static Action buildPath2BackToSecondShoot() {
        return builder()
                // 控制点 (66, 109) 作折线必经点，航向过渡 ≈ 90°
                .strafeToLinearHeading(new Vector2d(72 - 109, 66 - 72), Math.toRadians(90))
                // 回到第二发射点，航向 0°
                .strafeToLinearHeading(SECOND_SHOOT_POSE.position, SECOND_SHOOT_POSE.heading.toDouble())
                .build();
    }
}
