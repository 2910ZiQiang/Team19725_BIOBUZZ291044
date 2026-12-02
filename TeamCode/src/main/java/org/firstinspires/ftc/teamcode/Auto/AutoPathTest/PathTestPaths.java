package org.firstinspires.ftc.teamcode.Auto.AutoPathTest;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * PathTest 路径库：<b>只测路径</b>，不控制任何机构。
 *
 * <h2>起点任意</h2>
 * 每条路径先用 {@link #aligned} 把车头摆到<b>世界 +X 方向</b>（若已经朝 +X 则跳过，
 * 因为 Road Runner 的 {@code turn(0)} 会触发 {@code require(length > 0.0)} 异常）；
 * 之后所有几何都以 {@code start.position} 为原点、沿世界 X/Y 轴展开。
 * 因此机器人摆在哪里、初始朝哪都行（{@code START_X_IN / START_Y_IN /
 * START_HEADING_DEG} 随便填），不需要任何赛前标定，也不依赖 {@code HypParams}
 * 的比赛起始位姿。
 *
 * <h2>场地占用</h2>
 * 所有路径的局部坐标都收在 <b>x ∈ [-18, 24]、y ∈ [-16, 12]（42 × 28 in）</b> 内，
 * 加机身外廓（{@link #ROBOT_HALF_IN} = 9 in）后最大外接框约 <b>60 × 46 in</b>，
 * 落在 <b>72 × 72 in（四分之一场地）</b> 内，3 × 4 块地垫就能跑完。
 *
 * <h2>闭环</h2>
 * 五条路径全部回到 {@code (start.x, start.y, 0)}，因此可以任意串联、反复跑，
 * 也可以接在别的自动程序后面当"体检"用。
 *
 * <h2>路径类型覆盖</h2>
 * Road Runner 1.0.1 的 {@code TrajectoryActionBuilder} 一共 16 个位置/航向组合方法
 * 加 4 个切线/转向控制方法，本类<b>逐个覆盖</b>：
 * <table border="1">
 *   <tr><th>方法</th><th>覆盖位置</th></tr>
 *   <tr><td>{@code lineToX}</td><td>{@link #line} 第 1 段</td></tr>
 *   <tr><td>{@code lineToXConstantHeading}</td><td>{@link #line} 第 2 段</td></tr>
 *   <tr><td>{@code lineToXLinearHeading}</td><td>{@link #line} 第 3 段</td></tr>
 *   <tr><td>{@code lineToXSplineHeading}</td><td>{@link #line} 第 4 段</td></tr>
 *   <tr><td>{@code lineToY}</td><td>{@link #line} 第 5 段</td></tr>
 *   <tr><td>{@code lineToYConstantHeading}</td><td>{@link #line} 第 6 段</td></tr>
 *   <tr><td>{@code lineToYLinearHeading}</td><td>{@link #line} 第 7 段</td></tr>
 *   <tr><td>{@code lineToYSplineHeading}</td><td>{@link #line} 第 8 段</td></tr>
 *   <tr><td>{@code strafeTo}</td><td>{@link #strafe} 第 1 段</td></tr>
 *   <tr><td>{@code strafeToConstantHeading}</td><td>{@link #strafe} 第 2 段 / {@link #combo} 正方形</td></tr>
 *   <tr><td>{@code strafeToLinearHeading}</td><td>{@link #strafe} 第 3 段</td></tr>
 *   <tr><td>{@code strafeToSplineHeading}</td><td>{@link #strafe} 第 4 段</td></tr>
 *   <tr><td>{@code splineTo}</td><td>{@link #spline} 第 1 段</td></tr>
 *   <tr><td>{@code splineToConstantHeading}</td><td>{@link #spline} 第 2 段</td></tr>
 *   <tr><td>{@code splineToLinearHeading}</td><td>{@link #spline} 第 3 段</td></tr>
 *   <tr><td>{@code splineToSplineHeading}</td><td>{@link #spline} 第 4 段</td></tr>
 *   <tr><td>{@code setTangent} / {@code setReversed}</td><td>{@link #line} / {@link #turn} / {@link #combo}</td></tr>
 *   <tr><td>{@code turn} / {@code turnTo}</td><td>{@link #turn}</td></tr>
 * </table>
 *
 * <h2>坐标约定</h2>
 * 世界系：X 向对方场地、Y 向左，航向 0 = 指向 +X、逆时针为正。
 * 所有局部坐标都是相对起点位置的<b>世界轴对齐</b>偏移，不随起始航向旋转
 * （起始航向只影响开头的对齐转向）。
 */
public final class PathTestPaths {

    /** 路径局部包络（相对起点）的最小 X，英寸。spline 的菱形会向左探出 17.5 in。 */
    public static final double ENVELOPE_MIN_X = -18.0;
    /** 路径局部包络（相对起点）的最大 X，英寸。 */
    public static final double ENVELOPE_MAX_X = 24.0;
    /** 路径局部包络（相对起点）的最小 Y，英寸。 */
    public static final double ENVELOPE_MIN_Y = -16.0;
    /** 路径局部包络（相对起点）的最大 Y，英寸。{@code turn} 会走到 +12 in。 */
    public static final double ENVELOPE_MAX_Y = 12.0;

    /** 机身外接圆半径，英寸（与 {@code Drawing.drawRobot} 的 9 in 一致）。 */
    public static final double ROBOT_HALF_IN = 9.0;

    /** 四分之一场地边长，英寸（整场 144 in 的一半）。 */
    public static final double QUARTER_FIELD_IN = 72.0;

    /** 判定"航向已对齐"的阈值，弧度。 */
    private static final double ALIGN_EPS = Math.toRadians(0.5);

    /**
     * 轨迹构建器工厂：把 {@code MecanumDrive::actionBuilder} 抽象出来，
     * 使路径既能在机器人上跑，也能在纯 JVM 单测里用假工厂构建并检查。
     */
    public interface BuilderFactory {
        TrajectoryActionBuilder create(Pose2d beginPose);
    }

    private PathTestPaths() {
    }

    // ==================== 起点对齐 ====================

    /**
     * 建立以 {@code start} 为起点的 builder，并保证车头朝世界 +X。
     *
     * <p>若起始航向已经是 +X（差值 &lt; 0.5°），<b>不加</b> {@code turnTo(0)}——
     * Road Runner 的 {@code TimeTurn} 内部走 {@code constantProfile(abs(angle), ...)}，
     * 而 {@code constantProfile} 有 {@code require(length > 0.0)}，角度为 0 会直接抛异常。
     */
    private static TrajectoryActionBuilder aligned(BuilderFactory factory, Pose2d start) {
        TrajectoryActionBuilder builder = factory.create(start);
        double delta = Math.IEEEremainder(0.0 - start.heading.toDouble(), 2.0 * Math.PI);
        if (Math.abs(delta) > ALIGN_EPS) {
            builder = builder.turnTo(0.0);
        }
        return builder;
    }

    // ==================== 一、直线族 lineToX / lineToY（8 个方法全覆盖） ====================

    /** {@link #line} 的机器人版本。 */
    public static Action line(MecanumDrive drive, Pose2d start) {
        return line(drive::actionBuilder, start);
    }

    /**
     * 直线族：24 × 12 in 矩形，8 个 {@code lineTo*} 方法各跑一段，回到起点。
     *
     * <pre>
     * 局部系（起点为原点，X 向右、Y 向上；实际场地 Y 向上为负，此处按"向前/向后"标注）
     *
     * (0,0) ──lineToX(6)──▶ (6,0) ──lineToXConstantHeading(12)──▶ (12,0)
     *       ──lineToXLinearHeading(18, -90°)──▶ (18,0)
     *       ──lineToXSplineHeading(24, -180°)──▶ (24,0)
     *       ──lineToY(-3)──▶ (24,-3) ──lineToYConstantHeading(-6)──▶ (24,-6)
     *       ──lineToYLinearHeading(-9, -90°)──▶ (24,-9)
     *       ──lineToYSplineHeading(-12, 0°)──▶ (24,-12)
     *       ──lineToXConstantHeading(12)──▶ (12,-12) ──lineToXConstantHeading(0)──▶ (0,-12)
     *       ──lineToY(0)──▶ (0,0)
     * </pre>
     *
     * <p>考察点：
     * <ul>
     *   <li>{@code lineToX/Y} 是"切线模式"，航向跟随路径切线（本例航向保持不变，
     *       因为直线段切线恒定）；</li>
     *   <li>{@code *ConstantHeading} 全程锁死航向，用于观察纯平移时航向漂移；</li>
     *   <li>{@code *LinearHeading} 航向线性插值，与位移同步完成；</li>
     *   <li>{@code *SplineHeading} 航向三次样条插值，起步/收尾角加速度更平滑。</li>
     * </ul>
     */
    public static Action line(BuilderFactory factory, Pose2d start) {
        double px = start.position.x;
        double py = start.position.y;
        return aligned(factory, start)
                // —— 上边：+X 方向，四个 lineToX* ——
                .setTangent(0.0)
                .lineToX(px + 6)
                .lineToXConstantHeading(px + 12)
                .lineToXLinearHeading(px + 18, -Math.PI / 2)
                .lineToXSplineHeading(px + 24, -Math.PI)
                // —— 右边：-Y 方向，四个 lineToY* ——
                .setTangent(-Math.PI / 2)
                .lineToY(py - 3)
                .lineToYConstantHeading(py - 6)
                .lineToYLinearHeading(py - 9, -Math.PI / 2)
                .lineToYSplineHeading(py - 12, 0.0)
                // —— 下边：-X 方向，恒定航向 ——
                .setTangent(-Math.PI)
                .lineToXConstantHeading(px + 12)
                .lineToXConstantHeading(px + 0)
                // —— 左边：+Y 方向，切线模式 ——
                .setTangent(Math.PI / 2)
                .lineToY(py + 0)
                .build();
    }

    // ==================== 二、横移族 strafeTo（4 个方法全覆盖） ====================

    /** {@link #strafe} 的机器人版本。 */
    public static Action strafe(MecanumDrive drive, Pose2d start) {
        return strafe(drive::actionBuilder, start);
    }

    /**
     * 横移族：18 × 14 in 矩形，四个 {@code strafeTo*} 方法各一段，回到起点。
     *
     * <p>{@code strafeTo} 内部会先 {@code setTangent(位移方向)} 再走直线，
     * 所以它天然是"车头不动、整车平移"；三种 Heading 变体分别锁死 / 线性插值 /
     * 样条插值航向，用来考察麦轮在<b>边平移边转向</b>时的耦合。
     */
    public static Action strafe(BuilderFactory factory, Pose2d start) {
        return aligned(factory, start)
                .strafeTo(v(start, 18, 0))
                .strafeToConstantHeading(v(start, 18, -14))
                .strafeToLinearHeading(v(start, 0, -14), -Math.PI / 2)
                .strafeToSplineHeading(v(start, 0, 0), 0.0)
                .build();
    }

    // ==================== 三、样条族 splineTo（4 个方法全覆盖） ====================

    /** {@link #spline} 的机器人版本。 */
    public static Action spline(MecanumDrive drive, Pose2d start) {
        return spline(drive::actionBuilder, start);
    }

    /**
     * 样条族：以起点为顶点画一个菱形（横向 16 in、纵向 14 in），四个
     * {@code splineTo*} 方法各一段，回到起点。
     *
     * <p>途经 (16,-7) → (0,-14) → (-16,-7) → (0,0)。曲率连续、无尖角，
     * 用来考察五次样条 + 弧长重参数化在连续转弯下的横向跟踪与速度保持。
     */
    public static Action spline(BuilderFactory factory, Pose2d start) {
        return aligned(factory, start)
                .splineTo(v(start, 16, -7), -Math.PI / 2)
                .splineToConstantHeading(v(start, 0, -14), -Math.PI)
                .splineToLinearHeading(p(start, -16, -7, -Math.PI), -Math.PI)
                .splineToSplineHeading(p(start, 0, 0, 0), Math.PI / 2)
                .build();
    }

    // ==================== 四、切线 / 转向控制 setTangent / setReversed / turn / turnTo ====================

    /** {@link #turn} 的机器人版本。 */
    public static Action turn(MecanumDrive drive, Pose2d start) {
        return turn(drive::actionBuilder, start);
    }

    /**
     * 转向族：12 × 12 in 方框，中途原地转两次、<b>倒车</b>一段，最后回到起点位姿。
     *
     * <ol>
     *   <li>{@code setTangent(0)} + {@code lineToX} → (12, 0)，车头朝 +X 前进；</li>
     *   <li>{@code turn(+90°)} 原地左转，再 {@code lineToY} → (12, 12)
     *       ——顺带验证 {@code turn} 会把切线一起转过去，否则 {@code lineToY}
     *       会因切线正交而抛 "Path tangent orthogonal to the y-axis"；</li>
     *   <li>{@code turnTo(0°)} 原地转回车头朝 +X；</li>
     *   <li>{@code setReversed(true)} 后 {@code lineToX(0)}：<b>车头朝 +X 却向 -X 走</b>，
     *       这是 Road Runner 的"倒车"模式，考察反向行驶的跟踪精度；</li>
     *   <li>{@code setTangent(-90°)} + {@code lineToY(0)} → (0, 0)，回到起点。</li>
     * </ol>
     */
    public static Action turn(BuilderFactory factory, Pose2d start) {
        double px = start.position.x;
        double py = start.position.y;
        return aligned(factory, start)
                .setTangent(0.0)
                .lineToX(px + 12)
                .turn(Math.PI / 2)
                .lineToY(py + 12)
                .turnTo(0.0)
                .setReversed(true)
                .lineToX(px + 0)
                .setTangent(-Math.PI / 2)
                .lineToY(py + 0)
                .build();
    }

    // ==================== 五、经典组合：正方形 + 来回往返 ====================

    /** {@link #combo} 的机器人版本。 */
    public static Action combo(MecanumDrive drive, Pose2d start) {
        return combo(drive::actionBuilder, start);
    }

    /**
     * 经典组合：
     * <ul>
     *   <li><b>正方形移动</b>：16 × 16 in，四边全部用 {@code strafeToConstantHeading}
     *       锁死航向 0，<b>纯平移不转头</b>——考察麦轮四向平移精度与闭环回位；</li>
     *   <li><b>来回往返</b>：沿 +X 走 20 in 再退回起点，重复两趟，用
     *       {@code setTangent} 切换行进方向——考察往返一致性与减速/再加速衔接。</li>
     * </ul>
     * 全部回到起点位姿。
     */
    public static Action combo(BuilderFactory factory, Pose2d start) {
        double px = start.position.x;
        return aligned(factory, start)
                // —— 正方形：恒定航向，只平移 ——
                .strafeToConstantHeading(v(start, 16, 0))
                .strafeToConstantHeading(v(start, 16, -16))
                .strafeToConstantHeading(v(start, 0, -16))
                .strafeToConstantHeading(v(start, 0, 0))
                // —— 来回往返：+X 20 in，两趟 ——
                .setTangent(0.0)
                .lineToX(px + 20)
                .setTangent(Math.PI)
                .lineToX(px + 0)
                .setTangent(0.0)
                .lineToX(px + 20)
                .setTangent(Math.PI)
                .lineToX(px + 0)
                .build();
    }

    // ==================== 六、全类型串联 ====================

    /** {@link #all} 的机器人版本。 */
    public static Action all(MecanumDrive drive, Pose2d start) {
        return all(drive::actionBuilder, start);
    }

    /**
     * 把上面五条路径按顺序串成一次运行：由于每条都回到起点位姿，串联不会产生位姿跳变。
     * 这是"一条 OpMode 覆盖 Road Runner 全部路径类型 + 经典组合"的总测试。
     *
     * <p>总里程约 409 in，按自动限速（轮速 60 in/s）约 12 ~ 20 s。
     */
    public static Action all(BuilderFactory factory, Pose2d start) {
        return new SequentialAction(
                line(factory, start),
                strafe(factory, start),
                spline(factory, start),
                turn(factory, start),
                combo(factory, start));
    }

    // ==================== 场地包络自检 ====================

    /** 路径包络宽度（含机身外廓），英寸。 */
    public static double envelopeWidthIn() {
        return (ENVELOPE_MAX_X - ENVELOPE_MIN_X) + 2.0 * ROBOT_HALF_IN;
    }

    /** 路径包络高度（含机身外廓），英寸。 */
    public static double envelopeHeightIn() {
        return (ENVELOPE_MAX_Y - ENVELOPE_MIN_Y) + 2.0 * ROBOT_HALF_IN;
    }

    /**
     * 路径是否落在四分之一场地（{@link #QUARTER_FIELD_IN} × {@link #QUARTER_FIELD_IN}）内。
     *
     * <p>路径包络是<b>相对起点</b>的固定 24 × 24 in，加机身外廓后 42 × 42 in，
     * 与起点在世界系的绝对位置无关（只要别把起点摆在场地边缘外），因此该判定
     * 对任意起点都成立。
     */
    public static boolean fitsQuarterField() {
        return envelopeWidthIn() <= QUARTER_FIELD_IN
                && envelopeHeightIn() <= QUARTER_FIELD_IN;
    }

    // ==================== 起点相对坐标工具 ====================

    /** 局部点 → 世界向量（只平移、不旋转，保证 lineToX/lineToY 的轴锁定精确）。 */
    private static Vector2d v(Pose2d start, double lx, double ly) {
        return new Vector2d(start.position.x + lx, start.position.y + ly);
    }

    /** 局部点 + 绝对航向 → 世界位姿。 */
    private static Pose2d p(Pose2d start, double lx, double ly, double headingRad) {
        return new Pose2d(start.position.x + lx, start.position.y + ly, headingRad);
    }
}
