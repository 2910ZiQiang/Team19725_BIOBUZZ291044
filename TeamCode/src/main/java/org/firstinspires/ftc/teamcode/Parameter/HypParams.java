package org.firstinspires.ftc.teamcode.Parameter;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

@Config
/**
 * 全局超参数配置类
 * 用于集中管理机器人控制系统中的所有超参数，超参应为无需拟合的常量，如工程参数等
 */
//todo：添加球门位置、hive初始状态、hive高度阈值等超参
public class HypParams {
    /**
     * 底盘最大速度（英寸/秒）
     */
    public static double maxV = 8.0;

    /**
     * 底盘最大角速
     */
    public static double maxOmega = Math.PI/4;

    /**
     * 红队初始姿态（单位：英寸，弧度）。
     * <p>实机测量（2026-12 标定）：底盘后端贴场地右边界（x=72），
     * 故底盘中心 x = 72 - {@link #chassisHalfLengthIn} ≈ 63.18 in；
     * y = -12（红方后场中位线），heading = π（朝左，面向 HIVE / 球门）。
     */
    public static Pose2d startPoseRed = new Pose2d(72 - 8.81968504, -12, Math.PI);

    /**
     * 蓝队初始姿态（单位：英寸，弧度）：红队起点的原点中心对称 (x,y)→(-x,-y)、heading→heading+π。
     * <p>推导：(-(72-L), 12, 0) ≈ (-63.18, 12, 0)，车头朝右（面向蓝方 HIVE / 球门）。
     */
    public static Pose2d startPoseBlue = new Pose2d(-(72 - 8.81968504), 12, 0);

    /**
     * 红队起始姿态的 y 轴镜像（x 取反、heading→π-heading）。
     * <p>场地左侧起点：(-(72-L), -12, 0) ≈ (-63.18, -12, 0)。
     * 适用于从红方前场左侧（靠近蓝色 Alliance）出发的自动。
     */
    public static Pose2d startPoseRedMirrorY = new Pose2d(-(72 - 8.81968504), -12, 0);

    /**
     * 蓝队起始姿态的 y 轴镜像（x 取反、heading→π-heading）。
     * <p>场地右侧起点：(72-L, 12, π) ≈ (63.18, 12, π)。
     * 适用于从蓝方前场右侧（靠近红色 Alliance）出发的自动。
     */
    public static Pose2d startPoseBlueMirrorY = new Pose2d(72 - 8.81968504, 12, Math.PI);

    /**
     * 红队自动停靠位姿（单位：英寸，弧度）。
     * <p>实机标定（2026-12）：Robot Centered，1/3 底盘入 Zone 1 计分。
     * <ul>
     *   <li>x = -(36 - {@link #chassisHalfLengthIn}) ≈ -27.18：底盘前沿在 Zone1Red 右边界 x=-36</li>
     *   <li>y = -(72 - {@link #chassisHalfWidthIn} - 1) ≈ -64.46：底盘底边距场地底 y=-72 留 1 in 余量</li>
     *   <li>heading = π：朝左，驶入红方停靠区</li>
     * </ul>
     */
    public static Pose2d StopPoseRed = new Pose2d(-(36 - 8.81968504), -(72 - 8.54330709 - 1), Math.PI);

    /**
     * 蓝队自动停靠位姿：{@link #StopPoseRed} 的原点中心对称 (x,y)→(-x,-y)、heading→heading+π。
     * 推导：(36-L, 72-W-1, 0) ≈ (27.18, 64.46, 0)，朝右驶入蓝方停靠区。
     */
    public static Pose2d StopPoseBlue = new Pose2d(36 - 8.81968504, 72 - 8.54330709 - 1, 0);

    /**
     * 红队 MirrorY 变体的自动停靠位姿（x 侧取反，与 {@link #startPoseRedMirrorY} 同侧）。
     *
     * <ul>
     *   <li>x = -(72 - 24 - 9) = <b>-39</b>：从 -x 墙内缩 24（HIVE 矩形半宽）+ 9（≈机器人半长），
     *       使整机完全落在 HIVE 矩形的 x 投影之外</li>
     *   <li>y = -(72 - {@link #chassisHalfLengthIn}) ≈ <b>-63.18</b>：贴红方底线，按较大的半长留量</li>
     *   <li>heading = π：与 {@link #StopPoseRed} 一致，朝左驶入停靠区</li>
     * </ul>
     */
    public static Pose2d StopPoseRedMirrorY =
            new Pose2d(-(72 - 24 - 9), -(72 - 8.81968504), Math.PI);

    /**
     * 蓝队 MirrorY 变体的自动停靠位姿：{@link #StopPoseRedMirrorY} 的原点中心对称
     * (x,y)→(-x,-y)、heading→heading+π，即 <b>(39, 63.18, 0)</b>。
     */
    public static Pose2d StopPoseBlueMirrorY =
            new Pose2d(72 - 24 - 9, 72 - 8.81968504, 0);
    /**
     * 红队首个自动发射区域（单位：英寸，凸多边形顶点）。
     * 顶点：(24,-12)、(48,-30)、(48,-3)、(72,-30)、(72,-3)。
     */
    public static ConvexPolygon ShootFirstAreaRed = new ConvexPolygon(
            new Vector2D(24, -12),
            new Vector2D(48, -30),
            new Vector2D(48, -3),
            new Vector2D(72, -30),
            new Vector2D(72, -3)
    );
    /**
     * 蓝队首个自动发射区域：红队首个发射区域的原点中心对称（x,y 均取反）。
     * 顶点：(-24,12)、(-48,30)、(-48,3)、(-72,30)、(-72,3)。
     */
    public static ConvexPolygon ShootFirstAreaBlue = new ConvexPolygon(
            new Vector2D(-24, 12),
            new Vector2D(-48, 30),
            new Vector2D(-48, 3),
            new Vector2D(-72, 30),
            new Vector2D(-72, 3)
    );
    /**
     * 红队第二自动发射区域：红队首个发射区域的 y 轴镜像（x 取反）。
     * 顶点：(-24,-12)、(-48,-30)、(-48,-3)、(-72,-30)、(-72,-3)。
     */
    public static ConvexPolygon ShootSecondAreaRed = new ConvexPolygon(
            new Vector2D(-24, -12),
            new Vector2D(-48, -30),
            new Vector2D(-48, -3),
            new Vector2D(-72, -30),
            new Vector2D(-72, -3)
    );
    /**
     * 蓝队第二自动发射区域：蓝队首个发射区域的原点中心对称（x,y 均取反）。
     * 顶点：(24,12)、(48,30)、(48,3)、(72,30)、(72,3)。
     */
    public static ConvexPolygon ShootSecondAreaBlue = new ConvexPolygon(
            new Vector2D(24, 12),
            new Vector2D(48, 30),
            new Vector2D(48, 3),
            new Vector2D(72, 30),
            new Vector2D(72, 3)
    );
    /**
     * 底盘半长（英寸）：底盘中心到最后端 / 最前端中点的距离。
     * 用于在「最后端中点坐标」与「底盘中心坐标」之间换算，以及由 intake 目标点反推中心位姿。
     * <p>实机测量（2026-12 标定）：半长 224 mm ≈ 8.82 in。
     */
    public static double chassisHalfLengthIn = 8.81968504;

    /**
     * 铲子放下后，铲尖超出「底盘最前端中点」的距离（英寸）。
     *
     * <p>前往取球点的动作以<b>放下铲子的最前端</b>作为机器前端基准：
     * 中心到铲尖的距离 = {@link #chassisHalfLengthIn} + 本值。其余动作（停靠、发射区域、
     * 外接矩形等）仍按 {@link #chassisHalfLengthIn} 计算，不受本值影响。
     *
     * <p>实机测量（2026-12 标定）：铲尖超出 109 mm ≈ 4.29 in。
     */
    public static double shovelDownExtraIn = 4.29133858;

    /**
     * 铲子放下时，底盘中心到铲尖的距离（英寸）。
     *
     * @return {@link #chassisHalfLengthIn} + {@link #shovelDownExtraIn}
     */
    public static double shovelDownHalfLengthIn() {
        return chassisHalfLengthIn + shovelDownExtraIn;
    }

    // ==================== 取球点（intake 目标点，单位：英寸） ====================

    /**
     * 红队第一个取球点（场地右下）。
     * <p>蓝队取球点 {@link #EatPoint1Blue} 为其原点中心对称 (x,y)→(-x,-y)。
     */
    public static Vector2D EatPoint1 = new Vector2D(24, -72);
    /**
     * 红队第二个取球点（场地左下）。
     * <p>蓝队取球点 {@link #EatPoint2Blue} 为其原点中心对称 (x,y)→(-x,-y)。
     */
    public static Vector2D EatPoint2 = new Vector2D(-72, -24);

    /**
     * 蓝队第一个取球点（场地右上）：{@link #EatPoint1} 的原点中心对称 (x,y)→(-x,-y)。
     * 红方 (24, -72) → 蓝方 (-24, 72)。
     */
    public static Vector2D EatPoint1Blue = new Vector2D(-24, 72);
    /**
     * 蓝队第二个取球点（场地左上）：{@link #EatPoint2} 的原点中心对称 (x,y)→(-x,-y)。
     * 红方 (-72, -24) → 蓝方 (72, 24)。
     */
    public static Vector2D EatPoint2Blue = new Vector2D(72, 24);

    /**
     * 地面吸球路线起点（底盘中心位姿，红队）：到达该点后开始「边前进边吸球」。
     * todo: 实机标定
     */
    public static Pose2d GroundSweepStartRed = new Pose2d(36, -48, Math.PI);
    /**
     * 地面吸球路线终点（底盘中心位姿，红队）。
     * todo: 实机标定
     */
    public static Pose2d GroundSweepEndRed = new Pose2d(-36, -48, Math.PI);
    /**
     * 地面吸球路线起点（底盘中心位姿，蓝队）：红队起点的中心对称 (x,y)->(-x,-y)。
     * todo: 实机标定
     */
    public static Pose2d GroundSweepStartBlue = new Pose2d(-36, 48, 0);
    /**
     * 地面吸球路线终点（底盘中心位姿，蓝队）：红队终点的中心对称 (x,y)->(-x,-y)。
     * todo: 实机标定
     */
    public static Pose2d GroundSweepEndBlue = new Pose2d(36, 48, 0);

    /**
     * 底盘半宽（英寸）：底盘中心到左右侧中点的距离。
     * 与 {@link #chassisHalfLengthIn} 一起构成底盘外接矩形，用于判定「整机轮廓完全进入区域」。
     * <p>实机测量（2026-12 标定）：半宽 217 mm ≈ 8.54 in。
     */
    public static double chassisHalfWidthIn = 8.54330709;

    /**
     * Hive 正下方矩形区域（红队）：(24,-25)、(24,-1)、(-24,-1)、(-24,-25)。
     * 即 x∈[-24,24]、y∈[-25,-1]；蓝队为其中心对称区域（{@link #HiveRectBlue}）。
     */
    public static ConvexPolygon HiveRectRed = new ConvexPolygon(
            new Vector2D(24, -25),
            new Vector2D(24, -1),
            new Vector2D(-24, -1),
            new Vector2D(-24, -25)
    );
    /**
     * Hive 正下方矩形区域（蓝队）：红队区域的中心对称 (x,y)->(-x,-y)，
     * 即 x∈[-24,24]、y∈[1,25]。
     */
    public static ConvexPolygon HiveRectBlue = new ConvexPolygon(
            new Vector2D(-24, 25),
            new Vector2D(-24, 1),
            new Vector2D(24, 1),
            new Vector2D(24, 25)
    );

    /**
     * Hive 禁线（红队）：(28,-24) 与 (-28,-24) 两点间线段。机器人（含整机轮廓）不得与其接触。
     * 蓝队为其中心对称线段（{@link #HiveForbiddenLineBlueA}/{@link #HiveForbiddenLineBlueB}）。
     *
     * <p><b>两端各延长 4 in</b>（矩形半宽 24 → 28）：实车切转角时常从禁线端点外侧擦过，
     * 几何上不碰线但视觉上压线很危险，延长后端点附近也进入避让判定范围。
     * 纵向车道 {@code approachX} 会以该端点 |x| 为基准重新外扩，保证间隙仍达标。
     */
    public static Vector2D HiveForbiddenLineRedA = new Vector2D(28, -24);
    public static Vector2D HiveForbiddenLineRedB = new Vector2D(-28, -24);
    /**
     * Hive 禁线（蓝队）：中心对称后为 (-28,24) 与 (28,24) 两点间线段。
     */
    public static Vector2D HiveForbiddenLineBlueA = new Vector2D(-28, 24);
    public static Vector2D HiveForbiddenLineBlueB = new Vector2D(28, 24);

    /**
     * Hive 避让安全间隙（英寸）：<b>整机轮廓</b>与 Hive 矩形边界 / <b>Hive 禁线</b>之间必须保留的
     * 最小距离。用于 {@code HiveRoutePlanner} 的全部绕行车道、绕角弧线半径与「直线是否可行」判定
     * （判定阈值 = {@link #chassisHalfWidthIn} + 本值，即以底盘中心到禁线的距离计）。
     *
     * <p>取 5.0：规则要求整机不得越过禁线，机器人定位有 ±1~2 in 漂移，留 5 in 可保证
     * 实车任何时刻的轮廓都处在「距禁线 5 in 之外」的区域。需实机标定。
     */
    public static double hiveAvoidClearanceIn = 5.0;

    /**
     * 自动发射射速人工微调（tick/s，<b>正 = 加快，负 = 减慢</b>，默认 0）。
     *
     * <p>用途：赛场上若发现「自动解算出的射速略欠 / 略过」，在 Dashboard 上小幅补偿即可，
     * <b>不改变瞄准角与仰角</b>，也不改变预载转速。只叠加在「自动瞄准解算 + 发射」的目标转速上
     * （自动阶段与 TeleOp 自动瞄准共用同一解算路径），手动瞄准发射完全不受影响。
     *
     * <p>实际生效值被 {@code Turret} 钳到 <b>±150 tick/s</b>，防止误输入把球打飞。
     */
    public static double autoFireSpeedTrim = 0.0;

    /**
     * todo:红队重置姿态（单位：英寸，弧度）
     * 包含初始位置(x, y)和初始朝向(theta)
     */
    public static Pose2d ResetPoseRed = new Pose2d(63, -60.7, -Math.PI/2);

    /**
     * todo:蓝队重置姿态（单位：英寸，弧度）
     * 包含初始位置(x, y)和初始朝向(theta)
     */
    public static Pose2d ResetPoseBlue = new Pose2d(63, 60.7, Math.PI/2);

    /**
     * 初始操控模式标志
     * true=无头模式（场心地坐标系），false=有头模式（机器人坐标系）
     */
    public static boolean InitialUseNoHeadMode = false;

    /**
     * todo:停车时间阈值（单位：毫秒）
     * 自动阶段剩余时间小于此值时执行停车
     */
    public static long PARK_TIME_THRESHOLD_MS = 3000;

    /**
      * FTC 场地半边长（英寸）：12 ft × 12 ft 场地以原点为中心，边界为 x/y = ±72。
     * 用于 {@code AutoParams#nearestSafePose} 脱困时不得开出场地边框。
     */
    public static double fieldHalfSizeIn = 72.0;

    // ==================== 停靠区域（矩形，FTC 自动阶段结束停靠计分用） ====================
    // 红方停靠区域位于场地底部（y ∈ [-72, -60]），两个矩形沿 x 方向并排：
    //   Zone 1: x ∈ [-36, -24.5],  y ∈ [-72, -60]  → 宽 11.5 × 深 12
    //   Zone 2: x ∈ [-47.5, -36],  y ∈ [-72, -60]  → 宽 11.5 × 深 12
    // 蓝方为其原点中心对称（x、y 均取反）。

    /** 红方停靠区域 1：四个顶点（顺序任意）。 */
    public static ConvexPolygon ParkZone1Red = new ConvexPolygon(
            new Vector2D(-24.5, -72),
            new Vector2D(-36, -72),
            new Vector2D(-24.5, -60),
            new Vector2D(-36, -60)
    );
    /** 红方停靠区域 2。 */
    public static ConvexPolygon ParkZone2Red = new ConvexPolygon(
            new Vector2D(-36, -72),
            new Vector2D(-47.5, -72),
            new Vector2D(-36, -60),
            new Vector2D(-47.5, -60)
    );
    /** 蓝方停靠区域 1（红方 Zone 1 中心对称）。 */
    public static ConvexPolygon ParkZone1Blue = new ConvexPolygon(
            new Vector2D(24.5, 72),
            new Vector2D(36, 72),
            new Vector2D(24.5, 60),
            new Vector2D(36, 60)
    );
    /** 蓝方停靠区域 2（红方 Zone 2 中心对称）。 */
    public static ConvexPolygon ParkZone2Blue = new ConvexPolygon(
            new Vector2D(36, 72),
            new Vector2D(47.5, 72),
            new Vector2D(36, 60),
            new Vector2D(47.5, 60)
    );

    /**
     * 停靠时机器人有 <b>1/3 底盘</b> 进入停靠区域的重叠比例。
     * 1/3 底盘长度（= 2/3 半长）需位于区域内，用于由区域反推目标停靠中心位姿。
     */
    public static double PARK_ENTER_RATIO = 1.0 / 3.0;

    /**
     * 自动阶段总时长（单位：毫秒）
     */
    public static long AUTONOMOUS_DURATION_MS = 30000;

    /**
     * 球门位置（瞄准目标点，仅 x/y 有意义，heading 忽略）：
     * Red_Audience_Up: (19.5, -12.75)
     * Red_Audience_Down: (-19.5, -12.75)
     * Blue_Audience_Up: (19.5, 12.75)
     * Blue_Audience_Down: (-19.5, 12.75)
     */
    public static Pose2d RedAudienceUp = new Pose2d(19.5, -12.75, 0);
    public static Pose2d RedAudienceDown = new Pose2d(-19.5, -12.75, 0);
    public static Pose2d BlueAudienceUp = new Pose2d(19.5, 12.75, 0);
    public static Pose2d BlueAudienceDown = new Pose2d(-19.5, 12.75, 0);

    /**
     * 球门开口宽度 20 in 的半宽（英寸）。共同瞄准模式下两只炮台分别对准
     * {@code (goal.x, goal.y ± GoalHalfWidthIn)} 两个端点（球门前沿沿 y 轴）。
     */
    public static double GoalHalfWidthIn = 10.0;

    /**
     * 不可发射区（凸多边形，场坐标系，用于炮台自动瞄准的预载判定）。
     * <p>{@code null} 表示不启用——任何位置都视为可发射；判定点为底盘中心。
     * <p>当前为长方形：x ∈ [-24, 24]、y ∈ [-24, 24]（顶点 (24,24) 到 (-24,-24)）。
     * <p>位于该区域内时按"最近有效射程"预载：转速/仰角取该发射器 {@code minRange} 处的解算值。
     */
    public static ConvexPolygon NoShootArea = new ConvexPolygon(
            new Vector2D(24, 24),
            new Vector2D(24, -24),
            new Vector2D(-24, -24),
            new Vector2D(-24, 24));

    // ==================== HIVE 单地图解算超参 ====================
    // 单位约定：长度一律英寸（与场地坐标系一致），角度一律度（变量名带 Deg 后缀），
    // 解算内部再转换为弧度（见 MT1Localizer.solveHiveObservation）。

    /**
     * todo:HIVE 枢轴中心相对场地地面的高度 h（英寸）
     * 用于 MT1Localizer.md §3.2 的贴地约束解算；误差会线性传入 x 修正量，必须实机标定
     */
    public static double hivePivotHeightIn = 43.95;

    /**
     * todo:CELL 放下时（HIVE 水平/中间）的倾角上界（度）
     * |θ| ≤ 该值 → MIDDLE；同时也是"稳定位于一侧"的倾角下界，需实机标定
     */
    public static double hiveCellDownAngleDeg = 23.0;

    /**
     * todo:CELL 抬起时（HIVE 稳定位于一侧）的倾角上界（度），必须 > hiveCellDownAngleDeg
     * |θ| 超过该值 → 该帧直接拒绝（该值同时作为三角方程取根筛选的范围），需实机标定
     */
    public static double hiveCellUpAngleDeg = 35.0;

    /**
     * todo:姿态交叉校验容差（度）
     * 由位置解出的 φ 与由 rawPitch 独立推算的 φ 之差超过该值 → 判为 z' 退化帧, 丢弃该帧 HIVE 观测。
     * 前提: 机器人贴地平放（真实 pitch ≈ 0）。需实机标定
     */
    public static double hivePitchCheckTolDeg = 10.0;

    /**
     * todo:HIVE 倾角符号约定
     * true  → θ > 0 表示 AUDIENCE_UP 侧抬升
     * false → θ > 0 表示 AUDIENCE_DOWN 侧抬升
     * 具体对应关系由 fmap 与 HIVE 安装方向决定，需实机标定
     */
    public static boolean hivePositiveAngleIsAudienceUp = Boolean.FALSE;
}