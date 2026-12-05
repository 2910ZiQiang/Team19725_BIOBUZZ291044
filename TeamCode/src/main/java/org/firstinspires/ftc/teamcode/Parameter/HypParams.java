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
    public static double maxV = 2.0;

    /**
     * 底盘最大角速
     */
    public static double maxOmega = Math.PI;

    /**
     * todo:红队初始姿态（单位：英寸，弧度）
     * 包含初始位置(x, y)和初始朝向(theta)
     */
    public static Pose2d startPoseRed = new Pose2d(-41.3, -55,0);

    /**
     * todo:蓝队初始姿态（单位：英寸，弧度）
     * 包含初始位置(x, y)和初始朝向(theta)
     */
    public static Pose2d startPoseBlue = new Pose2d(-41.3, 55, 0);
    /**
     * todo:蓝队自动停车姿态（单位：英寸，弧度）
     */
    public static Pose2d StopPoseBlue = new Pose2d(0, 24, Math.PI);
    /**
     * todo:红队自动停车姿态（单位：英寸，弧度）
     */
    public static Pose2d StopPoseRed = new Pose2d(0, -24, Math.PI);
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
     * todo: 实机测量标定
     */
    public static double chassisHalfLengthIn = 9.0;

    /**
     * 铲子放下后，铲尖超出「底盘最前端中点」的距离（英寸）。
     *
     * <p>前往取球点的动作以<b>放下铲子的最前端</b>作为机器前端基准：
     * 中心到铲尖的距离 = {@link #chassisHalfLengthIn} + 本值。其余动作（停靠、发射区域、
     * 外接矩形等）仍按 {@link #chassisHalfLengthIn} 计算，不受本值影响。
     *
     * todo: 实机测量标定
     */
    public static double shovelDownExtraIn = 4.0;

    /**
     * 铲子放下时，底盘中心到铲尖的距离（英寸）。
     *
     * @return {@link #chassisHalfLengthIn} + {@link #shovelDownExtraIn}
     */
    public static double shovelDownHalfLengthIn() {
        return chassisHalfLengthIn + shovelDownExtraIn;
    }

    /**
     * 第一个取球点（intake 目标点，单位：英寸）。
     */
    public static Vector2D EatPoint1 = new Vector2D(24, -72);
    /**
     * 第二个取球点（intake 目标点，单位：英寸）。
     */
    public static Vector2D EatPoint2 = new Vector2D(-72, -24);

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
     * todo: 实机测量标定
     */
    public static double chassisHalfWidthIn = 9.0;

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
     * Hive 禁线（红队）：(24,-24) 与 (-24,-24) 两点间线段。机器人（含整机轮廓）不得与其接触。
     * 蓝队为其中心对称线段（{@link #HiveForbiddenLineBlueA}/{@link #HiveForbiddenLineBlueB}）。
     */
    public static Vector2D HiveForbiddenLineRedA = new Vector2D(24, -24);
    public static Vector2D HiveForbiddenLineRedB = new Vector2D(-24, -24);
    /**
     * Hive 禁线（蓝队）：中心对称后为 (-24,24) 与 (24,24) 两点间线段。
     */
    public static Vector2D HiveForbiddenLineBlueA = new Vector2D(-24, 24);
    public static Vector2D HiveForbiddenLineBlueB = new Vector2D(24, 24);

    /**
     * 绕行 Hive 矩形时，整机轮廓越出矩形边界方向上的额外安全间隙（英寸），
     * 用于 {@code GoTo*AvoidHiveAction} 的绕行路线。需实机标定。
     */
    public static double hiveAvoidClearanceIn = 2.0;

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
    public static final double PARK_ENTER_RATIO = 1.0 / 3.0;

    /**
     * 自动阶段总时长（单位：毫秒）
     */
    public static long AUTONOMOUS_DURATION_MS = 30000;

    /**
     * 球门位置（瞄准目标点，仅 x/y 有意义，heading 忽略）：
     * Red_Audience_Up: (17.7, -12.75)
     * Red_Audience_Down: (-17.7, -12.75)
     * Blue_Audience_Up: (17.7, 12.75)
     * Blue_Audience_Down: (-17.7, 12.75)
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
     * <p>当前为长方形：x ∈ [-24, 24]、y ∈ [-72, 72]（顶点 (24,72) 到 (-24,-72)）。
     * <p>位于该区域内时预载转速固定为 {@code Turret.noShootPreSpeed}、仰角取 {@code pitchMin}。
     */
    public static ConvexPolygon NoShootArea = new ConvexPolygon(
            new Vector2D(24, 72),
            new Vector2D(24, -72),
            new Vector2D(-24, -72),
            new Vector2D(-24, 72));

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