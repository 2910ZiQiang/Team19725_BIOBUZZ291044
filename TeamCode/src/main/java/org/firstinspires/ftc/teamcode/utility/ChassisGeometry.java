package org.firstinspires.ftc.teamcode.utility;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;

/**
 * 底盘几何换算工具：在「底盘中心」与「底盘最后端中点 / 前端 intake 目标点」之间进行坐标换算。
 *
 * <p>约定（与 RoadRunner 场地坐标系一致）：
 * <ul>
 *   <li>底盘中心 O = (cx, cy)，朝向 θ（前进方向单位向量 (cosθ, sinθ)）</li>
 *   <li>底盘半长 L = {@link HypParams#chassisHalfLengthIn}（中心到最后端 / 最前端中点的距离）</li>
 *   <li>最后端中点 R = O - L·(cosθ, sinθ)</li>
 *   <li>最前端中点（intake 位置）F = O + L·(cosθ, sinθ)</li>
 * </ul>
 */
public class ChassisGeometry {

    /**
     * 由底盘最后端中点的坐标推算底盘中心坐标。
     * 中心 = 最后端中点 + 半长 · (cosθ, sinθ)。
     *
     * @param rearX   最后端中点 x（英寸）
     * @param rearY   最后端中点 y（英寸）
     * @param heading 机器人朝向（弧度）
     * @return 底盘中心坐标
     */
    public static Vector2D centerFromRearMidpoint(double rearX, double rearY, double heading) {
        double l = HypParams.chassisHalfLengthIn;
        return new Vector2D(rearX + l * Math.cos(heading), rearY + l * Math.sin(heading));
    }

    /**
     * 由底盘中心坐标推算最后端中点坐标。
     * 最后端中点 = 中心 - 半长 · (cosθ, sinθ)。
     */
    public static Vector2D rearMidpointFromCenter(double cx, double cy, double heading) {
        double l = HypParams.chassisHalfLengthIn;
        return new Vector2D(cx - l * Math.cos(heading), cy - l * Math.sin(heading));
    }

    /**
     * 由底盘中心坐标推算最前端中点（intake 安装位置）坐标。
     * 前端中点 = 中心 + 半长 · (cosθ, sinθ)。
     */
    public static Vector2D frontMidpointFromCenter(double cx, double cy, double heading) {
        double l = HypParams.chassisHalfLengthIn;
        return new Vector2D(cx + l * Math.cos(heading), cy + l * Math.sin(heading));
    }

    /**
     * 根据 intake 目标点与机器人当前中心位置，计算机器人应到达的目标底盘中心位姿。
     *
     * <p>目标同时满足：
     * <ol>
     *   <li>前端 intake 恰好到达 {@code (intakeX, intakeY)}；</li>
     *   <li>机器人朝向面朝该取球点。</li>
     * </ol>
     * 以「当前中心 → 取球点」的方向作为逼近航向 θ，则目标中心
     * C = 取球点 - 半长·(cosθ, sinθ)。此时由 C 指向取球点的方向恰为 θ，
     * 因此 intake 到位且朝向正确，二者自洽。
     *
     * @param intakeX   intake 目标点 x（英寸）
     * @param intakeY   intake 目标点 y（英寸）
     * @param currentCx 当前底盘中心 x（用于确定逼近航向）
     * @param currentCy 当前底盘中心 y
     * @return 目标底盘中心位姿（位置 + 朝向）
     */
    public static Pose2d centerPoseFromIntakeTarget(double intakeX, double intakeY,
                                                    double currentCx, double currentCy) {
        return centerPoseFromFrontTarget(intakeX, intakeY, currentCx, currentCy,
                HypParams.chassisHalfLengthIn);
    }

    /**
     * 由「铲尖目标点」反推底盘中心位姿：机器前端取<b>放下铲子的最前端</b>，
     * 且车头<b>垂直于最近的场地边框并朝外</b>（即正对边框上的取球点）。
     *
     * <p>取球点均位于场地边框上（x = ±{@link HypParams#fieldHalfSizeIn} 或
     * y = ±{@link HypParams#fieldHalfSizeIn}），因此「车头正对取球点」等价于
     * 「车头沿该边框的外法线方向」，由 {@link #borderPerpendicularHeading} 给出：
     * <ul>
     *   <li>左边框 (x = -72) → θ = π；右边框 (x = +72) → θ = 0；</li>
     *   <li>下边框 (y = -72) → θ = -π/2；上边框 (y = +72) → θ = +π/2。</li>
     * </ul>
     * 目标中心 = 铲尖目标点 - 铲长·(cosθ, sinθ)，此时铲尖恰好落在取球点。
     *
     * @param shovelX   铲尖目标点 x（英寸）
     * @param shovelY   铲尖目标点 y（英寸）
     * @param currentCx 当前底盘中心 x（保留参数，航向不再依赖进入方向）
     * @param currentCy 当前底盘中心 y（保留参数）
     * @return 目标底盘中心位姿（位置 + 垂直于边框的朝外航向）
     */
    public static Pose2d centerPoseFromShovelFrontTarget(double shovelX, double shovelY,
                                                         double currentCx, double currentCy) {
        double heading = borderPerpendicularHeading(shovelX, shovelY);
        double d = HypParams.shovelDownHalfLengthIn();
        return new Pose2d(shovelX - d * Math.cos(heading),
                shovelY - d * Math.sin(heading),
                heading);
    }

    /**
     * 场地边框外法线航向：取距给定点最近的一条边框（比较到左右边框与上下边框的距离），
     * 返回车头正对该边框、指向场外的航向。
     *
     * <p>取球点位于边框上时，该航向同时满足「车头朝向取球点」与「车头垂直于场地边框」。
     *
     * @param x 目标点 x（英寸）
     * @param y 目标点 y（英寸）
     * @return 航向（弧度）：左 π / 右 0 / 下 -π/2 / 上 +π/2
     */
    public static double borderPerpendicularHeading(double x, double y) {
        double limit = HypParams.fieldHalfSizeIn;
        double distToVerticalBorder = limit - Math.abs(x);    // 距左 / 右边框
        double distToHorizontalBorder = limit - Math.abs(y);  // 距上 / 下边框
        if (distToVerticalBorder <= distToHorizontalBorder) {
            return (x >= 0) ? 0.0 : Math.PI;
        }
        return (y >= 0) ? Math.PI / 2.0 : -Math.PI / 2.0;
    }

    /**
     * 通用版：由「前端目标点」反推底盘中心位姿，前端距离由调用方指定。
     *
     * @param frontX        前端目标点 x（英寸）
     * @param frontY        前端目标点 y（英寸）
     * @param currentCx     当前底盘中心 x（用于确定逼近航向）
     * @param currentCy     当前底盘中心 y
     * @param frontHalfDistance 底盘中心到前端基准点的距离（英寸）
     * @return 目标底盘中心位姿（位置 + 朝向）
     */
    public static Pose2d centerPoseFromFrontTarget(double frontX, double frontY,
                                                   double currentCx, double currentCy,
                                                   double frontHalfDistance) {
        double heading = Math.atan2(frontY - currentCy, frontX - currentCx);
        double cx = frontX - frontHalfDistance * Math.cos(heading);
        double cy = frontY - frontHalfDistance * Math.sin(heading);
        return new Pose2d(cx, cy, heading);
    }

    /**
     * 底盘外接矩形的四个顶点（场地坐标系），用于判定「整机轮廓」与区域的包含/相交关系。
     *
     * <p>以底盘中心位姿为基准，长边沿航向（半长 {@link HypParams#chassisHalfLengthIn}），
     * 短边垂直于航向（半宽 {@link HypParams#chassisHalfWidthIn}）。
     *
     * @param pose 底盘中心位姿
     * @return 四个角点（顺序不作保证，{@link ConvexPolygon} 会按逆时针重排）
     */
    public static Vector2D[] footprintCorners(Pose2d pose) {
        double l = HypParams.chassisHalfLengthIn;
        double w = HypParams.chassisHalfWidthIn;
        double c = Math.cos(pose.heading.toDouble());
        double s = Math.sin(pose.heading.toDouble());
        double cx = pose.position.x;
        double cy = pose.position.y;
        // 局部坐标 (±l, ±w) 旋转航向后平移到中心
        return new Vector2D[]{
                corner(cx, cy, l, w, c, s),
                corner(cx, cy, l, -w, c, s),
                corner(cx, cy, -l, -w, c, s),
                corner(cx, cy, -l, w, c, s)
        };
    }

    /** 单个角点：局部 (lx, ly) 绕中心旋转航向后平移到场地坐标 */
    private static Vector2D corner(double cx, double cy, double lx, double ly, double c, double s) {
        return new Vector2D(cx + lx * c - ly * s, cy + lx * s + ly * c);
    }

    /**
     * 底盘外接矩形（{@link ConvexPolygon} 形式），便于用
     * {@link ConvexPolygon#Contains(ConvexPolygon)} 判定整机是否完全位于某区域内。
     */
    public static ConvexPolygon footprintPolygon(Pose2d pose) {
        return new ConvexPolygon(footprintCorners(pose));
    }
}
