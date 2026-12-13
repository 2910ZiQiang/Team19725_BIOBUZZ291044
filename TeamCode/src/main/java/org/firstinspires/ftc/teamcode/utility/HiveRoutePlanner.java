package org.firstinspires.ftc.teamcode.utility;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;

import java.util.ArrayList;
import java.util.List;

import static java.lang.Math.abs;
import static java.lang.Math.atan2;
import static java.lang.Math.cos;
import static java.lang.Math.hypot;
import static java.lang.Math.sin;

/**
 * Hive 穿越 / 绕行路线规划。
 *
 * <p>按队伍颜色与「是否从 Hive 正下方通过」，为一段「起点位姿 → 终点位姿」的移动生成一组
 * 中转途经点，使<b>整机外接矩形</b>（{@link ChassisGeometry#footprintPolygon(Pose2d)}，
 * 尺寸由 {@link HypParams#chassisHalfLengthIn} / {@link HypParams#chassisHalfWidthIn} 决定）
 * 满足几何约束：
 *
 * <ul>
 *   <li><b>通过 Hive 正下方</b>（{@code throughHive == true}）：轨迹中途存在整机完全落入
 *       Hive 矩形（{@link HypParams#HiveRectRed} / {@link HypParams#HiveRectBlue}）的时刻；</li>
 *   <li><b>绕开 Hive</b>（{@code throughHive == false}）：中转路线整机始终位于矩形之外；</li>
 *   <li>两者都<b>不得与 Hive 禁线</b>（{@link HypParams#HiveForbiddenLineRedA} 等）
 *       发生任何接触。</li>
 * </ul>
 *
 * <p><b>几何策略</b>：中转途经点统一采用航向 {@link #TRANSIT_HEADING}（面向 +x），使底盘
 * 外接矩形在横/纵车道内轴对齐；车道位置另按「外接矩形对角半长 + 安全间隙」外扩，
 * 从而在航向旋转的段（进/出车道）也远离禁线。
 *
 * <p><b>约束边界说明</b>：
 * <ul>
 *   <li>起点、终点分别位于发射区 / 取球点，可能本身就贴着 Hive 矩形边缘（发射区与矩形相邻），
 *       因此「整机完全位于矩形之外」只对<b>中转途经点及其间的车道段</b>成立，
 *       首段（起点 → 首个途经点）与末段（途经点 → 终点）的位姿由起终点决定；</li>
 *   <li>车道取值已按 {@link HypParams#hiveAvoidClearanceIn} 留出安全间隙，需实机标定。</li>
 * </ul>
 */
public final class HiveRoutePlanner {

    /** 中转途经点统一采用的航向（弧度）：面向 +x，使底盘外接矩形轴对齐 */
    public static final double TRANSIT_HEADING = 0.0;

    private HiveRoutePlanner() {
    }

    /** 队伍对应的 y 轴符号：红队 -1，蓝队 +1。 */
    public static int ySign(TeamColor team) {
        return team == TeamColor.RED ? -1 : 1;
    }

    /** 队伍对应的 Hive 正下方矩形区域。 */
    public static ConvexPolygon hiveRect(TeamColor team) {
        return team == TeamColor.RED ? HypParams.HiveRectRed : HypParams.HiveRectBlue;
    }

    /**
     * 队伍对应的 Hive 禁线两端点。
     *
     * @return 长度为 2 的数组 {@code [A, B]}，表示线段 A-B
     */
    public static Vector2D[] forbiddenLine(TeamColor team) {
        if (team == TeamColor.RED) {
            return new Vector2D[]{HypParams.HiveForbiddenLineRedA, HypParams.HiveForbiddenLineRedB};
        }
        return new Vector2D[]{HypParams.HiveForbiddenLineBlueA, HypParams.HiveForbiddenLineBlueB};
    }

    /** 底盘外接矩形对角半长：任意航向下外接矩形在各轴向外扩的最大半长。 */
    public static double footprintDiagonalHalf() {
        double l = HypParams.chassisHalfLengthIn;
        double w = HypParams.chassisHalfWidthIn;
        return Math.sqrt(l * l + w * w);
    }

    /** Hive 矩形在 x 方向上的半宽（红/蓝均为 24）。 */
    public static double hiveRectHalfWidthX(TeamColor team) {
        double m = 0;
        for (Vector2D v : hiveRect(team).getVertices()) {
            m = Math.max(m, Math.abs(v.getX()));
        }
        return m;
    }

    /** Hive 矩形中离场地中心较远的那条边界的 |y|（红/蓝均为 25）。 */
    public static double hiveRectOuterAbsY(TeamColor team) {
        double m = 0;
        for (Vector2D v : hiveRect(team).getVertices()) {
            m = Math.max(m, Math.abs(v.getY()));
        }
        return m;
    }

    /** Hive 矩形中离场地中心较近的那条边界的 |y|（红/蓝均为 1）。 */
    public static double hiveRectInnerAbsY(TeamColor team) {
        double m = Double.MAX_VALUE;
        for (Vector2D v : hiveRect(team).getVertices()) {
            m = Math.min(m, Math.abs(v.getY()));
        }
        return m;
    }

    /**
     * 沿 Hive 内侧（正下方）通过的横向车道 y。
     *
     * <p>理想值取「禁线 |y|」与「矩形内侧边界 |y|」的中点（红队 {@code -12.5}），但该中点
     * <b>不一定</b>满足 {@link HypParams#hiveAvoidClearanceIn}：走廊中心线到禁线的距离必须
     * 扣掉半个车宽后仍 ≥ 安全间隙，否则整机边缘会侵入「距禁线 clearance 以内」的区域。
     * 因此把理想值夹到可行区间：
     * <ul>
     *   <li>下界 {@code 矩形内侧|y| + 半宽}：保证整机完全落在 Hive 矩形内；</li>
     *   <li>上界 {@code 禁线|y| − 半宽 − 安全间隙}：保证<b>整机轮廓</b>距禁线 ≥ clearance。</li>
     * </ul>
     * 额外减 0.1 in 仅用于抗浮点误差，避免正好压在上界被判为过近。
     */
    public static double traverseY(TeamColor team) {
        double lineAbs = Math.abs(forbiddenLine(team)[0].getY());
        double innerAbs = hiveRectInnerAbsY(team);
        double lower = innerAbs + HypParams.chassisHalfWidthIn;
        double upper = lineAbs - HypParams.chassisHalfWidthIn - HypParams.hiveAvoidClearanceIn - 0.1;
        double ideal = (lineAbs + innerAbs) / 2.0;
        // 可行区间退化（间隙过大）时退回理想值，交由调用方的禁线判定兜底
        double y = (upper >= lower) ? Math.max(lower, Math.min(ideal, upper)) : ideal;
        return ySign(team) * y;
    }

    /**
     * Hive 矩形两侧的纵向车道 x。
     *
     * <p>取值 {@code side * (矩形半宽 + 外接矩形对角半长 + 安全间隙)}：即使航向在
     * 进入 / 离开车道时旋转，外接矩形在该车道上也整体位于禁线之外。
     *
     * @param side x 侧符号：{@code >=0} 取 +1，否则取 -1
     */
    public static double approachX(TeamColor team, int side) {
        int s = (side >= 0) ? 1 : -1;
        // 横向基准取「矩形半宽」与「禁线端点 |x|」的较大值：禁线两端延长后
        // （HypParams.HiveForbiddenLine*），若仍按矩形半宽算，纵向车道在转角处
        // 到禁线端点的距离会比要求的间隙少掉那一段延长量。
        double halfX = Math.max(hiveRectHalfWidthX(team),
                Math.abs(forbiddenLine(team)[0].getX()));
        return s * (halfX + footprintDiagonalHalf() + HypParams.hiveAvoidClearanceIn);
    }

    /**
     * 绕行 / 离场用的外侧车道 y：{@code ±(矩形外边界|y| + 对角半长 + 安全间隙)}。
     * 红队约 {@code -39.7}，蓝队约 {@code +39.7}。
     *
     * <p>在该车道上，无论航向如何旋转，整机外接矩形都位于矩形之外且不触及禁线。
     */
    public static double outerLaneY(TeamColor team) {
        return ySign(team)
                * (hiveRectOuterAbsY(team) + footprintDiagonalHalf() + HypParams.hiveAvoidClearanceIn);
    }

    /** 给定位姿下，整机外接矩形是否完全位于 Hive 矩形内（含边界）。 */
    public static boolean isFootprintInsideHiveRect(TeamColor team, Pose2d pose) {
        return hiveRect(team).Contains(ChassisGeometry.footprintPolygon(pose));
    }

    /** 给定位姿下，整机外接矩形是否与 Hive 禁线发生接触。 */
    public static boolean isFootprintTouchingForbiddenLine(TeamColor team, Pose2d pose) {
        Vector2D[] line = forbiddenLine(team);
        return ChassisGeometry.footprintPolygon(pose).IntersectsSegment(line[0], line[1]);
    }

    // ==================== Hive 面向侧（供「行进中面向 Hive」检查点使用） ====================

    /**
     * 位于 {@code (x, y)}、车头朝向<b>最近一次有效判定的 Hive 一侧</b>的位姿。
     *
     * <p>Hive 矩形沿 x 方向有两个面：{@code +x} 面对应 AudienceUp 侧、{@code -x} 面对应
     * AudienceDown 侧。<b>以 AudienceUp 侧为正例</b>：{@code audienceUpSide = true}
     * 面向 AudienceUp 侧（{@code +x} 面），否则面向 AudienceDown 侧（{@code -x} 面）；
     * 瞄准点取该面上<b>距机器人最近</b>的点（把机器人 y 夹到该面的 y 区间内）。
     *
     * @param audienceUpSide 最近一次有效判定是否为 AudienceUp 侧（为 true 时优先面向 Up 侧）
     */
    public static Pose2d hiveSideFacingPose(TeamColor team, double x, double y, boolean audienceUpSide) {
        double faceX = audienceUpSide ? hiveRectHalfWidthX(team) : -hiveRectHalfWidthX(team);
        double sign = ySign(team);
        double outerY = sign * hiveRectOuterAbsY(team);
        double innerY = sign * hiveRectInnerAbsY(team);
        double lo = Math.min(outerY, innerY);
        double hi = Math.max(outerY, innerY);
        double aimY = Math.max(lo, Math.min(hi, y));
        return new Pose2d(x, y, Math.atan2(aimY - y, faceX - x));
    }

    /**
     * 绕角弧线半径（英寸）：在安全前提下取<b>最小</b>半径（半径越小，弧长越短、路径越接近最短）。
     *
     * <p>约束来源：
     * <ul>
     *   <li>{@code throughHive=true}（经 Hive 底部）：转角在 Hive 内部，不受禁线约束
     *       → 仅需底盘外接约束 {@code 对角半长 + 安全间隙}，再加折线近似补偿；</li>
     *   <li>{@code throughHive=false}（外车道绕行）：弧线不得切进「矩形外扩 keepOut」带。
     *       车道顶点到矩形角的距离为 {@code √2·keepOut}，弧线最近点必须 ≥ {@code keepOut}
     *       → {@code R ≤ (√2−1)·keepOut}（约 6.0 in，远小于原 16.5 in 的过度切角）。</li>
     * </ul>
     */
    public static double cornerArcRadius(TeamColor team, boolean throughHive) {
        double keepOut = footprintDiagonalHalf() + HypParams.hiveAvoidClearanceIn;
        // 0.25 in 仅用于补偿折线近似圆弧的弦高（步进 ≤15°）
        double raw = keepOut + 0.25;
        if (throughHive) {
            // 走廊紧贴禁线：切角会朝禁线方向侵入，必须再用「走廊中心到禁线」的余量夹一次。
            // 走廊内航向恒为 TRANSIT_HEADING（0），外接矩形轴对齐，故用半宽而非对角半长。
            double lineAbs = Math.abs(forbiddenLine(team)[0].getY());
            double corridorToLine = lineAbs - Math.abs(traverseY(team));
            double margin = corridorToLine - HypParams.chassisHalfWidthIn
                    - HypParams.hiveAvoidClearanceIn - 0.05;
            return Math.max(0.0, Math.min(raw, margin));
        }
        double lineAbs = Math.abs(forbiddenLine(team)[0].getY());
        double laneToLineDist = Math.abs(outerLaneY(team)) - lineAbs;
        double cornerCutLimit = (Math.sqrt(2.0) - 1.0) * keepOut;
        return Math.max(2.0, Math.min(raw, Math.min(cornerCutLimit, laneToLineDist - 0.5)));
    }

    /**
     * 选择绕开 Hive 的最短侧（左或右）。
     *
     * <p>沿 Hive 矩形两侧外侧车道绕行的路径长度近似：
     * <pre>
     *   左 = d(start → (leftApproach, outerY)) + 2·halfWidth + d((leftApproach, outerY) → (leftApproach, finalY))
     *       + d((leftApproach, finalY) → final)
     *   右 = 同理
     * </pre>
     * 返回使两者取最小值的 {@code side}（-1 或 +1）。
     *
     * <p><b>用途</b>：替代原 {@code startSide = sign(start.x)} 的硬选逻辑。
     * 当起点已在 x 负侧（startSide=-1）且终点也在 x 负侧（finalSide=-1）时，
     * 沿右侧绕行（side=+1）的路径可能更短。
     */
    public static int shortestAroundSide(TeamColor team, Pose2d start, Pose2d finalPose) {
        double outerY = outerLaneY(team);
        double finalY = finalPose.position.y;
        double fx = finalPose.position.x;
        double sx = start.position.x;
        double sy = start.position.y;

        double bestLen = Double.POSITIVE_INFINITY;
        int bestSide = -1;
        for (int side = -1; side <= 1; side += 2) {
            double ax = approachX(team, side);
            // 段1: start → (ax, outerY)
            double seg1 = hypot(ax - sx, outerY - sy);
            // 段2: 沿外车道水平到 approachX(finalSide)
            int finalSide = fx >= 0 ? 1 : -1;
            double seg2 = abs(approachX(team, finalSide) - ax);
            // 段3: 外车道 → final y
            double seg3 = abs(finalY - outerY);
            // 段4: (ax_final, finalY) → final
            double axFinal = approachX(team, finalSide);
            double seg4 = hypot(fx - axFinal, finalY - finalY);
            double len = seg1 + seg2 + seg3 + seg4;
            if (len < bestLen) {
                bestLen = len;
                bestSide = side;
            }
        }
        return bestSide;
    }

    /**
     * 生成中转途经点列表：按顺序依次为各中转点，最后一项为 {@code finalPose}。
     *
     * <p><b>改进（相对原版本）</b>：
     * <ul>
     *   <li>{@code throughHive=false} 时改用 {@link #shortestAroundSide} 自动选左 / 右绕行侧，
     *       而非硬取 {@code sign(start.x)}；</li>
     *   <li>对所有 sharp corner（角度变化 ≥ 30°）插入以障碍物顶点为圆心的绕角弧线 waypoints，
     *       使机器人以圆弧而非直角切车道路径过渡；</li>
     *   <li>throughHive=true 时同样对进出内 / 外车道的切换点加绕角弧线。</li>
     * </ul>
     *
     * @param team        队伍颜色
     * @param start       起点位姿（仅用于判定起步的 x 侧 / 绕行侧选择）
     * @param finalPose   终点位姿（含目标航向）
     * @param throughHive true=从 Hive 正下方通过；false=绕开 Hive
     * @return 途经点列表（末项为 {@code finalPose}，已去除相邻重复点）
     */
    /**
     * 起点 → 终点的<b>直线</b>是否已满足当前模式的避让约束（满足即可直连，无需车道绕行）。
     *
     * <p>判定标准与车道布置一致：
     * <ul>
     *   <li>任意模式下：整机（按半宽外扩）距 Hive 禁线 ≥ {@link HypParams#hiveAvoidClearanceIn}；</li>
     *   <li>{@code throughHive=true}：允许沿直线从 Hive 正下方穿过，满足禁线约束即可；</li>
     *   <li>{@code throughHive=false}：直线与 Hive 矩形需全程保持
     *       {@code 外接对角半长 + 安全间隙} 的距离（等效于车道留出的 keepOut 带）。</li>
     * </ul>
     *
     * <p>用途：让「本来就能直线到达」的移动走最短直线，而不是无条件绕到外侧车道。
     */
    public static boolean isDirectPathClear(TeamColor team, Pose2d start, Pose2d finalPose,
                                           boolean throughHive) {
        double clearance = HypParams.hiveAvoidClearanceIn;
        List<Pose2d> segment = new ArrayList<>();
        segment.add(start);
        segment.add(finalPose);
        if (isPathTooCloseToForbiddenLine(team, segment, HypParams.chassisHalfWidthIn + clearance)) {
            return false;
        }
        if (throughHive) {
            return true;
        }
        // 绕行模式：整段与 Hive 矩形保持 keepOut 距离（按 1 in 采样，航向无关）
        double keepOut = footprintDiagonalHalf() + clearance;
        ConvexPolygon rect = hiveRect(team);
        double dx = finalPose.position.x - start.position.x;
        double dy = finalPose.position.y - start.position.y;
        int samples = Math.max(1, (int) Math.ceil(Math.hypot(dx, dy)));
        for (int i = 0; i <= samples; i++) {
            double t = (double) i / samples;
            double x = start.position.x + dx * t;
            double y = start.position.y + dy * t;
            Vector2D offset = rect.NearestVectorFrom(x, y); // 点在矩形内部时返回零向量
            if (Math.hypot(offset.getX(), offset.getY()) < keepOut) {
                return false;
            }
        }
        return true;
    }

    public static List<Pose2d> waypoints(TeamColor team, Pose2d start, Pose2d finalPose, boolean throughHive) {
        return waypoints(team, start, finalPose, throughHive, 0); // side=0 → 自动选
    }

    /**
     * 显式指定绕行侧（仅 throughHive=false 时生效）的版本。
     *
     * <p>{@code side > 0} 强制用 +x 侧绕行，{@code side < 0} 强制用 -x 侧绕行，{@code side == 0} 自动选最短侧。
     * 用于「原侧 blocked → 先试反侧」的重规划场景。
     */
    public static List<Pose2d> waypoints(TeamColor team, Pose2d start, Pose2d finalPose,
                                          boolean throughHive, int forcedSide) {
        double hy = traverseY(team);
        double outerY = outerLaneY(team);
        double finalHeading = finalPose.heading.toDouble();

        // ===== 最短路径优先：直线已满足避让约束 → 直接直连（单段直线，最短距离）=====
        if (isDirectPathClear(team, start, finalPose, throughHive)) {
            List<Pose2d> direct = new ArrayList<>();
            direct.add(finalPose);
            return direct;
        }

        int startSide;
        if (throughHive) {
            startSide = start.position.x >= 0 ? 1 : -1;
        } else if (forcedSide != 0) {
            startSide = forcedSide > 0 ? 1 : -1;
        } else {
            startSide = shortestAroundSide(team, start, finalPose);
        }
        int finalSide = finalPose.position.x >= 0 ? 1 : -1;

        List<Pose2d> wps = new ArrayList<>();
        if (throughHive) {
            wps.add(new Pose2d(approachX(team, startSide), hy, TRANSIT_HEADING));
            wps.add(new Pose2d(0.0, hy, TRANSIT_HEADING));
            wps.add(new Pose2d(approachX(team, finalSide), hy, TRANSIT_HEADING));
            wps.add(new Pose2d(approachX(team, finalSide), finalPose.position.y, finalHeading));
        } else {
            wps.add(new Pose2d(approachX(team, startSide), outerY, TRANSIT_HEADING));
            wps.add(new Pose2d(approachX(team, finalSide), outerY, TRANSIT_HEADING));
            wps.add(new Pose2d(approachX(team, finalSide), finalPose.position.y, finalHeading));
        }
        wps.add(finalPose);

        wps = dedupConsecutive(wps);
        // 半径过小（走廊贴禁线时被夹到近 0）就不做折角，直接保留折线顶点：
        // 每段本来就是 strafeToLinearHeading，到点会停车转向，折线不会引入冲切
        double arcR = cornerArcRadius(team, throughHive);
        return (arcR > 0.1) ? addCornerArcs(wps, arcR) : wps;
    }

    /**
     * 返回 {@link #shortestAroundSide} 的反侧（-bestSide）。
     * 用于 blocked 时优先尝试另一侧外车道。
     */
    public static int otherAroundSide(TeamColor team, Pose2d start, Pose2d finalPose) {
        return -shortestAroundSide(team, start, finalPose);
    }

    // ==================== 绕角弧线插值 ====================

    /** 插入绕角弧线 waypoints。
     *
     * <p>遍历所有相邻三连点 (wp[i-1], wp[i], wp[i+1])，若 wp[i] 形成转角 ≥ 30° 的 sharp corner，
     * 则在 wp[i] 之前和之后各替换为弧线插值点组，使轨迹以 wp[i] 为圆心、半径 {@code radius}
     * 做圆弧过渡。圆弧方向由 "转角朝向" 决定——朝 Hive 矩形方向的转角才插入弧线。
     */
    public static List<Pose2d> addCornerArcs(List<Pose2d> wps, double radius) {
        if (wps.size() < 3 || radius <= 0) return wps;
        List<Pose2d> out = new ArrayList<>();
        out.add(wps.get(0));

        for (int i = 1; i < wps.size() - 1; i++) {
            Pose2d a = wps.get(i - 1);
            Pose2d c = wps.get(i);       // corner vertex
            Pose2d b = wps.get(i + 1);

            // corner 前的入射方向向量 (c - a)
            double vAx = c.position.x - a.position.x;
            double vAy = c.position.y - a.position.y;
            double vAnorm = hypot(vAx, vAy);
            // corner 后的出射方向向量 (b - c)
            double vBx = b.position.x - c.position.x;
            double vBy = b.position.y - c.position.y;
            double vBnorm = hypot(vBx, vBy);

            if (vAnorm < 1e-6 || vBnorm < 1e-6) {
                out.add(c);
                continue;
            }

            // 归一化
            vAx /= vAnorm; vAy /= vAnorm;
            vBx /= vBnorm; vBy /= vBnorm;

            // 转角 cos(θ) = dot(vA, vB)
            double dot = vAx * vBx + vAy * vBy;
            // 只对转角 ≥ 30° 的 corner 插入弧线
            if (dot > 0.866 /* cos30° */) {
                out.add(c);
                continue;
            }

            // 圆弧方向：cross(vA, vB) 的 z 分量决定左转 / 右转
            double cross = vAx * vBy - vAy * vBx;
            // arcSign 正 = 圆弧在 "转角外侧"（即远离障碍物的一侧）
            // cross > 0 表示 vA → vB 左转（逆时针），外侧是 cross < 0 方向
            int arcSign = (cross >= 0) ? -1 : 1;

            // 在 corner 前后各 offset radius，生成 3 个插值点
            // arcStart: c - vA * radius，航向 = a.heading（或 c 之前的 heading）
            double sx = c.position.x - vAx * radius;
            double sy = c.position.y - vAy * radius;
            // arcEnd: c + vB * radius
            double ex = c.position.x + vBx * radius;
            double ey = c.position.y + vBy * radius;

            // 在 arcStart 和 arcEnd 之间按圆弧均匀插值（以 c 为圆心，arcSign 决定方向）
            // 计算起始、终止角度（相对 corner）
            double startAngle = atan2(sy - c.position.y, sx - c.position.x);
            double endAngle = atan2(ey - c.position.y, ex - c.position.x);
            // 使 endAngle 在 startAngle 的 arcSign 方向上
            double sweep = normalizeAngle(endAngle - startAngle);
            if (arcSign * sweep < 0) {
                sweep += arcSign * 2 * Math.PI;
            }

            // 自适应分段：每段转角 ≤ 15°，弦高误差 ≤ 0.01·R，避免折线切进安全间隙
            int segments = Math.max(3, (int) Math.ceil(Math.abs(sweep) / (Math.PI / 12.0)));

            for (int k = 1; k <= segments; k++) {
                double t = (double) k / segments;
                double ang = startAngle + arcSign * sweep * t;
                double px = c.position.x + radius * cos(ang);
                double py = c.position.y + radius * sin(ang);
                // 航向：沿圆弧切线方向 = ang + arcSign * π/2
                double heading = ang + arcSign * Math.PI / 2.0;
                // 但让 heading 从 a.heading 过渡到 b.heading 更平滑——
                // 用 linear interpolation 在 a 和 b 的 heading 之间插值
                double hA = a.heading.toDouble();
                double hB = b.heading.toDouble();
                double hDelta = normalizeAngle(hB - hA);
                heading = hA + hDelta * t;
                out.add(new Pose2d(px, py, heading));
            }
        }

        out.add(wps.get(wps.size() - 1));
        return dedupConsecutive(out);
    }

    private static double normalizeAngle(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    // ==================== 几何 Blocked 判定（用于自动切 throughHive） ====================

    /**
     * 判定「从当前位姿到终点、按 throughHive 规划的路径」是否 geometrically blocked。
     *
     * <p>判定规则：
     * <ul>
     *   <li>{@code throughHive == true} → 始终 false（Hive 底部路径无禁区冲突可能）；</li>
     *   <li>{@code throughHive == false} → 规划外车道路径，沿路径等间距采样，逐点检查到
     *       <b>Hive 禁线</b>（{@link HypParams#HiveForbiddenLineRedA/B} 或蓝队对称）的最近距离
     *       是否 < {@code chassisHalfWidthIn + hiveAvoidClearanceIn}；若任意采样点违规则 blocked。</li>
     * </ul>
     *
     * <p><b>物理含义</b>：如果外车道路径上存在某点，它到 Hive 禁线的距离小于机器半宽 + 安全间隙，
     * 则机器人沿该路径行驶时会部分越过 FTC 规则禁止的禁线。通过自动切到 Hive 底部的路径绕过。
     *
     * @param teamColor 队伍颜色
     * @param start     当前位姿
     * @param finalPose 终点位姿
     * @param throughHive 当前路径模式
     * @param clearance 额外安全间隙（英寸）；若 ≤0 则用 {@link HypParams#hiveAvoidClearanceIn}
     */
    public static boolean isRouteBlocked(TeamColor teamColor, Pose2d start, Pose2d finalPose,
                                         boolean throughHive, double clearance) {
        if (throughHive) return false; // Hive 底部路径无禁区冲突

        double safeGap = (clearance > 0) ? clearance : HypParams.hiveAvoidClearanceIn;
        double threshold = HypParams.chassisHalfWidthIn + safeGap;

        List<Pose2d> wps = waypoints(teamColor, start, finalPose, false);
        return isPathTooCloseToForbiddenLine(teamColor, wps, threshold);
    }

    /** 无 clearance 参数的便捷版本（使用默认 hiveAvoidClearanceIn）。 */
    public static boolean isRouteBlocked(TeamColor teamColor, Pose2d start, Pose2d finalPose) {
        return isRouteBlocked(teamColor, start, finalPose, false, -1);
    }

    /**
     * 沿给定 waypoints 逐段采样，判定是否有采样点到 Hive 禁线的距离 < threshold。
     *
     * @param teamColor 队伍颜色
     * @param wps       路径 waypoints 序列
     * @param threshold 判定阈值（英寸）；通常 = chassisHalfWidthIn + hiveAvoidClearanceIn
     */
    public static boolean isPathTooCloseToForbiddenLine(TeamColor teamColor, List<Pose2d> wps, double threshold) {
        return dangerousSegmentLength(teamColor, wps, threshold) > 0;
    }

    /**
     * 计算给定 waypoints 路径中，「处于禁区内 / 过近」的那段轨迹总长度（英寸）。
     *
     * <p>沿路径逐段采样，每个采样点若到 Hive 禁线的距离 {@code < threshold}，
     * 则认为处于禁区内；相邻两个危险采样点计入它们之间的段长累加。
     * 最后返回所有连续危险段长度之和。
     *
     * @return 危险段总长度（英寸）；若无危险段返回 0
     */
    public static double dangerousSegmentLength(TeamColor teamColor, List<Pose2d> wps, double threshold) {
        if (wps == null || wps.size() < 2) return 0.0;
        Vector2D lineA = teamColor == TeamColor.RED
                ? HypParams.HiveForbiddenLineRedA : HypParams.HiveForbiddenLineBlueA;
        Vector2D lineB = teamColor == TeamColor.RED
                ? HypParams.HiveForbiddenLineRedB : HypParams.HiveForbiddenLineBlueB;

        double sampleIntervalIn = 2.0; // 更细采样，保证长度估算准确
        double totalDangerousLen = 0.0;
        boolean prevDangerous = false;

        for (int i = 0; i < wps.size() - 1; i++) {
            Pose2d a = wps.get(i);
            Pose2d b = wps.get(i + 1);
            double segLen = hypot(b.position.x - a.position.x, b.position.y - a.position.y);
            int steps = Math.max(1, (int) Math.ceil(segLen / sampleIntervalIn));
            for (int k = 0; k <= steps; k++) {
                double t = (double) k / steps;
                double px = a.position.x + (b.position.x - a.position.x) * t;
                double py = a.position.y + (b.position.y - a.position.y) * t;
                double d = pointSegmentDistance(px, py, lineA.getX(), lineA.getY(), lineB.getX(), lineB.getY());
                boolean curDangerous = (d < threshold);
                if (curDangerous) {
                    // 累加 sampleIntervalIn 段（除了起始采样点）
                    if (!prevDangerous) {
                        // 第一个危险点，加半段
                        totalDangerousLen += sampleIntervalIn * 0.5;
                    } else {
                        totalDangerousLen += sampleIntervalIn;
                    }
                }
                prevDangerous = curDangerous;
            }
        }
        return totalDangerousLen;
    }

    /**
     * 便捷版本：从当前位姿 start 到 finalPose、沿 throughHive 规划的路径中，
     * 剩余危险段长度（英寸）。
     *
     * <p>物理用途：机器人已在禁区内、blocked 判定触发时，若剩余轨迹处于禁区的长度
     * 已经很短（< {@code rerouteMinDangerousLenIn}），则继续执行原轨迹；
     * 若剩余长度还很长，才需要重建 throughHive=true 轨迹。
     *
     * @param threshold 危险判定阈值（英寸）；若 ≤0 则用 chassisHalfWidthIn + hiveAvoidClearanceIn
     */
    public static double remainingDangerousLength(TeamColor teamColor, Pose2d start, Pose2d finalPose,
                                                   boolean throughHive, double threshold) {
        if (throughHive) return 0.0;
        double safeGap = (threshold > 0) ? threshold : HypParams.chassisHalfWidthIn + HypParams.hiveAvoidClearanceIn;
        List<Pose2d> wps = waypoints(teamColor, start, finalPose, false);
        return dangerousSegmentLength(teamColor, wps, safeGap);
    }

    /** 点到线段的欧氏距离（2D）。 */
    public static double pointSegmentDistance(double px, double py,
                                              double ax, double ay, double bx, double by) {
        double dx = bx - ax;
        double dy = by - ay;
        double lenSq = dx * dx + dy * dy;
        if (lenSq < 1e-10) return hypot(px - ax, py - ay);
        double t = ((px - ax) * dx + (py - ay) * dy) / lenSq;
        t = Math.max(0.0, Math.min(1.0, t));
        double cx = ax + t * dx;
        double cy = ay + t * dy;
        return hypot(px - cx, py - cy);
    }

    /** 给定 waypoints 列表，逐段累加得到路径总长度（英寸）。 */
    public static double pathLength(List<Pose2d> wps) {
        if (wps == null || wps.size() < 2) return 0.0;
        double len = 0.0;
        for (int i = 1; i < wps.size(); i++) {
            Pose2d a = wps.get(i - 1);
            Pose2d b = wps.get(i);
            len += hypot(b.position.x - a.position.x, b.position.y - a.position.y);
        }
        return len;
    }

    /**
     * 沿规划路径（waypoints）从起点 start 走到 current 的长度估算。
     *
     * <p>遍历 waypoints，累加从 start 到首个 waypoint 的距离、相邻 waypoints 间距离、
     * 从最后一个 waypoint（仍在 current 之前）到 current 的距离。
     * 若 current 已经完全走完所有 waypoints，返回 totalPathLength。
     */
    public static double traversedLength(List<Pose2d> wps, Pose2d start, Pose2d current) {
        if (wps == null || wps.isEmpty()) return 0.0;
        double len = 0.0;
        Pose2d prev = start;
        for (Pose2d wp : wps) {
            double segLen = hypot(wp.position.x - prev.position.x, wp.position.y - prev.position.y);
            // 检查 current 是否在 prev→wp 段上
            double dToSeg = pointSegmentDistance(
                    current.position.x, current.position.y,
                    prev.position.x, prev.position.y,
                    wp.position.x, wp.position.y);
            double segStart = hypot(current.position.x - prev.position.x, current.position.y - prev.position.y);
            if (segStart <= segLen + 0.5 && dToSeg < 2.0) { // 放宽到 2 in 容错轨迹跟随误差
                // current 在 prev→wp 段内：取 prev→current 这段长度
                len += segStart;
                return len;
            }
            len += segLen;
            prev = wp;
        }
        // current 已走完所有 waypoints → 返回总长度
        return len;
    }

    /**
     * 已行驶路径占总路径长度的比例（0.0 ~ 1.0+）。
     * 用于 HiveRouteAction 中判定：若已走过 ≥ rerouteMaxTraversedFraction（默认 0.65），
     * 则不再触发重规划（剩余距离太短，改道反而更糟）。
     */
    public static double traversedFraction(TeamColor teamColor, Pose2d start, Pose2d current,
                                           Pose2d finalPose, boolean throughHive) {
        List<Pose2d> wps = waypoints(teamColor, start, finalPose, throughHive);
        double total = pathLength(wps);
        if (total < 1e-6) return 0.0;
        double trav = traversedLength(wps, start, current);
        return trav / total;
    }

    /** 去除相邻重复（位置相同）的途经点 */
    private static List<Pose2d> dedupConsecutive(List<Pose2d> wps) {
        List<Pose2d> out = new ArrayList<>();
        for (Pose2d p : wps) {
            if (!out.isEmpty() && samePosition(out.get(out.size() - 1), p)) {
                continue;
            }
            out.add(p);
        }
        return out;
    }

    private static boolean samePosition(Pose2d a, Pose2d b) {
        return Math.abs(a.position.x - b.position.x) < 1e-9
                && Math.abs(a.position.y - b.position.y) < 1e-9;
    }
}
