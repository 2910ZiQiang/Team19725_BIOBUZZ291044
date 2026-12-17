package org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ChassisGeometry;
import org.firstinspires.ftc.teamcode.utility.EatPointTracker;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.utility.HiveRoutePlanner;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

import java.util.List;
import java.util.function.Predicate;

/**
 * 「经 Hive 正下方 / 绕开 Hive」两类移动 Action 的抽象基类。
 *
 * <p>构造时以当前融合位姿为起点，用 {@link HiveRoutePlanner#waypoints} 生成中转途经点，
 * 再用一段 RoadRunner 轨迹（逐点 {@code strafeToLinearHeading}）依次经过各途经点与终点。
 *
 * <p><b>定位来源</b>：起点取自 {@link RobotPosition#getPose2d()}（{@code AdaptiveEKFLocalizer}
 * 融合位姿），轨迹跟随过程中由同一融合定位器推进。
 *
 * <p><b>轨迹在构造时刻固化</b>：应在入队前、机器人位置基本确定后再创建子类实例。
 *
 * <p>子类只需提供三个要素：队伍颜色、是否从 Hive 正下方通过、终点位姿；
 * 可选覆写 {@link #onComplete()} 在轨迹结束时更新共享状态（如
 * {@link EatPointTracker#markVisited(int)}）。
 */
@Config
public abstract class HiveRouteAction implements Action {

    /** 取球点 / 发射区域序号：第一个 */
    public static final int FIRST = 1;
    /** 取球点 / 发射区域序号：第二个 */
    public static final int SECOND = 2;

    /**
     * 提前放下铲子的提前量 (ms)：按剩余距离与线速度估算的 ETA 小于该值时
     * 立即下发 {@link Sweeper#setShovelDown()}，保证到达取球点时铲子已到位。
     */
    public static long shovelLeadMs = 1000;

    private final TeamColor teamColor;
    private boolean throughHive;   // 允许在运行时被改道逻辑翻转
    private final Pose2d startPose;   // 构造时起点，用于 traversedFraction 计算
    private final Pose2d finalPose;
    private Action trajectoryAction;   // 非 final —— 改道时重建
    /** 目标发射区域序号；0 表示本 Action 不是「前往发射区域」类 */
    private final int routeTargetAreaIndex;

    /** 集球器；为 {@code null} 时本 Action 只负责移动，不提前放铲 */
    private final Sweeper sweeper;

    /** 保证「放下铲子」只下发一次 */
    private boolean shovelDropped = false;

    private boolean completed = false;
    /** 是否已经因 "route blocked" 切换过任何替代路线（先试反侧，失败再 throughHive） */
    private boolean rerouted = false;
    /** 是否已尝试过反侧外车道且仍然 blocked（反侧也不行 → 才走 throughHive） */
    private boolean triedOppositeSide = false;

    /** 几何 blocked 判定缓存：每 {@code blockedCheckIntervalMs} 毫秒才重算一次 waypoints（昂贵） */
    public static long blockedCheckIntervalMs = 100;
    private long lastBlockedCheckMs = 0;
    private boolean lastComputeBlocked = false;
    private double lastDangerousLen = 0;
    private double lastTravFrac = 0;

    /**
     * 运行时 route 被堵塞判定谓词。若返回 {@code true} 且当前 {@code throughHive=false}，
     * 则自动改道：从当前位姿重新规划一条 {@code throughHive=true} 的路径到 {@code finalPose}。
     *
     * <p><b>默认值</b>（几何判定，无需传感器）：调用
     * {@link HiveRoutePlanner#isRouteBlocked(TeamColor, Pose2d, Pose2d)}
     * 检查外车道路径上任意点到 Hive 禁线的距离是否
     * < ({@code chassisHalfWidthIn + hiveAvoidClearanceIn})。
     * 若几何判定返回 true，说明沿外车道行驶会部分越过 FTC 规则禁止的禁线 → 自动切 Hive 底部。
     *
     * <p>需要扩展（如接入 distance sensor / teammate pose tracker）时可在
     * OpMode / Processor 初始化处覆盖此字段。
     *
     * <p><b>判定时机</b>：在 {@link #run} 每帧执行，轨迹运行中若被堵立即重建轨迹。
     */
    public static volatile boolean useGeometryBlockedCheck = true;

    /**
     * 触发 reroute 所需的「禁区内路径安全阈值」（英寸）。
     *
     * <p>几何判定：从当前位姿到终点的外车道路径中，处于禁区内（到 Hive 禁线距离
     * {@code < chassisHalfWidthIn + hiveAvoidClearanceIn}）的段长度是否 {@code >} 本阈值。
     *
     * <ul>
     *   <li>{@code dangerousLen > threshold} → 认为规划路径在禁区内的穿越段过长，
     *       触发重规划（先试反侧外车道，还不行才 throughHive）；</li>
     *   <li>{@code dangerousLen <= threshold} → 认为禁区穿越段在安全阈值内，
     *       继续执行原轨迹，**不触发重规划**。</li>
     * </ul>
     *
     * <p>默认 6.0 in ≈ 15 cm（约 0.7 个底盘半长），短于这个距离机器可以通过
     * 调整姿态而无需完全改道。Dashboard 可实时调（类已 @Config）。
     */
    public static double rerouteMinDangerousLenIn = 6.0;

    /**
     * 触发 reroute 所需的「已行驶路径占比」上限（0.0 ~ 1.0）。
     *
     * <p>若 blocked 判定通过（禁区穿越段长度 > {@link #rerouteMinDangerousLenIn}），
     * 但当前已沿规划路径走过的比例 {@code >=} 本阈值 →
     * 认为剩余距离太短，改道在运动学上不划算，**不触发重规划**。
     *
     * <p>默认 0.65（已走 65%）：剩余 35% 路径太短，不值得为了剩余这段禁区穿越而改道。
     * Dashboard 可实时调（类已 @Config）。
     */
    public static double rerouteMaxTraversedFraction = 0.65;

    private boolean computeBlocked(Pose2d current) {
        if (blockedRoutePredicate != null && blockedRoutePredicate.test(current)) return true;
        if (useGeometryBlockedCheck) {
            return HiveRoutePlanner.isRouteBlocked(teamColor, current, finalPose, false, -1);
        }
        return false;
    }

    public static volatile Predicate<Pose2d> blockedRoutePredicate = pose -> false;

    /**
     * @param teamColor  队伍颜色
     * @param throughHive true=从 Hive 正下方通过；false=绕开 Hive
     * @param finalPose  终点位姿（含目标航向）
     */
    protected HiveRouteAction(TeamColor teamColor, boolean throughHive, Pose2d finalPose) {
        this(teamColor, throughHive, finalPose, null, null);
    }

    /**
     * @param teamColor  队伍颜色
     * @param throughHive true=从 Hive 正下方通过；false=绕开 Hive
     * @param finalPose  终点位姿（含目标航向）
     * @param sweeper    集球器；到达终点前 {@link #shovelLeadMs} 自动放下铲子，可为 null
     */
    protected HiveRouteAction(TeamColor teamColor, boolean throughHive, Pose2d finalPose,
                              Sweeper sweeper) {
        this(teamColor, throughHive, finalPose, sweeper, null);
    }

    /**
     * 前往发射区域的构造方式：在路径的两个三等分点处插入「车头面向最近 Hive 端点」的检查点，
     * 并在每个检查点用实时球门判断是否在抬升侧，必要时改道去另一个发射区域
     * （见 {@link ShootAreaApproachAction}）。
     *
     * @param teamColor       队伍颜色
     * @param throughHive     true=从 Hive 正下方通过；false=绕开 Hive
     * @param finalPose       终点位姿（含目标航向）
     * @param targetAreaIndex 目标发射区域序号（{@link #FIRST} / {@link #SECOND}）
     * @param sweeper         集球器，可为 null
     */
    protected HiveRouteAction(TeamColor teamColor, boolean throughHive, Pose2d finalPose,
                              int targetAreaIndex, Sweeper sweeper) {
        this(teamColor, throughHive, finalPose, sweeper, Integer.valueOf(targetAreaIndex));
    }

    /**
     * @param targetAreaIndex 为 null 时采用传统「单段轨迹直达终点」；
     *                        非 null 时交由 {@link ShootAreaApproachAction} 执行带检查点的三段行驶
     */
    private HiveRouteAction(TeamColor teamColor, boolean throughHive, Pose2d finalPose,
                            Sweeper sweeper, Integer targetAreaIndex) {
        this.teamColor = teamColor;
        this.throughHive = throughHive;
        this.finalPose = finalPose;
        this.sweeper = sweeper;
        this.routeTargetAreaIndex = (targetAreaIndex == null) ? 0 : targetAreaIndex;

        MecanumDrive drive = RobotPosition.getInstance().getDrive();
        Pose2d start = RobotPosition.getInstance().getPose2d();
        this.startPose = start;
        List<Pose2d> waypoints = HiveRoutePlanner.waypoints(teamColor, start, finalPose, throughHive);

        if (targetAreaIndex != null) {
            // 前往发射区域：三段行驶 + 三等分点面向 Hive 的检查点 + 抬升侧判定 / 改道
            this.trajectoryAction = new ShootAreaApproachAction(
                    teamColor, start, waypoints, targetAreaIndex, throughHive);
            return;
        }

        // 末速度 = 底盘最大移速（PARAMS.maxWheelVel），使轨迹以最快速度结束，
        // 便于与后续动作（如 AutoAimAction）衔接时减少停车损失。
        TrajectoryActionBuilder builder = drive.actionBuilder(start, MecanumDrive.PARAMS.maxWheelVel);
        for (Pose2d wp : waypoints) {
            builder = builder.strafeToLinearHeading(wp.position, wp.heading.toDouble());
        }
        this.trajectoryAction = builder.build();
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        packet.put("HiveRoute", throughHive ? "via Hive" : "avoid Hive");
        packet.put("HiveRoute final x", finalPose.position.x);
        packet.put("HiveRoute final y", finalPose.position.y);
        packet.put("HiveRoute final heading(deg)", Math.toDegrees(finalPose.heading.toDouble()));

        // === 运行时 route blocked → 自动改道 ===
        // 三重门槛（按用户指定优先级）：
        //   ① traversedFraction >= rerouteMaxTraversedFraction → 已走太长，不改道
        //   ② dangerousLen <= rerouteMinDangerousLenIn → 禁区穿越段短，不改道
        //   ③ 先试反侧外车道；反侧也 blocked 才 throughHive=true
        if (!rerouted && !throughHive) {
            Pose2d current = RobotPosition.getInstance().getPose2d();

            // 缓存 blocked 判定结果，每 blockedCheckIntervalMs ms 才重算一次（waypoints 规划昂贵）
            long now = System.currentTimeMillis();
            if (now - lastBlockedCheckMs >= blockedCheckIntervalMs) {
                lastBlockedCheckMs = now;
                lastComputeBlocked = computeBlocked(current);
                if (lastComputeBlocked) {
                    lastTravFrac = HiveRoutePlanner.traversedFraction(
                            teamColor, startPose, current, finalPose, false);
                    lastDangerousLen = HiveRoutePlanner.remainingDangerousLength(
                            teamColor, current, finalPose, false, -1);
                }
            }

            if (lastComputeBlocked) {
                double travFrac = lastTravFrac;
                double dangerousLen = lastDangerousLen;
                packet.put("HiveRoute travFrac", Math.round(travFrac * 100) / 100.0);
                packet.put("HiveRoute rerouteMaxFrac", rerouteMaxTraversedFraction);
                packet.put("HiveRoute dangerousLen(in)", Math.round(dangerousLen * 10) / 10.0);
                packet.put("HiveRoute rerouteMin(in)", rerouteMinDangerousLenIn);

                // 门槛 ①：已行驶占比 ≥ 阈值 → 剩余距离太短，改道不划算
                if (travFrac >= rerouteMaxTraversedFraction) {
                    packet.put("HiveRoute", "BLOCKED but continue (travFrac="
                            + Math.round(travFrac * 100) + "%)");
                    rerouted = true;
                } else if (dangerousLen < rerouteMinDangerousLenIn) {
                    // 门槛 ②：禁区穿越段长度 ≤ 安全阈值 → 不改道
                    packet.put("HiveRoute", "BLOCKED but continue (dangerousLen="
                            + Math.round(dangerousLen * 10) / 10.0 + " in)");
                    rerouted = true;
                } else if (!triedOppositeSide) {
                    // 门槛 ③：先试反侧外车道
                    int oppSide = HiveRoutePlanner.otherAroundSide(teamColor, current, finalPose);
                    List<Pose2d> oppWps = HiveRoutePlanner.waypoints(teamColor, current, finalPose, false, oppSide);
                    double threshold = HypParams.chassisHalfWidthIn + HypParams.hiveAvoidClearanceIn;
                    boolean oppBlocked = HiveRoutePlanner.isPathTooCloseToForbiddenLine(
                            teamColor, oppWps, threshold);
                    if (!oppBlocked) {
                        rebuildTrajectory(oppWps, current, packet);
                        rerouted = true;
                        packet.put("HiveRoute", "BLOCKED → other side");
                        packet.put("HiveRoute reroute", "otherSide");
                    } else {
                        triedOppositeSide = true;
                        switchToThroughHive(current, packet);
                    }
                } else {
                    switchToThroughHive(current, packet);
                }
            }
        }

        // 到达终点前 shovelLeadMs 放下铲子，避免到位后才动作、错过吸球时间
        if (sweeper != null && !shovelDropped && shovelDue(finalPose)) {
            sweeper.setShovelDown();
            sweeper.update();
            shovelDropped = true;
            packet.put("HiveRoute shovel", "Down");
        }

        boolean running = trajectoryAction.run(packet);
        if (!running && !completed) {
            completed = true;
            onComplete();
        }
        return running;
    }

    /**
     * 将当前轨迹重建为 throughHive=true：
     * 从当前融合位姿重新规划一条经 Hive 底部的路径到 finalPose。
     *
     * <p>Road Runner Trajectory 是不可变的，因此重建时以当前 pose 为起点。
     * 中间可能有约 5~10 ms 的短时停车（取决于轨迹构建耗时）。
     */
    private void switchToThroughHive(Pose2d current, TelemetryPacket packet) {
        rerouted = true;
        throughHive = true;
        List<Pose2d> wps = HiveRoutePlanner.waypoints(teamColor, current, finalPose, true);
        rebuildTrajectory(wps, current, packet);
        packet.put("HiveRoute", "BLOCKED → via Hive");
        packet.put("HiveRoute reroute", "throughHive");
    }

    /** 通用轨迹重建：从 current pose 按 waypoints 重新构建 Road Runner TrajectoryAction。 */
    private void rebuildTrajectory(List<Pose2d> wps, Pose2d current, TelemetryPacket packet) {
        MecanumDrive drive = RobotPosition.getInstance().getDrive();
        TrajectoryActionBuilder builder = drive.actionBuilder(current, MecanumDrive.PARAMS.maxWheelVel);
        for (Pose2d wp : wps) {
            builder = builder.strafeToLinearHeading(wp.position, wp.heading.toDouble());
        }
        this.trajectoryAction = builder.build();
    }

    /**
     * 是否已到「提前放下铲子」的时机：用剩余直线距离与当前线速度估算 ETA，
     * 当 ETA ≤ {@link #shovelLeadMs} 时返回 {@code true}。
     *
     * <p>线速度过小时（起步 / 拥堵）以 {@code maxWheelVel / 2} 兜底，
     * 避免静止时把 ETA 估得过长而迟迟不放铲。
     *
     * @param finalPose 终点（底盘中心）位姿
     */
    public static boolean shovelDue(Pose2d finalPose) {
        RobotPosition rp = RobotPosition.getInstance();
        double remaining = rp.getPose2d().position.minus(finalPose.position).norm();
        double speed = rp.getDrive().getLastVelocity().linearVel.norm();
        double v = Math.max(speed, MecanumDrive.PARAMS.maxWheelVel * 0.5);
        return remaining / v <= shovelLeadMs / 1000.0;
    }

    /** 轨迹正常结束（非中断）时的回调；子类可在此更新共享状态。 */
    protected void onComplete() {
    }

    /** @return 本 Action 的终点位姿 */
    public Pose2d finalPose() {
        return finalPose;
    }

    /** @return 本 Action 是否从 Hive 正下方通过 */
    public boolean throughHive() {
        return throughHive;
    }

    /** @return 本 Action 的队伍颜色 */
    public TeamColor teamColor() {
        return teamColor;
    }

    /** @return 目标发射区域序号（{@link #FIRST} / {@link #SECOND}）；0 表示不是「前往发射区域」类 */
    public int routeTargetAreaIndex() {
        return routeTargetAreaIndex;
    }

    // ==================== 子类共用的目标位姿计算 ====================

    /**
     * 「此前未到达过的取球点」的底盘中心目标位姿。
     *
     * <p>用 {@link EatPointTracker#nearestUnvisitedIndex} 选出未访问取球点，
     * 再由 {@link ChassisGeometry#centerPoseFromIntakeTarget} 反推使前端 intake 恰好
     * 抵达该取球点、车头面朝取球点的底盘中心位姿。
     */
    protected static Pose2d unvisitedEatPointTargetPose(TeamColor teamColor) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        int index = EatPointTracker.nearestUnvisitedIndex(teamColor, current.position.x, current.position.y);
        Vector2D point = EatPointTracker.eatPoint(teamColor, index);
        return ChassisGeometry.centerPoseFromShovelFrontTarget(
                point.getX(), point.getY(), current.position.x, current.position.y);
    }

    /** 与 {@link #unvisitedEatPointTargetPose} 选中的取球点序号。 */
    protected static int unvisitedEatPointIndex(TeamColor teamColor) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        return EatPointTracker.nearestUnvisitedIndex(teamColor, current.position.x, current.position.y);
    }

    /** 按队伍颜色与序号取发射区域。 */
    protected static ConvexPolygon shootArea(TeamColor teamColor, int areaIndex) {
        boolean red = (teamColor == TeamColor.RED);
        if (areaIndex == FIRST) {
            return red ? HypParams.ShootFirstAreaRed : HypParams.ShootFirstAreaBlue;
        }
        return red ? HypParams.ShootSecondAreaRed : HypParams.ShootSecondAreaBlue;
    }

    /** 按当前位姿自动判断机器人所在的发射区域序号（返回 {@link #FIRST} 或 {@link #SECOND}）。 */
    protected static int currentShootAreaIndex(TeamColor teamColor) {
        ConvexPolygon first = shootArea(teamColor, FIRST);
        ConvexPolygon second = shootArea(teamColor, SECOND);
        Pose2d current = RobotPosition.getInstance().getPose2d();
        boolean inFirst = first.Contains(current.position.x, current.position.y);
        boolean inSecond = second.Contains(current.position.x, current.position.y);
        if (inFirst && !inSecond) {
            return FIRST;
        }
        if (inSecond && !inFirst) {
            return SECOND;
        }
        double d1 = first.NearestVectorFrom(current.position.x, current.position.y).getDistance();
        double d2 = second.NearestVectorFrom(current.position.x, current.position.y).getDistance();
        return (d1 <= d2) ? FIRST : SECOND;
    }

    /** 「另一个发射区域」的序号。 */
    protected static int otherShootAreaIndex(TeamColor teamColor) {
        return (currentShootAreaIndex(teamColor) == FIRST) ? SECOND : FIRST;
    }

    /**
     * 「另一个发射区域」内距离机器人最近的点，航向指向调用方指定的单个球门
     * （与 {@code Chassis#aimOmega} 同一公式，精确瞄准由后续 {@link AutoAimAction} 完成）。
     *
     * @param teamColor 队伍颜色
     * @param goal      预瞄准的单个球门目标点（与手动瞄准传入 Chassis 的目标点一致）
     */
    protected static Pose2d otherShootAreaTargetPose(TeamColor teamColor, Pose2d goal) {
        int otherIndex = otherShootAreaIndex(teamColor);
        ConvexPolygon area = shootArea(teamColor, otherIndex);
        Pose2d current = RobotPosition.getInstance().getPose2d();
        Vector2D nearest = area.NearestVectorFrom(current.position.x, current.position.y);
        double x = current.position.x + nearest.getX();
        double y = current.position.y + nearest.getY();
        double heading = Math.atan2(goal.position.y - y, goal.position.x - x);
        return new Pose2d(x, y, heading);
    }
}
