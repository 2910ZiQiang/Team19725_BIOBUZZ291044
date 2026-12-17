package org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.utility.HiveRoutePlanner;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

import java.util.ArrayList;
import java.util.List;

/**
 * 停靠区域停靠 Action：
 * 自动阶段结束前 {@link HypParams#PARK_TIME_THRESHOLD_MS}（默认 3 s），选择离机器人
 * 最近的停靠区域（矩形），规划最短路径并把机器人开进去使<b>1/3 底盘</b>位于区域内。
 *
 * <p><b>停靠区域</b>：红蓝各两个矩形，定义在 {@link HypParams#ParkZone1Red} ~
 * {@link HypParams#ParkZone2Blue}。红方位于场地底部 y ∈ [-72, -60]，
 * 蓝方为其中心对称 y ∈ [60, 72]。
 *
 * <p><b>1/3 底盘进入约束</b>：由区域前沿向区域内推进
 * {@code L - 2L/3 = L/3}（L 为底盘半长），即机器人中心在区域前沿之外 L/3 处。
 * 底盘实际进入长度 = L + L/3 = 2L/3 = 1/3 全底盘。
 *
 * <p><b>最短路径选择</b>：若两个区域都启用（{@link #useSecondParkZone}=true），
 * 同时计算两个目标位姿的欧氏距离，取近者。
 *
 * <p><b>等待语义</b>：未到 T-3s 时保持电机停止并返回 {@code true}，
 * 因此既可作为队列最后一个元素提前入队，也可在 T-3s 时由 OpMode 直接投递。
 */
@Config
public class ParkInZoneAction implements Action {

    private static final String TAG = "ParkInZone";

    /** 是否启用第二停靠区域。true 时同时比较两个区域并选近者；false 时只用 Zone 1。 */
    public static boolean useSecondParkZone = true;

    private final MecanumDrive drive;
    private final TeamColor teamColor;
    private final ElapsedTime matchTime;
    private final long durationMs;
    private final long leadTimeMs;

    private boolean evaluated = false;
    private boolean done = false;
    private Action trajectoryAction;
    /** 本局停靠目标位姿（底盘中心） */
    private Pose2d parkPose;
    /** 选中的区域编号（1 / 2），仅当 useSecondParkZone 生效时 */
    private int selectedZone = 0;

    public ParkInZoneAction(MecanumDrive drive, TeamColor teamColor,
                            ElapsedTime matchTime, long durationMs, long leadTimeMs) {
        this.drive = drive;
        this.teamColor = teamColor;
        this.matchTime = matchTime;
        this.durationMs = durationMs;
        this.leadTimeMs = leadTimeMs;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        if (done) return false;

        long remainingMs = durationMs - (long) matchTime.milliseconds();

        // --- 未到 T-3s：原地等待 ---
        if (!evaluated && remainingMs > leadTimeMs) {
            stopDrive();
            packet.put(TAG, "waiting until T-" + (leadTimeMs / 1000) + "s");
            packet.put(TAG + " remaining(ms)", remainingMs);
            return true;
        }

        // --- T-3s 首次进入：评估并构建轨迹 ---
        if (!evaluated) {
            evaluated = true;
            Pose2d current = RobotPosition.getInstance().getPose2d();

            List<ConvexPolygon> zones = getZones();
            List<Integer> zoneIndices = new ArrayList<>();
            List<Pose2d> candidates = new ArrayList<>();

            for (int i = 0; i < zones.size(); i++) {
                Pose2d target = computeTargetPose(zones.get(i), teamColor);
                if (target != null) {
                    zoneIndices.add(i + 1);
                    candidates.add(target);
                }
            }

            if (candidates.isEmpty()) {
                // 兜底：原地停车
                RobotLog.ee(TAG, "No parking zones resolved, stopping in place");
                parkPose = current;
                selectedZone = 0;
                stopDrive();
                done = true;
                packet.put(TAG, "no zones -> stop");
                return false;
            }

            // 选近者
            double bestDist = Double.POSITIVE_INFINITY;
            int bestIdx = 0;
            for (int i = 0; i < candidates.size(); i++) {
                com.acmerobotics.roadrunner.Vector2d target = candidates.get(i).position;
                double dx = current.position.x - target.x;
                double dy = current.position.y - target.y;
                double d = Math.sqrt(dx * dx + dy * dy);
                if (d < bestDist) {
                    bestDist = d;
                    bestIdx = i;
                }
            }
            parkPose = candidates.get(bestIdx);
            selectedZone = zoneIndices.get(bestIdx);

            RobotLog.ii(TAG, "T-3s: pose=" + current
                    + " zone=" + selectedZone
                    + " parkPose=" + parkPose);

            // 沿 Hive 途经点规划（绕开模式），避免停靠途中直线压到 Hive 禁线
            TrajectoryActionBuilder builder = drive.actionBuilder(current);
            for (Pose2d wp : HiveRoutePlanner.waypoints(teamColor, current, parkPose, false)) {
                builder = builder.strafeToLinearHeading(wp.position, wp.heading.toDouble());
            }
            trajectoryAction = builder.build();
        }

        packet.put(TAG, "driving to zone " + selectedZone);
        packet.put(TAG + " park x", parkPose.position.x);
        packet.put(TAG + " park y", parkPose.position.y);
        packet.put(TAG + " park heading(deg)", Math.toDegrees(parkPose.heading.toDouble()));
        packet.put(TAG + " zone", selectedZone);

        boolean running = trajectoryAction.run(packet);
        if (!running) {
            stopDrive();
            done = true;
        }
        return running;
    }

    /**
     * 获取当前队伍启用的停靠区域列表。
     */
    private List<ConvexPolygon> getZones() {
        List<ConvexPolygon> zones = new ArrayList<>();
        boolean isRed = (teamColor == TeamColor.RED);
        zones.add(isRed ? HypParams.ParkZone1Red : HypParams.ParkZone1Blue);
        if (useSecondParkZone) {
            zones.add(isRed ? HypParams.ParkZone2Red : HypParams.ParkZone2Blue);
        }
        return zones;
    }

    /**
     * 由矩形区域求"1/3 底盘进入"的目标停靠中心位姿。
     *
     * <p>矩形假设：红方区域在场地底部（机器人从 y > zoneTop 侧靠近，heading = -π/2）；
     * 蓝方区域在场地顶部（机器人从 y < zoneBottom 侧靠近，heading = +π/2）。
     *
     * <p>目标中心 y = 区域前沿 + L * (1 - 2*PARK_ENTER_RATIO) = zoneFront + L/3。
     * 此时底盘前沿进入区域长度 = L + (zoneFront - centerY) = L + L/3 = 2L/3 = 1/3 全底盘。
     */
    public static Pose2d computeTargetPose(ConvexPolygon zone, TeamColor teamColor) {
        Vector2D[] verts = zone.getVertices();
        if (verts == null || verts.length == 0) return null;

        double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        for (Vector2D v : verts) {
            minX = Math.min(minX, v.getX());
            maxX = Math.max(maxX, v.getX());
            minY = Math.min(minY, v.getY());
            maxY = Math.max(maxY, v.getY());
        }

        double cx = (minX + maxX) / 2.0;
        double L = HypParams.chassisHalfLengthIn;
        double enterFrac = 1.0 - 2.0 * HypParams.PARK_ENTER_RATIO;  // = 1/3

        double cy;
        double heading;
        if (teamColor == TeamColor.RED) {
            // 红方：区域在底部，机器人从 +y 侧靠近，heading = -π/2
            // 区域前沿（靠近机器人的一边）= maxY，目标中心 = zoneTop + L/3
            double zoneTop = maxY;
            cy = zoneTop + L * enterFrac;
            heading = -Math.PI / 2.0;
        } else {
            // 蓝方：区域在顶部，机器人从 -y 侧靠近，heading = +π/2
            // 区域前沿（靠近机器人的一边）= minY，目标中心 = zoneBottom - L/3
            double zoneBottom = minY;
            cy = zoneBottom - L * enterFrac;
            heading = Math.PI / 2.0;
        }
        return new Pose2d(cx, cy, heading);
    }

    /** 选中的停靠区域编号（1 / 2 / 0=未启用）。 */
    public int selectedZone() {
        return selectedZone;
    }

    /** 本局停靠目标中心位姿（T-3s 后才有意义）。 */
    public Pose2d parkPose() {
        return parkPose;
    }

    private void stopDrive() {
        drive.setDrivePowers(new com.acmerobotics.roadrunner.PoseVelocity2d(
                new com.acmerobotics.roadrunner.Vector2d(0, 0), 0));
    }
}
