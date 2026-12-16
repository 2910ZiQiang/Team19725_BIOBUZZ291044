package org.firstinspires.ftc.teamcode.Auto.AutoRoutine;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

import java.util.ArrayList;
import java.util.List;

/**
 * 样线路径移动 Action：从当前位姿沿 RoadRunner {@code splineTo} 样线依次经过
 * 所有途经点，最后到达终点。
 *
 * <p>与 {@link org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineMoveAction} 的区别：
 * 本类使用 {@code splineTo} 生成平滑曲率连续的样线，而 {@code RoutineMoveAction}
 * 用 {@code strafeToLinearHeading} 生成折线 + 原地转向的分段轨迹。
 *
 * <p>可选传入 {@link Sweeper}：到达终点前按剩余 ETA 提前放下铲子，
 * 行为与 {@code RoutineMoveAction} 完全一致。
 */
public class SplineMoveAction implements Action {

    private final Action trajectoryAction;
    private final Pose2d finalPose;
    private final Sweeper sweeper;
    private final long shovelLeadMs;
    private boolean shovelDropped;

    /**
     * 构造一条样线路径。
     *
     * @param finalPose    终点位姿（含目标航向）
     * @param sweeper      集球器，可为 null（不提前放铲）
     * @param shovelLeadMs 提前放铲的毫秒数（仅 sweeper 非 null 时有意义）
     * @param segments     样线段列表：每个 Segment 指定一个 {@code (x, y, heading)} 途经点或终点。
     *                     按顺序依次 {@code splineTo}。第一个之前用当前位姿作为样线起点。
     */
    public SplineMoveAction(Pose2d finalPose, Sweeper sweeper, long shovelLeadMs,
                            List<Segment> segments) {
        this.finalPose = finalPose;
        this.sweeper = sweeper;
        this.shovelLeadMs = shovelLeadMs;

        RobotPosition rp = RobotPosition.getInstance();
        MecanumDrive drive = rp.getDrive();
        Pose2d start = rp.getPose2d();

        TrajectoryActionBuilder builder = drive.actionBuilder(start, MecanumDrive.PARAMS.maxWheelVel);
        for (Segment seg : segments) {
            builder = builder.splineTo(new Vector2d(seg.x, seg.y), seg.heading);
        }
        this.trajectoryAction = builder.build();
    }

    /** 便捷构造：默认提前放铲 1000 ms。 */
    public SplineMoveAction(Pose2d finalPose, Sweeper sweeper, List<Segment> segments) {
        this(finalPose, sweeper, 1000, segments);
    }

    /** 便捷构造：无 Sweeper 的纯底盘移动。 */
    public SplineMoveAction(Pose2d finalPose, List<Segment> segments) {
        this(finalPose, null, 1000, segments);
    }

    /** 样线一个段：{@code splineTo(x, y, heading)}。 */
    public static class Segment {
        public final double x;
        public final double y;
        public final double heading;

        public Segment(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }

        public static Segment of(double x, double y, double heading) {
            return new Segment(x, y, heading);
        }
    }

    /** 方便构造段列表的工具方法。 */
    public static List<Segment> path(Segment... segs) {
        List<Segment> list = new ArrayList<>(segs.length);
        for (Segment s : segs) list.add(s);
        return list;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        packet.put("SplineMove target x", finalPose.position.x);
        packet.put("SplineMove target y", finalPose.position.y);
        packet.put("SplineMove target heading(deg)", Math.toDegrees(finalPose.heading.toDouble()));

        if (sweeper != null && !shovelDropped) {
            RobotPosition rp = RobotPosition.getInstance();
            Pose2d cur = rp.getPose2d();
            double dist = Math.hypot(finalPose.position.x - cur.position.x,
                    finalPose.position.y - cur.position.y);
            double etaMs = dist / MecanumDrive.PARAMS.maxWheelVel * 1000.0;
            if (etaMs <= shovelLeadMs) {
                sweeper.setShovelDown();
                sweeper.update();
                shovelDropped = true;
                packet.put("SplineMove shovel", "Down");
            }
        }
        return trajectoryAction.run(packet);
    }
}
