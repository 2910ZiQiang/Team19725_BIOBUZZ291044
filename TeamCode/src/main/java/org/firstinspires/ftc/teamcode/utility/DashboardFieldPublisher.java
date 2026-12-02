package org.firstinspires.ftc.teamcode.utility;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;

import org.firstinspires.ftc.teamcode.RoadRunner.Drawing;

import java.util.ArrayList;
import java.util.List;

/**
 * 在 FTC Dashboard 的 "Field" 视图上绘制机器人<b>实际走过的轨迹</b>、当前位姿箭头，
 * 并把前进/横移/角速度（体坐标系与场坐标系）写入遥测 packet。
 *
 * <p>所有 OpMode 的 <b>唯一调用入口</b>是 {@code RobotPosition.update()} 末尾的
 * {@link #publish(Pose2d, PoseVelocity2d, double, double)}；因此一旦接入，
 * 所有自动 / 手动 OpMode（只要每帧调用 {@code RobotPosition.getInstance().update()}）
 * 都会自动在 Dashboard 上看到相同的轨迹与速度数据，无需在每个 OpMode 内重复写。
 *
 * <h3>Overlay 图层约定</h3>
 * <ul>
 *   <li><b>灰色 polyline</b>：本类画的<b>实际走过的轨迹</b>（最近 150 帧 ≈ 3 s）</li>
 *   <li><b>黑色圆 + 箭头</b>：本类画的<b>当前机器人位姿</b></li>
 *   <li><b>其他颜色 polyline</b>：Road Runner {@code TrajectoryAction} 画的
 *       <b>规划轨迹</b>（轨迹段内部自己发，与本类并存不冲突）</li>
 * </ul>
 */
public final class DashboardFieldPublisher {

    /** 轨迹历史长度（帧）。默认 150 ≈ 3 s @ 50 Hz，足够看清一个弯道 */
    private static final int TRAIL_MAX_FRAMES = 150;

    /** 轨迹点间距阈值（英寸）。位移小于此值的帧不再记录，避免静止时历史里堆 150 个重复点 */
    private static final double MIN_SEG_INCH = 0.2;

    private static final List<Pose2d> trail = new ArrayList<>(TRAIL_MAX_FRAMES + 1);

    /** 轨迹起点坐标，用于判断位移是否够大才入队 */
    private static Pose2d lastTrailPose = null;

    private DashboardFieldPublisher() {
    }

    /** 清空轨迹缓存（每次 RobotPosition 重新 init 时调用，防止上一局残留） */
    public static void reset() {
        trail.clear();
        lastTrailPose = null;
    }

    /**
     * 仅记录一个新的实际轨迹点（位移小于 MIN_SEG_INCH 的帧会被跳过）。
     *
     * <p>不发送任何 Dashboard 数据、不创建 TelemetryPacket、不画图。
     * 供在主循环里自己统一构造 packet 的 OpMode 调用（如 AutoTestBase）。
     *
     * @param pose 场坐标系下的当前位姿
     */
    public static void recordTrail(Pose2d pose) {
        if (pose == null) {
            return;
        }
        if (lastTrailPose == null
                || pose.position.minus(lastTrailPose.position).norm() >= MIN_SEG_INCH) {
            trail.add(new Pose2d(pose.position, pose.heading));
            lastTrailPose = pose;
            while (trail.size() > TRAIL_MAX_FRAMES) {
                trail.remove(0);
            }
        }
    }

    /**
     * 把最近的实际轨迹画成淡灰色 polyline 到给定 Canvas。
     * 不发送 packet；调用方自己负责把 Canvas 所在的 TelemetryPacket 发出。
     */
    public static void drawTrail(Canvas c) {
        if (c == null) {
            return;
        }
        int n = trail.size();
        if (n < 2) {
            return;
        }
        double[] xs = new double[n];
        double[] ys = new double[n];
        for (int i = 0; i < n; i++) {
            Pose2d p = trail.get(i);
            xs[i] = p.position.x;
            ys[i] = p.position.y;
        }
        c.setStroke("#9E9E9E");        // 淡灰色，与 Road Runner 默认的规划轨迹颜色区分
        c.setStrokeWidth(2);           // dashboard 0.5.1 的 Canvas.setStrokeWidth 只接受 int
        c.strokePolyline(xs, ys);
    }

    /**
     * 每帧发布 Field overlay + 速度遥测。
     *
     * @param pose       场坐标系下的当前位姿
     * @param bodyVel    体坐标系下的线速度 + 角速度（来自 {@code drive.updatePoseEstimate()}）
     * @param fieldVxIn  场坐标系 X 轴线速度（in/s），由调用方按 R(θ) 旋转得到
     * @param fieldVyIn  场坐标系 Y 轴线速度（in/s），由调用方按 R(θ) 旋转得到
     */
    public static void publish(Pose2d pose, PoseVelocity2d bodyVel,
                               double fieldVxIn, double fieldVyIn) {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard == null || pose == null || bodyVel == null) {
            return;  // Dashboard 未启动或定位器未就绪，本帧静默跳过
        }

        // --- 1. 轨迹缓存 ---
        recordTrail(pose);

        // --- 2. 构造遥测 packet ---
        TelemetryPacket packet = new TelemetryPacket();

        // Field overlay：实际轨迹 + 当前机器人
        Canvas c = packet.fieldOverlay();
        drawTrail(c);
        Drawing.drawRobot(c, pose);

        // 速度（同时给 Chart 视图用）
        packet.put("vx_body (in/s)", bodyVel.linearVel.x);
        packet.put("vy_body (in/s)", bodyVel.linearVel.y);
        packet.put("omega (rad/s)", bodyVel.angVel);
        packet.put("vx_field (in/s)", fieldVxIn);
        packet.put("vy_field (in/s)", fieldVyIn);

        // 位姿（field 数值 + 实时 Chart 视图）
        packet.put("pose_x (in)", pose.position.x);
        packet.put("pose_y (in)", pose.position.y);
        packet.put("heading (deg)", Math.toDegrees(pose.heading.toDouble()));

        // --- 3. 发送 ---
        dashboard.sendTelemetryPacket(packet);
    }
}
