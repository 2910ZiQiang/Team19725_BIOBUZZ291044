package org.firstinspires.ftc.teamcode.utility;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;

import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

/**
 * 飞轮预载提前量计算。
 *
 * <p>用于「即将到达发射区域 / 发射点」时提前启动飞轮预载：按
 * <pre>剩余时间 ≈ 到目标点直线距离 ÷ max(当前速度, 速度估计下限)</pre>
 * 估算，当剩余时间 ≤ {@link #leadSec}（默认 2 s，Dashboard 可改）时开始预载，
 * 抵达即可快速发射，缩短到位后的等待。
 *
 * <p>预载期间每帧调用 {@code turret.update(false, true, false, false)}：
 * 扳机保持关闭（只有预载转速与瞄准姿态），不会提前出球。
 */
@Config
public final class FlywheelPreload {

    /** 到达发射区域 / 发射点前多少秒开始预载 (s) —— 需求默认 2 秒，可改 */
    public static double leadSec = 2.0;

    /**
     * 速度估计下限 (in/s)：机器人刚起步或静止时按该速度换算剩余时间，
     * 避免速度接近 0 导致剩余时间无穷大而漏触发。
     */
    public static double assumedSpeedInPerSec = 30.0;

    private FlywheelPreload() {
    }

    /** @return 当前位姿到目标位姿的直线距离（英寸） */
    public static double distanceTo(Pose2d targetPose) {
        if (targetPose == null) {
            return Double.POSITIVE_INFINITY;
        }
        Pose2d pose = RobotPosition.getInstance().getPose2d();
        return Math.hypot(targetPose.position.x - pose.position.x,
                targetPose.position.y - pose.position.y);
    }

    /** @return 估算的剩余到达时间（秒） */
    public static double remainingSec(Pose2d targetPose) {
        double distance = distanceTo(targetPose);
        if (Double.isInfinite(distance)) {
            return Double.POSITIVE_INFINITY;
        }
        double speed = 0.0;
        PoseVelocity2d velocity = RobotPosition.getInstance().currentVelocity2d;
        if (velocity != null && velocity.linearVel != null) {
            speed = Math.hypot(velocity.linearVel.x, velocity.linearVel.y);
        }
        speed = Math.max(speed, Math.max(1.0, assumedSpeedInPerSec * 0.5));
        return distance / speed;
    }

    /** @return 本帧是否应立即开始预载（剩余时间 ≤ {@link #leadSec}） */
    public static boolean shouldStart(Pose2d targetPose) {
        return remainingSec(targetPose) <= Math.max(0.0, leadSec);
    }

    /** 驱动一帧预载：扳机关、飞轮按预载转速、平转与俯仰按解算值。 */
    public static void drive(Turret turret) {
        if (turret != null) {
            turret.update(false, true, false);
        }
    }
}
