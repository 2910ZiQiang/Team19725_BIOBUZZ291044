package org.firstinspires.ftc.teamcode.utility;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;

/**
 * 装饰器：包住任意「驶向发射区域 / 发射点」的移动 Action，
 * 在预计到达前 {@link FlywheelPreload#leadSec} 秒开始预载飞轮（一次触发后锁存到本段结束）。
 *
 * <p>用法示例（取球点 → 发射区）：
 * <pre>
 * actionRunner.add(new ApproachPreloadAction(leg2, turret, shootPose));
 * </pre>
 * 被包裹的 Action 不感知预载，原有轨迹与结束条件完全不变。
 */
public class ApproachPreloadAction implements Action {

    private final Action delegate;
    private final Turret turretBig;
    private final Turret turretSmall;
    private final Pose2d targetPose;
    /** 一旦进入预载窗口就锁存，避免速度波动导致飞轮反复起停 */
    private boolean preloading = false;

    public ApproachPreloadAction(Action delegate, Turret turretBig, Turret turretSmall,
                                 Pose2d targetPose) {
        this.delegate = delegate;
        this.turretBig = turretBig;
        this.turretSmall = turretSmall;
        this.targetPose = targetPose;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        if (!preloading && FlywheelPreload.shouldStart(targetPose)) {
            preloading = true;
        }
        if (preloading) {
            FlywheelPreload.drive(turretBig);
            FlywheelPreload.drive(turretSmall);
        }
        packet.put("Flywheel preload", preloading);
        packet.put("Flywheel preload remain(s)", FlywheelPreload.remainingSec(targetPose));
        return delegate.run(packet);
    }
}
