package org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * <b>底盘自动瞄准发射</b>：车头转到正对球门 → 炮台平转居中（0 rad）→ 解算仰角与射速 → 自动开扳机。
 *
 * <p>与 {@link AutoAimAction} 的区别：{@code AutoAimAction} 是<b>炮台</b>平转对门、底盘不动；
 * 本动作反过来——<b>底盘转向对门</b>，炮台只做俯仰与飞轮，平转锁在 0（由
 * {@link Turret#setChassisAimMode(boolean)} 实现）。其余发射判据、扳机保持窗口、
 * 射速微调（{@code HypParams.autoFireSpeedTrim}）完全复用 Turret 的自动发射链路。
 *
 * <p><b>「先移动到固定发射点」</b>由上层状态机负责（{@code GoToShootAreaAction} 已把车开到
 * 发射区），本动作只在当前位姿做「转向 + 瞄准 + 发射」；因此不要把它当成移动动作使用。
 *
 * <p><b>流程</b>：
 * <ol>
 *   <li>{@code TURNING}：{@code turnTo(指向球门的航向)}，到位后切 {@code AIM_WAIT}；</li>
 *   <li>{@code AIM_WAIT}：每帧 {@code turret.update(true, preload, ...)}，仰角/射速就绪后进入保持；</li>
 *   <li>{@code HOLD}：保持 {@link #holdSec} 秒（扳机窗口由 Turret 的 TriggerGate 管理）；</li>
 *   <li>发够 {@link #shotCount} 发或超时 → {@code turret.stop()} 结束。</li>
 * </ol>
 */
@Config
public class ChassisAimShootAction implements Action {

    /** 转向阶段超时（毫秒）：超时不再等，直接进入瞄准（车头没对准时 Turret 会因平转就绪而很快报错结束） */
    public static long turnTimeoutMs = 1500;
    /** 瞄准阶段超时（毫秒）：球门不可见/射程无效时的兜底，避免卡死 */
    public static long aimTimeoutMs = 2500;
    /** 每发扳机保持时长（秒）：必须 ≥ Turret 的 TriggerGate 保持窗口 */
    public static double holdSec = 1.5;
    /** 本动作连续发射的发数 */
    public static int shotCount = 1;
    /** 是否允许预载（飞轮提前起转），false 时只在就绪瞬间起转 */
    public static boolean preload = true;

    /** 认为「已经对准」的航向容差（弧度），小于该值不生成 turn 轨迹（Road Runner 禁止 0 长度转向） */
    private static final double HEADING_TOL_RAD = Math.toRadians(0.5);

    private enum Phase { TURNING, AIM_WAIT, HOLD, DONE }

    private final MecanumDrive drive;
    private final Turret turret;
    private final Sweeper sweeper;

    private Phase phase = Phase.TURNING;
    private Action turnAction = null;
    private final ElapsedTime turnTimer = new ElapsedTime();
    private final ElapsedTime aimTimer = new ElapsedTime();
    private final ElapsedTime holdTimer = new ElapsedTime();
    private final ElapsedTime totalTimer = new ElapsedTime();
    private int shotsDone = 0;
    private String lastStatus = "";

    public ChassisAimShootAction(MecanumDrive drive, Turret turret, Sweeper sweeper) {
        this.drive = drive;
        this.turret = turret;
        this.sweeper = sweeper;
    }

    /** 指向球门的航向；无有效定位/球门时返回 null */
    private Double goalHeading() {
        RobotPosition rp = RobotPosition.getInstance();
        Pose2d pose = rp.getPose2d();
        Pose2d goal = rp.getGoalPose();
        if (pose == null || goal == null) {
            return null;
        }
        return Math.atan2(goal.position.y - pose.position.y,
                goal.position.x - pose.position.x);
    }

    private void buildTurnAction() {
        Double target = goalHeading();
        if (target == null) {
            phase = Phase.DONE;
            lastStatus = "NoGoal";
            return;
        }
        double delta = Math.abs(normalize(target - RobotPosition.getInstance().getPose2d().heading.toDouble()));
        if (delta < HEADING_TOL_RAD) {
            turnAction = null;              // 已对准：跳过转向，避免 turnTo(0) 抛异常
            phase = Phase.AIM_WAIT;
            turret.setChassisAimMode(true);
            aimTimer.reset();
            return;
        }
        turnAction = drive.actionBuilder(RobotPosition.getInstance().getPose2d())
                .turnTo(target)
                .build();
        turnTimer.reset();
    }

    private static double normalize(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        if (phase == Phase.DONE) {
            return false;
        }
        if (totalTimer.milliseconds() == 0) {
            totalTimer.reset();
        }

        if (phase == Phase.TURNING) {
            if (turnAction == null) {
                buildTurnAction();
            }
            if (phase == Phase.TURNING) {
                boolean stillRunning = turnAction.run(packet);
                if (!stillRunning || turnTimer.milliseconds() >= turnTimeoutMs) {
                    turret.setChassisAimMode(true);
                    phase = Phase.AIM_WAIT;
                    aimTimer.reset();
                }
            }
            packet.put("ChassisAim", "turning");
            return true;
        }

        // ---- 瞄准 + 发射：扳机由 Turret 的 TriggerGate 依据就绪状态自动管理 ----
        Turret.FireReady ready = turret.update(true, preload, false, false);

        if (phase == Phase.AIM_WAIT) {
            if (ready.big || ready.small) {
                phase = Phase.HOLD;
                holdTimer.reset();
            } else if (aimTimer.milliseconds() >= aimTimeoutMs) {
                lastStatus = "AimTimeout";
                finish();
                return false;
            }
            packet.put("ChassisAim", ready.big || ready.small ? "ready" : "aiming");
            return true;
        }

        // ---- HOLD：保持扳机，等 TriggerGate 完成一次发射 ----
        if (holdTimer.seconds() >= holdSec) {
            shotsDone++;
            if (shotsDone >= shotCount) {
                lastStatus = "Fired";
                finish();
                return false;
            }
            phase = Phase.AIM_WAIT;
            aimTimer.reset();
        }
        packet.put("ChassisAim", "holding " + shotsDone);
        return true;
    }

    private void finish() {
        turret.setChassisAimMode(false);
        turret.stop();
        phase = Phase.DONE;
    }

    /** 结束原因，便于遥测/调试 */
    public String getLastStatus() {
        return lastStatus;
    }
}
