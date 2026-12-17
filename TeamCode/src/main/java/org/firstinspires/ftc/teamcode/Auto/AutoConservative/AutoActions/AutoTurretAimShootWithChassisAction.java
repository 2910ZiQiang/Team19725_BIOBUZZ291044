package org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 自动瞄准与发射 Action（<b>底盘自主旋转辅助</b>版）。
 *
 * <p>与 {@link AutoAimAction} 的区别：本 Action 让<b>底盘主动转向球门</b>，
 * 使炮台需要旋转的角度最小，从而缩短炮台到达目标位置的总时间。
 *
 * <p><b>控制分工</b>：
 * <ul>
 *   <li>底盘：PD 控制角速度，使车头朝向目标球门
 *       （{@code desiredHeading = atan2(goalY-y, goalX-x)}）；</li>
 *   <li>炮台：{@link Turret#update(boolean, boolean, boolean, boolean)} 自动瞄准并发射。</li>
 * </ul>
 * 底盘转向把目标拉到炮台行程中心附近，炮台只需补偿剩余小角度，响应最快。
 *
 * <p><b>结束条件</b>（任一满足）：
 * <ul>
 *   <li>大球或小球扳机释放完成（下降沿）；</li>
 *   <li>超过 {@link #timeoutMs} 毫秒。</li>
 * </ul>
 *
 * <p>本 Action 不判断底盘是否已对准——发射权完全交给 Turret 的就绪判据；
 * 只要炮台到位且机构就绪就会自动扣扳机，与底盘当前角度无关。
 */
@Config
public class AutoTurretAimShootWithChassisAction implements Action {

    /** 是否允许 Turret 扣扳机 */
    public static boolean allowFire = true;
    /** 是否启用预载 */
    public static boolean preload = true;
    /** 底盘转向环 P 增益 (rad/s per rad) */
    public static double yawKp = 3.0;
    /** 底盘转向环 D 增益 (rad/s per rad/s) */
    public static double yawKd = 0.15;
    /** 底盘角速度指令上限 (rad/s) */
    public static double maxOmega = Math.PI;
    /** 底盘转向死区 (rad)：航向误差小于该值时不再下发角速度，避免抖振 */
    public static double headingTol = Math.toRadians(1.5);
    /** 超时时间 (ms)：整体兜底 */
    public static long timeoutMs = 20000;

    /** 本 Action 内部的扳机时序阶段 */
    private enum Phase {
        WAIT_READY,   // 等待「飞轮到位 + 瞄准完成」
        WAIT_TRIGGER, // 已允许扣扳机，等待实际打开
        HOLDING,      // 扳机保持中
        GAP           // 单发模式的扳机关闭间隔
    }

    private final MecanumDrive drive;
    private final Turret turretBig;
    private final Turret turretSmall;
    private final Sweeper sweeper;   // 可选集球器；非空时在发射期间自动送球
    private final boolean burst;     // true=连发（一次扳机）；false=单发（多次扳机）
    private final double holdSec;    // 每次扳机开启时长
    private final int shotCountTotal;
    private final double gapSec;
    private final long aimWaitTimeoutMs;

    private ElapsedTime timer;
    private ElapsedTime phaseTimer;
    private boolean initialized = false;
    private Phase phase = Phase.WAIT_READY;
    private int shotsDone = 0;
    private double lastError = 0;
    private double lastTime = 0;
    private boolean finished = false;

    /**
     * 开局发射：与 {@link AutoAimAction} 共用同一套配置
     * （{@link AutoAimAction#openingBurstMode}、{@code burstHoldSec}、
     * {@code singleShotCount}、{@code singleShotHoldSec}），只排队一次即可完成整组发射。
     */
    public static AutoTurretAimShootWithChassisAction opening(MecanumDrive drive,
                                                              Turret turretBig,
                                                              Turret turretSmall,
                                                              Sweeper sweeper) {
        if (AutoAimAction.openingBurstMode) {
            return new AutoTurretAimShootWithChassisAction(drive, turretBig, turretSmall, sweeper,
                    true, AutoAimAction.burstHoldSec, 1, AutoAimAction.openingAimWaitTimeoutMs);
        }
        return new AutoTurretAimShootWithChassisAction(drive, turretBig, turretSmall, sweeper,
                false, AutoAimAction.singleShotHoldSec, Math.max(1, AutoAimAction.singleShotCount),
                AutoAimAction.openingAimWaitTimeoutMs);
    }

    /**
     * @param drive       底盘
     * @param turretBig   大炮台（仅预载）
     * @param turretSmall 小炮台（发射）
     */
    public AutoTurretAimShootWithChassisAction(MecanumDrive drive, Turret turretBig,
                                               Turret turretSmall) {
        this(drive, turretBig, turretSmall, null);
    }

    /**
     * 预设的单次发射：单发模式 1 次，扳机保持 {@link AutoAimAction#singleShotHoldSec}。
     *
     * @param drive       底盘
     * @param turretBig   大炮台（仅预载）
     * @param turretSmall 小炮台（发射）
     * @param sweeper     集球器；非空时本 Action 在扳机释放期间强制 {@link Sweeper#setGiveBall()} 送球
     */
    public AutoTurretAimShootWithChassisAction(MecanumDrive drive, Turret turretBig,
                                               Turret turretSmall, Sweeper sweeper) {
        this(drive, turretBig, turretSmall, sweeper, false, AutoAimAction.singleShotHoldSec, 1,
                AutoAimAction.aimWaitTimeoutMs);
    }

    private AutoTurretAimShootWithChassisAction(MecanumDrive drive, Turret turretBig,
                                                Turret turretSmall, Sweeper sweeper,
                                                boolean burst, double holdSec, int shotCount,
                                                long aimWaitMs) {
        this.drive = drive;
        this.turretBig = turretBig;
        this.turretSmall = turretSmall;
        this.sweeper = sweeper;
        this.burst = burst;
        this.holdSec = Math.max(0.05, holdSec);
        this.shotCountTotal = burst ? 1 : Math.max(1, shotCount);
        this.gapSec = Math.max(0.0, AutoAimAction.singleShotGapSec);
        this.aimWaitTimeoutMs = Math.max(200, aimWaitMs);
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        if (finished) {
            return false;
        }
        if (!initialized) {
            timer = new ElapsedTime();
            phaseTimer = new ElapsedTime();
            lastTime = timer.seconds();
            // 自动阶段：两个炮台独立瞄准，大球只预载、小球负责发射
            // 临时改写 TriggerGate 保持时长：扳机在整个设定窗口内不因就绪抖动而断开
            turretBig.setFireHoldTimeOverride(holdSec);
            turretSmall.setFireHoldTimeOverride(holdSec);
            phase = Phase.WAIT_READY;
            phaseTimer.reset();
            initialized = true;
        }

        RobotPosition rp = RobotPosition.getInstance();
        Pose2d pose = rp.getPose2d();
        Pose2d goal = rp.getGoalPose();

        // ---- 底盘：PD 跟踪「车头朝向球门」 ----
        double desiredHeading = Math.atan2(
                goal.position.y - pose.position.y,
                goal.position.x - pose.position.x);
        double error = Math.atan2(
                Math.sin(desiredHeading - pose.heading.toDouble()),
                Math.cos(desiredHeading - pose.heading.toDouble()));

        double now = timer.seconds();
        double dt = now - lastTime;
        lastTime = now;
        if (dt <= 0 || dt > 1.0) {
            dt = 0.02;
        }
        double dError = (error - lastError) / dt;
        lastError = error;

        double omega;
        if (phase != Phase.WAIT_READY && phase != Phase.WAIT_TRIGGER) {
            // 扳机已打开（HOLDING/GAP）：冻结底盘，避免连发期间转向影响散布
            omega = 0.0;
        } else if (Math.abs(error) <= headingTol) {
            omega = 0.0;
        } else {
            omega = yawKp * error + yawKd * dError;
            omega = Math.max(-maxOmega, Math.min(maxOmega, omega));
        }
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), omega));

        // ---- 炮台：仅在「等待扳机 / 保持中」允许扣扳机，其余阶段只预载 ----
        boolean triggerEnabled = phase == Phase.WAIT_TRIGGER || phase == Phase.HOLDING;
        boolean bigReady = turretBig.update(false, preload, false);
        boolean smallReady = turretSmall.update(allowFire && triggerEnabled, preload, false);

        // 发射状态（仅用于送球联动与保持计时起点，结束由下方时序状态机决定）
        boolean bigFiring = turretBig.isFiring();
        boolean smallFiring = turretSmall.isFiring();

        // ======== 送球联动：扳机释放期间强制供球（与手动阶段同一逻辑）========
        boolean firing = bigFiring || smallFiring;
        if (sweeper != null) {
            if (firing) {
                sweeper.setGiveBall();
            } else {
                sweeper.setStop();
            }
            sweeper.update();
        }

        long elapsedMs = (long) timer.milliseconds();
        long phaseMs = (long) phaseTimer.milliseconds();
        switch (phase) {
            case WAIT_READY:
                if (smallReady) {
                    phase = Phase.WAIT_TRIGGER;
                    phaseTimer.reset();
                } else if (phaseMs >= aimWaitTimeoutMs) {
                    finish(packet, bigReady, smallReady, elapsedMs, true);
                    return false;
                }
                break;
            case WAIT_TRIGGER:
                if (firing) {
                    phase = Phase.HOLDING;
                    phaseTimer.reset();
                } else if (phaseMs >= aimWaitTimeoutMs) {
                    finish(packet, bigReady, smallReady, elapsedMs, true);
                    return false;
                }
                break;
            case HOLDING:
                if (phaseMs >= (long) (holdSec * 1000)) {
                    shotsDone++;
                    if (burst || shotsDone >= shotCountTotal) {
                        finish(packet, bigReady, smallReady, elapsedMs, false);
                        return false;
                    }
                    phase = Phase.GAP;
                    phaseTimer.reset();
                }
                break;
            case GAP:
                if (phaseMs >= (long) (gapSec * 1000)) {
                    phase = Phase.WAIT_READY;
                    phaseTimer.reset();
                }
                break;
            default:
                break;
        }
        if (elapsedMs >= timeoutMs) {
            finish(packet, bigReady, smallReady, elapsedMs, true);
            return false;
        }

        packet.put("AutoAimChassis", "Aiming/Firing");
        packet.put("AutoAimChassis heading error(deg)", Math.toDegrees(error));
        packet.put("AutoAimChassis omega(rad/s)", omega);
        packet.put("AutoAimChassis big ready", bigReady);
        packet.put("AutoAimChassis small ready", smallReady);
        packet.put("AutoAimChassis big firing", bigFiring);
        packet.put("AutoAimChassis small firing", smallFiring);
        packet.put("AutoAimChassis elapsed(ms)", elapsedMs);
        return true;
    }

    /** 结束：底盘停止，炮台停止，集球器停转，恢复扳机保持时长 */
    private void finish(TelemetryPacket packet, boolean bigReady, boolean smallReady,
                        long elapsedMs, boolean timeout) {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        turretBig.stop();
        turretSmall.stop();
        if (sweeper != null) {
            sweeper.setStop();
            sweeper.update();
        }
        turretBig.setFireHoldTimeOverride(0);
        turretSmall.setFireHoldTimeOverride(0);
        finished = true;

        packet.put("AutoAimChassis", timeout ? "Timeout" : "Fired");
        packet.put("AutoAimChassis shots", shotsDone + "/" + shotCountTotal);
        packet.put("AutoAimChassis elapsed(ms)", elapsedMs);
        packet.put("AutoAimChassis big ready", bigReady);
        packet.put("AutoAimChassis small ready", smallReady);
    }
}
