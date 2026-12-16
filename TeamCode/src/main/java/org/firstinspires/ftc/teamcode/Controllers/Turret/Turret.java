package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.firstinspires.ftc.teamcode.utility.Time.seconds;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.utility.AimGeometry;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 单侧炮台控制器：一个发射器 + 一个平转舵机 + 一个绝对编码器。
 *
 * <p><b>机械结构</b>：大球与小炮台为两个独立实例，分别由
 * {@link Side#BIG} / {@link Side#SMALL} 区分；每个实例各持有一个
 * {@link Shooter}（飞轮 + 俯仰舵机 + 扳机舵机）与一个 {@link YawController}
 * （平转舵机直写 + 绝对编码器反馈）。
 *
 * <p><b>自动瞄准</b>：每个炮台恒指向"该炮台位置 → 球门两端点"两条方向的角平分线
 * （两端点方向夹角 180° 时取垂直于球门线段、指向场地中心所在半侧的方向），射程取沿该
 * 平分线到球门前沿 {@code x = goal.x} 的距离；是否允许发射由上层传入的 {@code allowFire}
 * 决定，上层用两个实例分别控制大球/小球。
 */
@Config
public class Turret {

    /** 炮台侧别 */
    public enum Side {
        BIG,
        SMALL
    }

    // ==================== 超参数 ====================

    /** 大球发射器旋转中心在地面的投影，在相对坐标系中的坐标（英寸） */
    public static Vector2D RelPosBig = new Vector2D(-2.362, -4.173);

    /** 小球发射器旋转中心在地面的投影，在相对坐标系中的坐标（英寸） */
    public static Vector2D RelPosSmall = new Vector2D(-2.362, 4.567);

    /** 自动发射时扳机的最短连续释放时间 (秒) */
    public static double fireHoldTime = 0.15;

    /** 场地中心：平分线 180°退化时用于选择半侧 */
    private static final Vector2D FIELD_CENTER = new Vector2D(0, 0);

    /** 自动阶段由上层 Action 临时指定的扳机保持时长 (秒)；<= 0 表示使用全局 fireHoldTime */
    private double fireHoldTimeOverride = -1;

    // ==================== 器件名 ====================

    private static final String BIG_MOTOR = "shooterBig";
    private static final String BIG_PITCH_SERVO = "pitchBig";
    private static final String BIG_TRIGGER_SERVO = "triggerBig";

    private static final String SMALL_MOTOR = "shooterSmall";
    private static final String SMALL_PITCH_SERVO = "pitchSmall";
    private static final String SMALL_TRIGGER_SERVO = "triggerSmall";

    // ==================== 部件 ====================

    public final Side side;
    public final YawController yawController;
    public final Shooter shooter;

    private final Telemetry telemetry;

    // ==================== 自动瞄准运行时状态 ====================

    private AimSource aimSource = AimSource.NONE;

    private enum AimSource { NONE, AUTO, MANUAL }

    /** 最近一次解算的平转目标（弧度，(-π, π]，未钳制） */
    private double autoYawTarget = 0;
    /** 最近一次解算的平转目标是否在 ±yawRange 内 */
    private boolean autoYawFeasible = true;
    /** 最近一次预载是否开启 */
    private boolean autoPreloadEnabled = true;
    /** 最近一次车辆中心是否位于不可发射区 */
    private boolean autoInNoShootArea = false;
    /** 最近一次解算结果；RobotPosition 不可用或首帧退化时为 null */
    private Shooter.ShotSolution autoSolution;
    /** 底盘瞄准模式：true 时平转目标恒为 0（由底盘旋转瞄准） */
    private boolean chassisAimMode = false;
    /** 本实例的扳机状态机 */
    private final TriggerGate gate = new TriggerGate();

    // ==================== 手动平转模式（供遥测） ====================

    /** 手动平转模式：决定手动摇杆速率积分所维持的量 */
    public enum YawMode {
        /** 维持相对朝向 */
        RELATIVE,
        /** 维持绝对朝向（场地坐标系方向） */
        ABSOLUTE,
        /** 维持与球门夹角（相对球门方位的偏差） */
        GOAL
    }

    private YawMode manualYawMode = YawMode.RELATIVE;
    /** 当前模式被维持的角度（弧度） */
    private double manualAngle = 0;
    private boolean manualInitialized = false;
    private double lastManualTime = 0;
    private double manualYawTarget = 0;
    /** 最近一次可解的球门方位（车体相对，弧度）；NaN = 尚无有效值 */
    private double lastGoalBodyYaw = Double.NaN;
    /** 手动模式上一帧扳机状态，用于检测发射完成下降沿 */
    private boolean lastTrigger = false;

    public Turret(HardwareMap hardwareMap, Telemetry telemetry, Side side) {
        this.side = (side != null) ? side : Side.BIG;
        this.telemetry = telemetry;
        if (this.side == Side.BIG) {
            this.shooter = new Shooter(hardwareMap, telemetry,
                    BIG_MOTOR, BIG_PITCH_SERVO, BIG_TRIGGER_SERVO, Shooter.BIG_PARAMS);
        } else {
            this.shooter = new Shooter(hardwareMap, telemetry,
                    SMALL_MOTOR, SMALL_PITCH_SERVO, SMALL_TRIGGER_SERVO, Shooter.SMALL_PARAMS);
        }
        this.yawController = new YawController(hardwareMap, telemetry, this.side);
        stop();
    }

    public Side getSide() {
        return side;
    }

    /** @return 侧别名（"Big" / "Small"），用于遥测键前缀 */
    public String getName() {
        return side == Side.BIG ? "Big" : "Small";
    }

    public Shooter getShooter() {
        return shooter;
    }

    private Vector2D relPos() {
        return side == Side.BIG ? RelPosBig : RelPosSmall;
    }

    // ==================== update ====================

    /**
     * 手动直驱（按侧拆分）：设置目标平转、俯仰、飞轮转速与扳机。
     *
     * @return 平转到位且机构（飞轮+俯仰）到位
     */
    public boolean update(double yaw, double pitch, int speed, boolean trigger) {
        aimSource = AimSource.NONE;
        clearAutoFireState();

        boolean yawReady = yawController.update(yaw);
        boolean mechReady = shooter.update(speed, pitch, trigger);

        if (lastTrigger && !trigger) {
            resetBallCount();
        }
        lastTrigger = trigger;

        return yawReady && mechReady;
    }

    /** 收纳（复位）姿态：平转朝车头 0 rad、压到机械行程最低、飞轮停转、扳机关闭 */
    public boolean updateStow() {
        return update(0.0, shooter.getParams().pitchMax, 0, false);
    }

    /**
     * 自动瞄准（单侧）：按平分线解算平转，按规则驱动机构与扳机。
     *
     * @param allowFire   是否允许发射（否则按预载规则驱动机构）
     * @param preload     是否启用预载
     * @param forceRelease 是否强制释放扳机（无视就绪与平转不可行）
     * @return 本侧当前是否具备发射条件
     */
    public boolean update(boolean allowFire, boolean preload, boolean forceRelease) {
        return updateAuto(allowFire, preload, forceRelease, false);
    }

    /** 自动参数辅助：按自动瞄准解算并下发，扳机恒关 */
    public boolean updateAutoAssist() {
        return updateAuto(true, true, false, true);
    }

    private boolean updateAuto(boolean allowFire, boolean preload,
                               boolean forceRelease, boolean triggerInhibit) {
        aimSource = AimSource.AUTO;
        autoPreloadEnabled = preload;
        lastTrigger = false;
        manualInitialized = false;

        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        Pose2d pose = (robotPosition != null) ? robotPosition.getPose2d() : null;
        Pose2d goal = (robotPosition != null) ? robotPosition.getGoalPose() : null;
        if (!isFinitePose(pose) || !isFinitePose(goal)) {
            autoSolution = null;
            autoYawTarget = yawController.getTargetYaw();
            autoYawFeasible = false;
            autoInNoShootArea = false;
            gate.clear();

            yawController.update(autoYawTarget);
            shooter.update(0, shooter.getMaxPitch(), false);
            return false;
        }

        Vector2D turretPos = AimGeometry.shooterGroundPos(pose, relPos());
        double targetYaw = AimGeometry.bisectorToGoalYaw(pose, turretPos, goal,
                HypParams.GoalHalfWidthIn, FIELD_CENTER);
        double range = AimGeometry.rangeAlongRayToX(turretPos,
                pose.heading.toDouble() + targetYaw, goal.position.x);

        Shooter.ShotSolution sol;
        if (!Double.isFinite(targetYaw) || !Double.isFinite(range)) {
            autoYawTarget = yawController.getTargetYaw();
            autoYawFeasible = false;
            sol = (autoSolution != null) ? autoSolution
                    : shooter.solve(pose, goal, relPos());
        } else {
            autoYawTarget = targetYaw;
            autoYawFeasible = Math.abs(autoYawTarget) <= YawController.yawRange;
            sol = shooter.solveAtRange(targetYaw, range);
        }
        if (chassisAimMode) {
            autoYawTarget = 0;
            autoYawFeasible = true;
        }
        autoSolution = sol;

        boolean yawReady = yawController.update(autoYawTarget);

        autoInNoShootArea = HypParams.NoShootArea != null
                && HypParams.NoShootArea.Contains(pose.position.x, pose.position.y);

        boolean triggerOn = !triggerInhibit;
        Target target = resolveTarget(shooter, sol,
                triggerOn && forceRelease, triggerOn && allowFire, preload);
        boolean mechReady = shooter.updateMechanisms(target.speed, target.pitch);

        boolean canFire = autoYawFeasible && yawReady && mechReady && sol.rangeValid;
        double nowSec = seconds();
        double holdSec = fireHoldTimeOverride > 0 ? fireHoldTimeOverride : fireHoldTime;
        gate.update(triggerOn && forceRelease, triggerOn && allowFire,
                autoYawFeasible, canFire,
                autoYawFeasible && yawReady && sol.rangeValid, nowSec, holdSec);
        shooter.setTrigger(gate.isFired());

        if (gate.justReleased()) {
            resetBallCount();
        }
        return canFire;
    }

    // ==================== 瞄准模式 / 底盘瞄准 ====================

    /** @return 最近一次自动解算是否可用于参数辅助 */
    public boolean isAutoAimReady() {
        return autoYawFeasible && autoSolution != null;
    }

    /** 临时指定扳机保持时长（秒）；<= 0 恢复全局 fireHoldTime */
    public void setFireHoldTimeOverride(double seconds) {
        fireHoldTimeOverride = seconds > 0 ? seconds : -1;
    }

    public void setChassisAimMode(boolean enabled) {
        chassisAimMode = enabled;
    }

    public boolean isChassisAimMode() {
        return chassisAimMode;
    }

    // ==================== 手动平转（速率控制） ====================

    public YawMode getManualYawMode() {
        return manualYawMode;
    }

    public double getManualAngle() {
        return manualAngle;
    }

    /** @return 自动瞄准下本帧本侧扳机是否处于释放状态 */
    public boolean isFiring() {
        return gate.isFired();
    }

    public void setManualYawMode(YawMode mode) {
        if (mode == null || mode == manualYawMode) {
            return;
        }
        manualYawMode = mode;
        if (manualInitialized) {
            rebaseManualAngle(yawController.getTargetYaw(), poseOrNull(), resolveGoal());
        }
    }

    /** RELATIVE → ABSOLUTE → GOAL → RELATIVE */
    public void cycleManualYawMode() {
        switch (manualYawMode) {
            case RELATIVE:
                setManualYawMode(YawMode.ABSOLUTE);
                break;
            case ABSOLUTE:
                setManualYawMode(YawMode.GOAL);
                break;
            default:
                setManualYawMode(YawMode.RELATIVE);
                break;
        }
    }

    /**
     * 手动模式：把角速度输入积分进当前模式被维持的角，再映射为平转目标。
     *
     * @param yawRate 目标角速度（弧度/秒，车体相对方向，逆时针为正）
     * @param pitch   俯仰舵机位置
     * @param speed   目标飞轮转速 (tick/s)
     * @param trigger 扳机是否释放
     * @return 平转到位且机构到位
     */
    public boolean updateManual(double yawRate, double pitch, int speed, boolean trigger) {
        aimSource = AimSource.MANUAL;
        clearAutoFireState();

        double now = seconds();
        double dt = (lastManualTime == 0) ? 0.02 : (now - lastManualTime);
        lastManualTime = now;
        if (dt <= 0 || dt > 0.1) {
            dt = 0.02;
        }

        Pose2d pose = poseOrNull();
        Pose2d goal = resolveGoal();

        if (!manualInitialized) {
            rebaseManualAngle(measuredYaw(), pose, goal);
            manualInitialized = true;
        }

        manualAngle += yawRate * dt;
        double yaw = clampManualAngle(pose, goal);
        manualYawTarget = yaw;

        boolean yawReady = yawController.update(yaw);
        boolean mechReady = shooter.update(speed, pitch, trigger);

        if (lastTrigger && !trigger) {
            resetBallCount();
        }
        lastTrigger = trigger;

        return yawReady && mechReady;
    }

    private void resetBallCount() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition != null) {
            robotPosition.resetBallCount();
        }
    }

    private void clearAutoFireState() {
        gate.clear();
    }

    private Double manualOffset(Pose2d pose, Pose2d goal) {
        switch (manualYawMode) {
            case ABSOLUTE:
                return (pose != null) ? -pose.heading.toDouble() : null;
            case GOAL:
                return (pose != null && goal != null) ? goalBodyYaw(pose, goal) : null;
            default:
                return null;
        }
    }

    void rebaseManualAngle(double bodyYaw, Pose2d pose, Pose2d goal) {
        Double offset = manualOffset(pose, goal);
        manualAngle = (offset != null) ? bodyYaw - offset : bodyYaw;
    }

    double clampManualAngle(Pose2d pose, Pose2d goal) {
        double range = YawController.yawRange;
        if (manualYawMode == YawMode.RELATIVE) {
            manualAngle = clampAngle(manualAngle, range);
            return manualAngle;
        }
        Double offset = manualOffset(pose, goal);
        if (offset == null) {
            return clampToRange(manualAngle, range);
        }
        double raw = manualAngle + offset;
        double out = clampToRange(raw, range);
        if (Double.isFinite(out)) {
            manualAngle = Vector2D.normalizeAngle(raw) - offset;
        }
        return out;
    }

    private static double clampAngle(double angle, double range) {
        return Math.max(-range, Math.min(range, angle));
    }

    private static double clampToRange(double angle, double range) {
        return clampAngle(Vector2D.normalizeAngle(angle), range);
    }

    private double measuredYaw() {
        return yawController.getMeasuredYaw();
    }

    private static Pose2d poseOrNull() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        Pose2d pose = (robotPosition != null) ? robotPosition.getPose2d() : null;
        return isFinitePose(pose) ? pose : null;
    }

    private static Pose2d resolveGoal() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        Pose2d goal = (robotPosition != null) ? robotPosition.getGoalPose() : null;
        return isFinitePose(goal) ? goal : null;
    }

    private static boolean isFinitePose(Pose2d pose) {
        return pose != null
                && Double.isFinite(pose.position.x)
                && Double.isFinite(pose.position.y)
                && Double.isFinite(pose.heading.toDouble());
    }

    /** 本炮台指向球门两端点角平分线的车体相对方位角（GOAL 手动模式用） */
    double goalBodyYaw(Pose2d pose, Pose2d goal) {
        double yaw = AimGeometry.bisectorToGoalYaw(pose,
                AimGeometry.shooterGroundPos(pose, relPos()), goal,
                HypParams.GoalHalfWidthIn, FIELD_CENTER);
        if (!Double.isFinite(yaw)) {
            if (!Double.isFinite(lastGoalBodyYaw)) {
                lastGoalBodyYaw = yawController.getTargetYaw();
            }
            return lastGoalBodyYaw;
        }
        lastGoalBodyYaw = yaw;
        return yaw;
    }

    /** 单帧目标：本发射器本帧应使用的飞轮速度与俯仰 */
    private static final class Target {
        final int speed;
        final double pitch;

        Target(int speed, double pitch) {
            this.speed = speed;
            this.pitch = pitch;
        }
    }

    private Target resolveTarget(Shooter shooter, Shooter.ShotSolution sol,
                                 boolean forceRelease, boolean allowFire, boolean preloadEnabled) {
        if (forceRelease) {
            return new Target(sol.speed, sol.pitch);
        }
        if (!autoYawFeasible) {
            return new Target(shooter.getTargetSpeed(), shooter.getTargetPitch());
        }
        if (allowFire && sol.rangeValid) {
            return new Target(autoFireSpeed(sol.speed), sol.pitch);
        }
        return preloadFor(shooter, sol, preloadEnabled);
    }

    private static final double AUTO_SPEED_TRIM_MAX = 150.0;

    private static int autoFireSpeed(int solvedSpeed) {
        double trim = HypParams.autoFireSpeedTrim;
        trim = Math.max(-AUTO_SPEED_TRIM_MAX, Math.min(AUTO_SPEED_TRIM_MAX, trim));
        return Math.max(0, solvedSpeed + (int) Math.round(trim));
    }

    private Target preloadFor(Shooter shooter, Shooter.ShotSolution sol, boolean preloadEnabled) {
        Shooter.Params params = shooter.getParams();
        double minRange = params.pitchCot.minRange;
        double maxRange = params.pitchCot.maxRange;
        if (autoInNoShootArea || sol.range < minRange) {
            Shooter.ShotSolution near = shooter.solveAtRange(sol.yaw, minRange);
            int speed = preloadEnabled ? Math.min(near.speed, params.preSpeedMax) : 0;
            return new Target(speed, near.pitch);
        }
        if (sol.range > maxRange) {
            Shooter.ShotSolution far = shooter.solveAtRange(sol.yaw, maxRange);
            int speed = preloadEnabled ? params.preSpeedMax : 0;
            return new Target(speed, far.pitch);
        }
        int speed = preloadEnabled ? Math.min(sol.speed, params.preSpeedMax) : 0;
        return new Target(speed, sol.pitch);
    }

    /** 停止炮台：平转清状态，发射器停转并关闭扳机 */
    public void stop() {
        yawController.stop();
        shooter.stop();
        fireHoldTimeOverride = -1;

        aimSource = AimSource.NONE;
        autoYawFeasible = false;
        autoSolution = null;
        gate.clear();

        manualInitialized = false;
        manualAngle = 0;
        manualYawTarget = 0;
        lastManualTime = 0;
        lastGoalBodyYaw = Double.NaN;
        lastTrigger = false;
    }

    /** 输出遥测（调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        String p = getName() + " ";
        yawController.setTelemetry();
        shooter.setTelemetry();

        if (aimSource == AimSource.MANUAL) {
            telemetry.addLine("-- " + p + "turret manual aim --");
            telemetry.addData(p + "Manual yaw mode", manualYawMode);
            telemetry.addData(p + "Manual angle (deg)", "%.1f", Math.toDegrees(manualAngle));
            telemetry.addData(p + "Manual yaw target (deg)", "%.1f", Math.toDegrees(manualYawTarget));
        }

        if (aimSource == AimSource.AUTO) {
            telemetry.addLine("-- " + p + "turret auto aim --");
            telemetry.addData(p + "AutoYaw target (deg)", "%.1f", Math.toDegrees(autoYawTarget));
            telemetry.addData(p + "AutoYaw feasible", autoYawFeasible);
            telemetry.addData(p + "AutoYaw on target", yawController.isOnTarget());
            telemetry.addData(p + "Auto preload", autoPreloadEnabled);
            telemetry.addData(p + "Auto in no-shoot area", autoInNoShootArea);
            telemetry.addData(p + "Auto fired", gate.isFired());
            if (autoSolution != null) {
                telemetry.addData(p + "Auto range (in)", "%.1f", autoSolution.range);
                telemetry.addData(p + "Auto pitch", "%.3f", autoSolution.pitch);
                telemetry.addData(p + "Auto speed (tick/s)", autoSolution.speed);
            }
        }
    }
}
