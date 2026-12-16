package org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoOpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ParkInZoneAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoAimAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.EatAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToNearestShootAreaAvoidHiveAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToUnvisitedEatPointAvoidHiveAction;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.EatPointTracker;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 红队自动阶段主程序 —— <b>第 1 组</b>（绕开 Hive · 底盘不动瞄准）。
 *
 * <p><b>动作序列</b>：
 * <pre>
 *   起点原地自动瞄准发射 × {@link #START_SHOTS}（满预载）
 *     → 绕开 Hive 前往最近未访问取球点 → 吃球
 *     → 前往最近发射区域（途中三等分点面向 Hive 侧检查，偏离抬升侧则改道）→ 原地自动瞄准发射
 *     → 再循环一次 → 自适应停靠
 * </pre>
 *
 * <p><b>「最近发射区域」</b>由 {@code GoToNearestShootAreaAvoidHiveAction} 内部按
 * 「机器人到两个发射区域边界的最近距离」自动判定，无需在本类中指定区域序号。
 *
 * <p><b>非我方联盟半区</b>：红队 {@code y > 0} 视为禁入。全部途经点（Hive 外侧车道、
 * 取球点、发射区域）本身都在 {@code y < 0}，本类只把是否越界上报到遥测。
 *
 * <p><b>自适应停靠</b>：循环跑完或剩余时间降至 {@link HypParams#PARK_TIME_THRESHOLD_MS}（3 s）时，
 * 清空动作队列并改投 {@link ParkInZoneAction}。
 *
 * <p><b>盟友禁区守卫</b>：每帧查询 {@link AutoParams} 当前生效的盟友活动区，
 * 整机轮廓闯入时清空队列并改投「开到最近安全位姿」的脱困动作。
 *
 * <p>状态机：{@code START_SHOOT → TO_EAT_POINT → EATING → TO_SHOOT_AREA → AIM_SHOOT → CYCLE_END → … → PARKING → STOP}
 */
@Config
@Autonomous(name = "AutoRed", group = "Auto")
public class AutoRed extends LinearOpMode {

    /** 自动阶段状态机 */
    private enum AutoState {
        /** 起点原地连续瞄准发射 */
        START_SHOOT,
        /** 前往未访问取球点（绕开 Hive） */
        TO_EAT_POINT,
        /** 吃球 */
        EATING,
        /** 前往最近发射区域（途中三等分点检查抬升侧，必要时改道另一个发射区域） */
        TO_SHOOT_AREA,
        /** 自动瞄准并发射（底盘不动） */
        AIM_SHOOT,
        /** 一个循环结束，决定继续还是停靠 */
        CYCLE_END,
        /** 自适应停靠 */
        PARKING,
        /** 结束 */
        STOP
    }

    /** 起点连续发射的发数（等于预载球数），Dashboard 可实时调整 */
    public static int START_SHOTS = 4;
    /** 第二次及以后循环前往发射点时改为去第一发射区域（FtcDashboard 可实时改；init 时也可按 gamepad1.Y 切换） */
    public static boolean SECOND_CYCLE_FIRST_AREA = false;
    /** 循环数驱动发射区域切换模式：0=OFF（所有循环默认去第二发射区域）；1=EVEN（偶数次末尾切第一区域）；2=ODD（奇数次末尾切第一区域）；3=EVERY（每次都切，交替模式）。FtcDashboard 可实时改；init 时也可按 gamepad1.A 循环切换 */
    public static int AREA_CYCLE_MODE = 0;
    /** 「取球 → 吃球 → 最近发射区 → 瞄准发射」的循环次数，Dashboard 可实时调整 */
    public static int CYCLES = 2;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /** 队伍颜色（红方，Limelight pipeline 0） */
    private final TeamColor teamColor = TeamColor.RED;

    /** 红队起始位姿 */
    private final Pose2d startPose = HypParams.startPoseRed;

    /**
     * 当前预瞄准球门：实时读取 {@link RobotPosition#getGoalPose()}，
     * 与炮台自动瞄准（{@code Turret.update}）使用同一来源，
     * 由 HIVE 抬升侧自动切换 AudienceUp / AudienceDown。
     */
    private Pose2d currentGoal() {
        return RobotPosition.getInstance().getGoalPose();
    }

    /** 当前状态，初始为「起点连续发射」 */
    private AutoState currentState = AutoState.START_SHOOT;

    /** 起点已完成的发射数 */
    private int shotsFired = 0;

    /** 已完成的「取球-发射」循环数 */
    private int cyclesDone = 0;

    /** 是否已投递自适应停靠动作（保证只投递一次） */
    private boolean parkScheduled = false;

    /** 是否正在执行「脱离盟友禁区」的动作（期间暂停常规动作投递） */
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();

        // 初始化底盘与定位：Chassis 内部完成 RobotPosition 初始化（含 Limelight + 自适应 EKF）
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "avoid Hive");
        telemetry.addData("Aim", "turret only (chassis still)");
        telemetry.update();

        // ===== waitForStart 之前：gamepad1 的 X 键切换「开局是否先发射」（默认 true）=====
        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Start Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.addData("2nd Cycle First Area (gamepad1.Y)",
                    SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea());
            telemetry.addData("Area Cycle Mode (gamepad1.A)",
                    AutoStartOptions.areaCycleModeName(areaCycleMode()));
            telemetry.update();
        }
        waitForStart();

        // 开局融合定位复位：MT1 视觉均值重设位姿（无有效观测则退回已知起点位姿），
        // 之后的开局自动发射才会在正确位姿上瞄准、计算仰角与射速。
        RobotPosition.getInstance().resetWithVisionAtStart(startPose, 12);
        final boolean startShoot = AutoStartOptions.startShoot();

        // ===== 自动阶段开始：清空上一局遗留状态 =====
        RobotStateStore.clear();
        EatPointTracker.clear();

        // 比赛计时从 START 按下后开始（自适应停靠共用同一个计时器）
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && currentState != AutoState.STOP) {
            // 更新位姿（每帧唯一一次推进定位器）
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            // ===== 规定时间前 3 秒：中断当前动作，转入自适应停靠 =====
            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                startParking(matchTime);
            }

            // ===== 盟友活动区（我方禁止活动区）守卫 =====
            Pose2d pose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor, pose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                turretBig.stop();
                turretSmall.stop();
                sweeper.setStop();
                sweeper.update();
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, AutoParams.nearestSafePose(teamColor, pose, matchMs)));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }

            // ===== 动作队列空闲且未在脱困时，投递下一段动作 =====
            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (currentState) {
                    case START_SHOOT:
                        if (startShoot && shotsFired < START_SHOTS) {
                            actionRunner.add(AutoAimAction.opening(drive, turretBig, turretSmall, sweeper));
                            shotsFired = START_SHOTS;
                        } else {
                            currentState = AutoState.TO_EAT_POINT;
                        }
                        break;

                    case TO_EAT_POINT:
                        actionRunner.add(new GoToUnvisitedEatPointAvoidHiveAction(teamColor, sweeper));
                        currentState = AutoState.EATING;
                        break;

                    case EATING:
                        actionRunner.add(new EatAction(sweeper));
                        currentState = AutoState.TO_SHOOT_AREA;
                        break;

                    case TO_SHOOT_AREA:
                        sweeper.raiseShovelIfNotUp();  // 前往发射区域途中升起铲子（已升起则不改变）
                        boolean toFirst = false;
                        int mode = areaCycleMode();
                        if (mode != AutoStartOptions.AREA_CYCLE_MODE_OFF) {
                            int currentCycle = cyclesDone + 1;  // 状态机：cyclesDone 初始 0，CYCLE_END 后 ++
                            boolean isEven = currentCycle % 2 == 0;
                            switch (mode) {
                                case AutoStartOptions.AREA_CYCLE_MODE_EVEN:
                                    toFirst = isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_ODD:
                                    toFirst = !isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_EVERY:
                                    toFirst = isEven; break;  // 交替模式（奇数次 SECOND、偶数次 FIRST）
                            }
                        } else if (cyclesDone >= 1 && secondCycleFirstArea()) {
                            toFirst = true;
                        }
                        int targetArea = toFirst ? GoToShootAreaAction.FIRST : GoToShootAreaAction.SECOND;
                        actionRunner.add(new GoToShootAreaAction(teamColor, targetArea, currentGoal(), false, turretBig, turretSmall));  // avoid Hive=false 即绕外侧
                        currentState = AutoState.AIM_SHOOT;
                        break;

                    case AIM_SHOOT:
                        sweeper.raiseShovelIfNotUp();  // 到达发射位置后升起铲子（已升起则不改变）
                        actionRunner.add(new AutoAimAction(drive, turretBig, turretSmall, sweeper));
                        currentState = AutoState.CYCLE_END;
                        break;

                    case CYCLE_END:
                        cyclesDone++;
                        if (cyclesDone >= CYCLES) {
                            startParking(matchTime);
                        } else {
                            currentState = AutoState.TO_EAT_POINT;
                        }
                        break;

                    case PARKING:
                        sweeper.raiseShovelIfNotUp();  // 两次循环结束后升起铲子（已升起则不改变）
                        // 停靠阶段炮台回正：yaw 朝车头 (0 rad)、两炮最低收纳仰角、飞轮停、扳机关
                        turretBig.updateStow();
                        turretSmall.updateStow();
                        currentState = AutoState.STOP;
                        break;

                    case STOP:
                    default:
                        break;
                }
            }

            actionRunner.update();

            // 停靠阶段炮台复位：停靠一旦调度，每帧都把炮台压回收纳姿态。
            // 只在 PARKING 状态里下发一帧是无效的——停靠行驶全程炮台会保持瞄准位姿，
            // 而最后一帧的回正又会立刻被收尾的 turret.stop() / 循环退出吞掉
            // （yaw 是位置闭环，功率一归零就停在原处，只有舵机俯仰会被保持）。
            if (parkScheduled) {
                turretBig.updateStow();
                turretSmall.updateStow();
            }

            telemetry.addData("State", currentState);
            telemetry.addData("Shots fired", shotsFired + "/" + START_SHOTS);
            telemetry.addData("Cycles done", cyclesDone + "/" + CYCLES);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("Active Zones", AutoParams.activeZoneNames(teamColor, matchMs));
            telemetry.addData("In Forbidden", conflict != null);
            telemetry.addData("In Forbidden Half", pose.position.y > 0);
            telemetry.addData("Escaping", zoneEscapeActive);
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            turretBig.setTelemetry();
            turretSmall.setTelemetry();
            telemetry.update();
        }

        // ===== 自动阶段结束：记录结束时刻的位姿，供手动阶段初始化时读回 =====
        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        // 确保底盘、集球器与炮台停稳
        sweeper.setStop();
        sweeper.update();
        turretBig.stop();
        turretSmall.stop();
        chassis.stop();
        chassis.update(0, 0, 0);
    }

    /** 第二次及以后循环前往发射点时是否改去第一发射区域。 */
    private boolean secondCycleFirstArea() {
        return SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea();
    }

    /** AREA_CYCLE_MODE 合并值（OpMode 静态字段 或 AutoStartOptions）。 */
    private int areaCycleMode() {
        int opt = AutoStartOptions.getAreaCycleMode();
        return opt != AutoStartOptions.AREA_CYCLE_MODE_OFF ? opt : AREA_CYCLE_MODE;
    }

    /** 清空动作队列并投递自适应停靠（只执行一次）。 */
    private void startParking(ElapsedTime matchTime) {
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        actionRunner.add(new ParkInZoneAction(drive, teamColor, matchTime,
                HypParams.AUTONOMOUS_DURATION_MS,
                HypParams.PARK_TIME_THRESHOLD_MS));
        parkScheduled = true;
        currentState = AutoState.PARKING;
    }
}
