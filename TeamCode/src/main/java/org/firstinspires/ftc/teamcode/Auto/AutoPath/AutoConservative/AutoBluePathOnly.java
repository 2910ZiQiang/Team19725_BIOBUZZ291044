package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoConservative;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.ParkInZoneAction;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.GoToUnvisitedEatPointAvoidHiveAction;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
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
 * 蓝队 PathOnly 自动程序 —— <b>第 1 组</b>（绕开 Hive · 仅底盘移动）。
 *
 * <p>原始版本：{@code AutoBlue}。本版本剥离所有 Sweeper / Turret / Shooter 逻辑，
 * 仅保留底盘移动与路径规划。所有 AutoAimAction / EatAction / LiftedSideAimShootAction
 * 均被跳过（no-op 状态，直接推进到下一状态）。
 *
 * <p><b>动作序列</b>：
 * <pre>
 *   (跳过开局发射) → 绕开 Hive 前往最近未访问取球点 → (跳过吃球)
 *     → 前往最近发射区域 → (跳过瞄准发射)
 *     → 再循环一次 → 自适应停靠
 * </pre>
 *
 * <p>状态机：{@code START_SHOOT → TO_EAT_POINT → EATING → TO_SHOOT_AREA → AIM_SHOOT → CYCLE_END → … → PARKING → STOP}
 */
@Config
@Autonomous(name = "ConservativeAutoBlue PathOnly", group = "AutoPath/AutoConservative")
public class AutoBluePathOnly extends LinearOpMode {

    /** 自动阶段状态机 */
    private enum AutoState {
        /** 起点（跳过自动瞄准发射） */
        START_SHOOT,
        /** 前往未访问取球点（绕开 Hive） */
        TO_EAT_POINT,
        /** 吃球（PathOnly：跳过） */
        EATING,
        /** 前往最近发射区域 */
        TO_SHOOT_AREA,
        /** 自动瞄准并发射（PathOnly：跳过） */
        AIM_SHOOT,
        /** 一个循环结束，决定继续还是停靠 */
        CYCLE_END,
        /** 自适应停靠 */
        PARKING,
        /** 结束 */
        STOP
    }

    /** 第二次及以后循环前往发射点时改为去第一发射区域（FtcDashboard 可实时改；init 时也可按 gamepad1.Y 切换） */
    public static boolean SECOND_CYCLE_FIRST_AREA = false;
    /** 循环数驱动发射区域切换模式（0=OFF, 1=EVEN, 2=ODD, 3=EVERY），init 时也可按 gamepad1.A 切换 */
    public static int AREA_CYCLE_MODE = 0;
    /** 「取球 → 吃球 → 最近发射区 → 瞄准发射」的循环次数，Dashboard 可实时调整 */
    public static int CYCLES = 2;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    /** 队伍颜色（蓝方，Limelight pipeline 1） */
    private final TeamColor teamColor = TeamColor.BLUE;

    /** 蓝队起始位姿 */
    private final Pose2d startPose = HypParams.startPoseBlue;

    /**
     * 当前预瞄准球门：实时读取 {@link RobotPosition#getGoalPose()}。
     */
    private Pose2d currentGoal() {
        return RobotPosition.getInstance().getGoalPose();
    }

    /** 当前状态，初始为起点 */
    private AutoState currentState = AutoState.START_SHOOT;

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

        telemetry.addData("Status", "Initialized (PathOnly)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "avoid Hive");
        telemetry.addData("Aim", "N/A (PathOnly)");
        telemetry.update();

        // ===== waitForStart 之前：gamepad1 的 Y 键切换「第二次循环是否改去第一发射区域」=====
        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("2nd Cycle First Area (gamepad1.Y)",
                    SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea());
            telemetry.addData("Area Cycle Mode (gamepad1.A)", AutoStartOptions.areaCycleModeName(areaCycleMode()));
            telemetry.update();
        }
        waitForStart();

        // 开局融合定位复位：MT1 视觉均值重设位姿（无有效观测则退回已知起点位姿）
        RobotPosition.getInstance().resetWithVisionAtStart(startPose, 12);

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
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, AutoParams.nearestSafePose(teamColor, pose, matchMs)));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }

            // ===== 动作队列空闲且未在脱困时，投递下一段动作 =====
            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (currentState) {
                    case START_SHOOT:
                        // PathOnly：跳过开局发射，直接去取球点
                        currentState = AutoState.TO_EAT_POINT;
                        break;

                    case TO_EAT_POINT:
                        actionRunner.add(new GoToUnvisitedEatPointAvoidHiveAction(teamColor, null));
                        currentState = AutoState.EATING;
                        break;

                    case EATING:
                        // PathOnly：跳过吃球
                        currentState = AutoState.TO_SHOOT_AREA;
                        break;

                    case TO_SHOOT_AREA:
                        boolean toFirst = false;
                        int mode = areaCycleMode();
                        if (mode != AutoStartOptions.AREA_CYCLE_MODE_OFF) {
                            int currentCycle = cyclesDone + 1;
                            boolean isEven = currentCycle % 2 == 0;
                            switch (mode) {
                                case AutoStartOptions.AREA_CYCLE_MODE_EVEN:  toFirst = isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_ODD:   toFirst = !isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_EVERY: toFirst = isEven; break;
                            }
                        } else if (cyclesDone >= 1 && secondCycleFirstArea()) {
                            toFirst = true;
                        }
                        int targetArea = toFirst ? GoToShootAreaAction.FIRST : GoToShootAreaAction.SECOND;
                        actionRunner.add(new GoToShootAreaAction(teamColor, targetArea, currentGoal(), false, null, null));
                        currentState = AutoState.AIM_SHOOT;
                        break;

                    case AIM_SHOOT:
                        // PathOnly：跳过自动瞄准与发射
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
                        currentState = AutoState.STOP;
                        break;

                    case STOP:
                    default:
                        break;
                }
            }

            actionRunner.update();

            telemetry.addData("State", currentState);
            telemetry.addData("Cycles done", cyclesDone + "/" + CYCLES);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("Active Zones", AutoParams.activeZoneNames(teamColor, matchMs));
            telemetry.addData("In Forbidden", conflict != null);
            telemetry.addData("In Forbidden Half", pose.position.y < 0);
            telemetry.addData("Escaping", zoneEscapeActive);
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.update();
        }

        // ===== 自动阶段结束：记录结束时刻的位姿，供手动阶段初始化时读回 =====
        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        // 确保底盘停稳
        chassis.stop();
        chassis.update(0, 0, 0);
    }

    /** 第二次及以后循环前往发射点时是否改去第一发射区域。 */
    private boolean secondCycleFirstArea() {
        return SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea();
    }

    /** 循环数驱动发射区域切换模式：优先用 AutoStartOptions（gamepad1.A），否则用本地 Dashboard 字段。 */
    private int areaCycleMode() {
        int opt = AutoStartOptions.getAreaCycleMode();
        return opt != AutoStartOptions.AREA_CYCLE_MODE_OFF ? opt : AREA_CYCLE_MODE;
    }

    /** 清空动作队列并投递自适应停靠（只执行一次）。 */
    private void startParking(ElapsedTime matchTime) {
        actionRunner.clear();
        actionRunner.add(new ParkInZoneAction(drive, teamColor, matchTime,
                HypParams.AUTONOMOUS_DURATION_MS,
                HypParams.PARK_TIME_THRESHOLD_MS));
        parkScheduled = true;
        currentState = AutoState.PARKING;
    }
}
