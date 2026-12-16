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
 * 红队 PathOnly 自动程序（<b>激进版：仅底盘移动，单条轨迹语义</b>）。
 *
 * <p>原始版本：{@code AutoRedContinuous}。本版本剥离所有 Sweeper / Turret / Shooter 逻辑。
 * 原始 {@code ContinuousRouteAction} 内部组合了吃球与瞄准发射，PathOnly 版本将其拆解为
 * 两个独立的移动 Action：先去取球点，再去发射区域（跳过吃球与瞄准）。
 *
 * <p>原始 {@code ContinuousRouteAction} 第二段默认经 Hive 正下方，本版本保持一致。
 */
@Config
@Autonomous(name = "ConservativeAutoRedContinuous PathOnly", group = "AutoPath/AutoConservative")
public class AutoRedContinuousPathOnly extends LinearOpMode {

    /** 第二次及以后循环前往发射点时改为去第一发射区域（FtcDashboard 可实时改；init 时也可按 gamepad1.Y 切换） */
    public static boolean SECOND_CYCLE_FIRST_AREA = false;
    /** 循环数驱动发射区域切换模式（0=OFF, 1=EVEN, 2=ODD, 3=EVERY），init 时也可按 gamepad1.A 切换 */
    public static int AREA_CYCLE_MODE = 0;

    private enum AutoState {
        /** 执行一个完整周期（仅底盘移动：取球点 → 发射区域） */
        CYCLE,
        /** 自适应停靠 */
        PARKING,
        /** 结束 */
        STOP
    }

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    private final TeamColor teamColor = TeamColor.RED;
    private final Pose2d startPose = HypParams.startPoseRed;

    /**
     * 当前预瞄准球门：实时读取 {@link RobotPosition#getGoalPose()}。
     */
    private Pose2d currentGoal() {
        return RobotPosition.getInstance().getGoalPose();
    }

    private AutoState currentState = AutoState.CYCLE;
    /** 已完成周期数（首个周期在循环外投递） */
    private int cycleCount = 1;
    private boolean parkScheduled = false;
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose);
        drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Mode", "Continuous (path only)");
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

        RobotStateStore.clear();
        EatPointTracker.clear();
        ElapsedTime matchTime = new ElapsedTime();

        // ===== 开局发射 PathOnly：跳过 =====
        // 首个周期：取球点 → 发射区域
        actionRunner.add(new GoToUnvisitedEatPointAvoidHiveAction(teamColor, null));
        actionRunner.add(new GoToShootAreaAction(teamColor,
                computeTargetAreaForCycle(cycleCount), currentGoal(), true, null, null));

        while (opModeIsActive() && currentState != AutoState.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            // T-3s 转入自适应停靠
            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                actionRunner.clear();
                actionRunner.add(new ParkInZoneAction(drive, teamColor, matchTime,
                        HypParams.AUTONOMOUS_DURATION_MS,
                        HypParams.PARK_TIME_THRESHOLD_MS));
                parkScheduled = true;
                currentState = AutoState.PARKING;
            }

            // 盟友禁区守卫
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

            // 队列空闲且未脱困时，投递下一周期
            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (currentState) {
                    case CYCLE:
                        actionRunner.add(new GoToUnvisitedEatPointAvoidHiveAction(teamColor, null));
                        actionRunner.add(new GoToShootAreaAction(teamColor,
                                computeTargetAreaForCycle(cycleCount), currentGoal(), true, null, null));
                        cycleCount++;
                        break;
                    case PARKING:
                        currentState = AutoState.STOP;
                        break;
                    default:
                        break;
                }
            }

            actionRunner.update();

            telemetry.addData("State", currentState);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("Active Zones", AutoParams.activeZoneNames(teamColor, matchMs));
            telemetry.addData("In Forbidden", conflict != null);
            telemetry.addData("Escaping", zoneEscapeActive);
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());
        chassis.stop();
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

    /** 根据循环序号（从 1 起）计算本次周期的目标发射区域序号（FIRST 或 SECOND）。 */
    private int computeTargetAreaForCycle(int cycleCount) {
        boolean toFirst = false;
        int mode = areaCycleMode();
        if (mode != AutoStartOptions.AREA_CYCLE_MODE_OFF) {
            boolean isEven = cycleCount % 2 == 0;
            switch (mode) {
                case AutoStartOptions.AREA_CYCLE_MODE_EVEN:  toFirst = isEven; break;
                case AutoStartOptions.AREA_CYCLE_MODE_ODD:   toFirst = !isEven; break;
                case AutoStartOptions.AREA_CYCLE_MODE_EVERY: toFirst = isEven; break;
            }
        } else if (cycleCount >= 2 && secondCycleFirstArea()) {
            toFirst = true;
        }
        return toFirst ? GoToShootAreaAction.FIRST : GoToShootAreaAction.SECOND;
    }
}
