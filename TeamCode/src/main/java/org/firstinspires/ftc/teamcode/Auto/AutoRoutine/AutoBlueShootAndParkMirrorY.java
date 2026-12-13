package org.firstinspires.ftc.teamcode.Auto.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ChassisAimShootAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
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
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 蓝队极简自动 —— <b>原地发射 + 待机 + 最后 3s 停靠</b>（y 轴镜像起点）。
 *
 * <p>与 {@link AutoBlueShootAndPark} 行为完全一致，唯一区别是起始位姿为
 * {@link HypParams#startPoseBlueMirrorY}（(63.18, 12, π)，原起点 x 取反、heading 同步镜像），
 * 停靠点为 {@link HypParams#StopPoseBlueMirrorY}（(39, 63.18, 0)）。
 */
@Config
@Autonomous(name = "AutoBlueShootAndParkMirrorY", group = "AutoRoutine")
public class AutoBlueShootAndParkMirrorY extends LinearOpMode {

    /** START 后多少毫秒触发发射（Dashboard 可调）。默认 5s。 */
    public static long SHOOT_DELAY_MS = 5000;
    /** 开局连续发射的发数（Dashboard 可调） */
    public static int START_SHOTS = 4;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turret;

    /** 队伍颜色（蓝方） */
    private final TeamColor teamColor = TeamColor.BLUE;
    /** 蓝队起始位姿的 y 轴镜像：(41.3, 55, π) */
    private final Pose2d startPose = HypParams.startPoseBlueMirrorY;
    /** 蓝队 MirrorY 专用停靠位姿：(39, 63.18, 0)，与起点同侧且完全避开 HIVE 的 x 投影 */
    private final Pose2d stopPose = HypParams.StopPoseBlueMirrorY;

    /** 状态：IDLE 待机、SHOOTING 发射中、PARKING 停靠、STOP 结束 */
    private enum State { IDLE, SHOOTING, PARKING, STOP }
    private State state = State.IDLE;
    private int shotsFired = 0;
    private boolean parkScheduled = false;
    /** 是否正在执行禁区脱困（脱困期间不投递常规动作） */
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turret = new Turret(hardwareMap, telemetry);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Start Pose (MirrorY)", startPose);
        telemetry.addData("Shoot Delay (ms)", SHOOT_DELAY_MS);
        telemetry.addData("Route", "idle -> shoot -> idle -> park");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Auto Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.update();
        }
        waitForStart();

        // 开局融合定位复位：MT1 视觉均值重设位姿（无有效观测则退回已知起点位姿），
        // 之后的开局自动发射才会在正确位姿上瞄准、计算仰角与射速。
        RobotPosition.getInstance().resetWithVisionAtStart(startPose, 12);
        final boolean doShoot = AutoStartOptions.startShoot();

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && state != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            // 剩 3s → 调度停靠
            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                turret.stop();
                sweeper.setStop();
                sweeper.update();
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, stopPose, RoutineRoutes.outerLaneVia(teamColor, RobotPosition.getInstance().getPose2d(), stopPose)));
                parkScheduled = true;
                state = State.PARKING;
            }

            // ===== 盟友活动区（我方禁止活动区）守卫：闯入即中断当前动作并脱困 =====
            Pose2d guardPose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor, guardPose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                turret.stop();
                sweeper.setStop();
                sweeper.update();
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, AutoParams.nearestSafePose(teamColor, guardPose, matchMs),
                        RoutineRoutes.outerLaneVia(teamColor, guardPose, AutoParams.nearestSafePose(teamColor, guardPose, matchMs))));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }
            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (state) {
                    case IDLE:
                        if (doShoot && shotsFired < START_SHOTS && matchMs >= SHOOT_DELAY_MS) {
                            actionRunner.add(new ChassisAimShootAction(drive, turret, sweeper));
                            shotsFired = START_SHOTS;
                            state = State.SHOOTING;
                        }
                        break;

                    case SHOOTING:
                        state = State.IDLE;
                        break;

                    case PARKING:
                        // 停靠阶段炮台回正：yaw 朝车头 (0 rad)、两炮最低收纳仰角、飞轮停、扳机关
                        turret.updateStow();
                        state = State.STOP;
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
                turret.updateStow();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", state);
            telemetry.addData("Match(ms)", matchMs);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("Shots", shotsFired + "/" + START_SHOTS);
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            turret.setTelemetry();
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        sweeper.setStop();
        sweeper.update();
        turret.stop();
        chassis.stop();
        chassis.update(0, 0, 0);
    }
}
