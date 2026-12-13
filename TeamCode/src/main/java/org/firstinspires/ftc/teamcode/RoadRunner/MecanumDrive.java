package org.firstinspires.ftc.teamcode.RoadRunner;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.*;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.HolonomicController;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.TimeTurn;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.DownsampledWriter;
import com.acmerobotics.roadrunner.ftc.Encoder;
import com.acmerobotics.roadrunner.ftc.FlightRecorder;
import com.acmerobotics.roadrunner.ftc.LazyHardwareMapImu;
import com.acmerobotics.roadrunner.ftc.LazyImu;
import com.acmerobotics.roadrunner.ftc.LynxFirmware;
import com.acmerobotics.roadrunner.ftc.LynxFirmwareVersion;
import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.RoadRunner.messages.DriveCommandMessage;
import org.firstinspires.ftc.teamcode.RoadRunner.messages.MecanumCommandMessage;
import org.firstinspires.ftc.teamcode.RoadRunner.messages.MecanumLocalizerInputsMessage;
import org.firstinspires.ftc.teamcode.RoadRunner.messages.PoseMessage;

import java.lang.Math;
import java.util.Arrays;
import java.util.LinkedList;
import java.util.List;

/**
 * Mecanum 驱动实现类，用于控制采用 Mecanum 轮的机器人
 * 提供了完整的轨迹跟随、姿态控制和定位功能
 * 
 * 主要功能：
 * 1. 基于编码器和 IMU 的轮式定位
 * 2. 轨迹规划和跟随
 * 3. 机器人姿态控制
 * 4. 电机驱动和速度控制
 * 5. 实时数据记录和可视化
 */
@Config
public final class MecanumDrive {
    /**
     * Mecanum 驱动的参数配置类
     * 包含了机器人硬件和控制相关的所有参数
     */
    public static class Params {
        // IMU 安装方向参数
        // TODO: 根据实际硬件安装情况填写这些值
        //   参考 https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html?highlight=imu#physical-hub-mounting
        public RevHubOrientationOnRobot.LogoFacingDirection logoFacingDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        public RevHubOrientationOnRobot.UsbFacingDirection usbFacingDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD;

        // 驱动模型参数
        public double inPerTick = 0.001999;
        public double lateralInPerTick = inPerTick;
        public double trackWidthTicks = 5769.302607716144;

        // 电机前馈参数（tick 单位）
        public double kS = 1.1492249729462065;
        public double kV = 0.0003562855020852027;
        public double kA = 0.00007;

        // 路径规划参数（英寸单位）
        // 这三者共同决定自动轨迹的时间最优梯形速度曲线：以 maxProfileAccel 加速到
        // maxWheelVel、中间保持 maxWheelVel 巡航、再以 |minProfileAccel| 减速到停止。
        // 默认值仅为起始基准（模板值），必须用标定 OpMode 迭代到打滑/跟踪发散前的最快值。
        public double maxWheelVel = 60;
        // 减速上限与加速对称（-maxProfileAccel），保证「以最短时间、最快速度停止」；
        // 若实测刹车强于起步，可把该值调到比 -maxProfileAccel 更大（更负）。
        public double minProfileAccel = -60;
        public double maxProfileAccel = 60;

        // 转向规划参数（弧度单位）
        // 同样参与时间最优曲线：转向段以 maxAngAccel 加速到 maxAngVel。
        public double maxAngVel = Math.PI;
        public double maxAngAccel = Math.PI;

        // 路径控制器增益
        public double axialGain = 20;
        public double lateralGain = 10;
        public double headingGain = 15;

        public double axialVelGain = 1.9;
        public double lateralVelGain = 1.5;
        public double headingVelGain = 0.5;
    }

    /**
     * 全局参数实例，可通过 FTC Dashboard 实时调整
     */
    public static Params PARAMS = new Params();

    /** 自动阶段轨迹的速度 / 加速度绝对值上限，较低以减小打滑 */
    public static final double AUTO_PROFILE_LIMIT = 60;
    /** 手动阶段轨迹的速度 / 加速度绝对值上限 */
    public static final double TELEOP_PROFILE_LIMIT = 80;

    /** 在创建 MecanumDrive 前调用：恢复自动阶段的 60 限制，避免沿用上一局的手动设置。 */
    public static void useAutoProfile() {
        setProfileLimit(AUTO_PROFILE_LIMIT);
    }

    /** 在创建 MecanumDrive 前调用：应用手动阶段的 80 限制。 */
    public static void useTeleOpProfile() {
        setProfileLimit(TELEOP_PROFILE_LIMIT);
    }

    private static void setProfileLimit(double limit) {
        PARAMS.maxWheelVel = limit;
        PARAMS.minProfileAccel = -limit;
        PARAMS.maxProfileAccel = limit;
    }

    /**
     * Mecanum 轮运动学模型
     */
    public final MecanumKinematics kinematics = new MecanumKinematics(
            PARAMS.inPerTick * PARAMS.trackWidthTicks, PARAMS.inPerTick / PARAMS.lateralInPerTick);

    /**
     * 默认转向约束
     */
    public final TurnConstraints defaultTurnConstraints = new TurnConstraints(
            PARAMS.maxAngVel, -PARAMS.maxAngAccel, PARAMS.maxAngAccel);
    
    /**
     * 默认速度约束
     */
    public final VelConstraint defaultVelConstraint =
            new MinVelConstraint(Arrays.asList(
                    kinematics.new WheelVelConstraint(PARAMS.maxWheelVel),
                    new AngularVelConstraint(PARAMS.maxAngVel)
            ));
    
    /**
     * 默认加速度约束
     */
    public final AccelConstraint defaultAccelConstraint =
            new ProfileAccelConstraint(PARAMS.minProfileAccel, PARAMS.maxProfileAccel);

    /**
     * 四个驱动电机
     */
    public final DcMotorEx leftFront, leftBack, rightBack, rightFront;

    /**
     * 电压传感器，用于电机电压补偿
     */
    public final VoltageSensor voltageSensor;

    /**
     * 延迟初始化的 IMU 传感器
     */
    public final LazyImu lazyImu;

    /**
     * 定位器实例
     */
    public final Localizer localizer;

    /**
     * 最近一次 {@link #updatePoseEstimate()} 推进定位器得到的速度估计。
     * 轨迹 / 转向 Action 复用该缓存值而不再次推进定位器，
     * 保证定位器（尤其是带视觉观测的 EKF）每帧只被更新一次。
     */
    private PoseVelocity2d lastVelocity = new PoseVelocity2d(new Vector2d(0, 0), 0);

    /** 定位器推进序号：{@link #updatePoseEstimate()} 每推进一次自增 */
    private long poseUpdateSeq = 0;

    /** Action 上一次观察到的推进序号，用于判断本帧是否已有人推进过定位器 */
    private long poseUpdateSeqSeenByAction = 0;

    /**
     * 场地图上「实际运动路径」最多保留的采样点数（FTC Dashboard 可调）。
     * 50 Hz 主循环下 2000 点约覆盖 40 s，足够整段自动阶段。
     */
    public static int POSE_HISTORY_MAX = 2000;

    /**
     * 「实际运动路径」相邻采样点的最小位移（英寸）。
     * 位移小于该值的帧不记录，避免机器人原地（瞄准 / 吃球 / 待机）时用静止点
     * 把真实路径挤出历史。
     */
    public static double POSE_HISTORY_MIN_STEP_IN = 0.5;

    /**
     * 位姿历史记录：机器人的实际运动路径，用于在 FTC Dashboard 场地图上实时绘制
     */
    private final LinkedList<Pose2d> poseHistory = new LinkedList<>();

    /**
     * 数据记录器，用于记录估计位姿
     */
    private final DownsampledWriter estimatedPoseWriter = new DownsampledWriter("ESTIMATED_POSE", 50_000_000);
    
    /**
     * 数据记录器，用于记录目标位姿
     */
    private final DownsampledWriter targetPoseWriter = new DownsampledWriter("TARGET_POSE", 50_000_000);
    
    /**
     * 数据记录器，用于记录驱动命令
     */
    private final DownsampledWriter driveCommandWriter = new DownsampledWriter("DRIVE_COMMAND", 50_000_000);
    
    /**
     * 数据记录器，用于记录 Mecanum 命令
     */
    private final DownsampledWriter mecanumCommandWriter = new DownsampledWriter("MECANUM_COMMAND", 50_000_000);

    /**
     * 基于驱动电机编码器和 IMU 的定位器实现
     */
    public class DriveLocalizer implements Localizer {
        /**
         * 四个电机的编码器
         */
        public final Encoder leftFront, leftBack, rightBack, rightFront;
        
        /**
         * IMU 传感器
         */
        public final IMU imu;

        /**
         * 上次编码器位置
         */
        private int lastLeftFrontPos, lastLeftBackPos, lastRightBackPos, lastRightFrontPos;
        
        /**
         * 上次航向角
         */
        private Rotation2d lastHeading;
        
        /**
         * 初始化标志
         */
        private boolean initialized;
        
        /**
         * 当前位姿
         */
        private Pose2d pose;

        /**
         * 构造函数
         * @param pose 初始位姿
         */
        public DriveLocalizer(Pose2d pose) {
            // 初始化编码器
            leftFront = new OverflowEncoder(new RawEncoder(MecanumDrive.this.leftFront));
            leftBack = new OverflowEncoder(new RawEncoder(MecanumDrive.this.leftBack));
            rightBack = new OverflowEncoder(new RawEncoder(MecanumDrive.this.rightBack));
            rightFront = new OverflowEncoder(new RawEncoder(MecanumDrive.this.rightFront));

            // 获取 IMU 实例
            imu = lazyImu.get();

            // TODO: 如果需要，反转编码器方向
            //   leftFront.setDirection(DcMotorSimple.Direction.REVERSE);

            this.pose = pose;
        }

        /**
         * 设置当前位姿
         * @param pose 要设置的位姿
         */
        @Override
        public void setPose(Pose2d pose) {
            this.pose = pose;
        }

        /**
         * 获取当前位姿
         * @return 当前位姿
         */
        @Override
        public Pose2d getPose() {
            return pose;
        }

        /**
         * 更新位姿估计
         * @return 当前速度估计
         */
        @Override
        public PoseVelocity2d update() {
            // 获取编码器位置和速度
            PositionVelocityPair leftFrontPosVel = leftFront.getPositionAndVelocity();
            PositionVelocityPair leftBackPosVel = leftBack.getPositionAndVelocity();
            PositionVelocityPair rightBackPosVel = rightBack.getPositionAndVelocity();
            PositionVelocityPair rightFrontPosVel = rightFront.getPositionAndVelocity();

            // 获取 IMU 角度
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();

            // 记录本地化输入数据
            FlightRecorder.write("MECANUM_LOCALIZER_INPUTS", new MecanumLocalizerInputsMessage(
                    leftFrontPosVel, leftBackPosVel, rightBackPosVel, rightFrontPosVel, angles));

            // 计算航向角
            Rotation2d heading = Rotation2d.exp(angles.getYaw(AngleUnit.RADIANS));

            // 初始化处理
            if (!initialized) {
                initialized = true;

                // 记录初始编码器位置
                lastLeftFrontPos = leftFrontPosVel.position;
                lastLeftBackPos = leftBackPosVel.position;
                lastRightBackPos = rightBackPosVel.position;
                lastRightFrontPos = rightFrontPosVel.position;

                // 记录初始航向角
                lastHeading = heading;

                // 返回零速度
                return new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0);
            }

            // 计算航向角变化
            double headingDelta = heading.minus(lastHeading);
            
            // 使用运动学模型计算机器人运动
            Twist2dDual<Time> twist = kinematics.forward(new MecanumKinematics.WheelIncrements<>(
                    new DualNum<Time>(new double[]{
                            (leftFrontPosVel.position - lastLeftFrontPos),
                            leftFrontPosVel.velocity,
                    }).times(PARAMS.inPerTick),
                    new DualNum<Time>(new double[]{
                            (leftBackPosVel.position - lastLeftBackPos),
                            leftBackPosVel.velocity,
                    }).times(PARAMS.inPerTick),
                    new DualNum<Time>(new double[]{
                            (rightBackPosVel.position - lastRightBackPos),
                            rightBackPosVel.velocity,
                    }).times(PARAMS.inPerTick),
                    new DualNum<Time>(new double[]{
                            (rightFrontPosVel.position - lastRightFrontPos),
                            rightFrontPosVel.velocity,
                    }).times(PARAMS.inPerTick)
            ));

            // 更新上次编码器位置
            lastLeftFrontPos = leftFrontPosVel.position;
            lastLeftBackPos = leftBackPosVel.position;
            lastRightBackPos = rightBackPosVel.position;
            lastRightFrontPos = rightFrontPosVel.position;

            // 更新上次航向角
            lastHeading = heading;

            // 更新位姿
            pose = pose.plus(new Twist2d(
                    twist.line.value(),
                    headingDelta
            ));

            // 返回速度估计
            return twist.velocity().value();
        }
    }

    /**
     * RoadRunner 要求的最低 Lynx 固件版本。与 {@code LynxFirmware} 内部常量保持同一要求。
     */
    private static final LynxFirmwareVersion MIN_LYNX_FIRMWARE = new LynxFirmwareVersion(1, 8, 2);

    /** 固件检查整进程只做一次（hub 不响应时每次查询都要等超时，重复查会拖慢每个 OpMode 启动） */
    private static boolean firmwareChecked = false;

    /**
     * 检查 Lynx 模块固件版本，替代 {@link LynxFirmware#throwIfModulesAreOutdated}。
     *
     * <p><b>原因</b>：{@code LynxModule.getNullableFirmwareVersionString()} 会<b>实时下发
     * {@code LynxReadVersionStringCommand}</b>（v11/v12 实现完全一致）。当 hub 通信异常、
     * 握手未完成或固件不应答该命令时返回 {@code null}；RoadRunner 0.1.25 把 {@code null}
     * 当成"版本过旧"直接抛 {@code RuntimeException}，表现为
     * {@code "Control Hub: (unparseable) null"} —— 掩盖了真正的"hub 不响应"问题。
     *
     * <p><b>策略</b>：能解析出版本时仍严格执行"≥ 1.8.2"，解析不出时只记录警告并继续运行
     * （不阻断 OpMode 初始化）。真正的固件过旧仍会抛异常，不会被放过。
     *
     * <p><b>只查一次</b>：hub 不响应时每个模块的查询都会等满 Lynx 命令超时并重试，
     * 每次构造 drive 都查会让每个 OpMode 启动额外停顿数秒；这里整进程只查一次。
     */
    private static void checkLynxFirmware(HardwareMap hardwareMap) {
        if (firmwareChecked) {
            return;
        }
        firmwareChecked = true;
        StringBuilder outdated = new StringBuilder();
        StringBuilder unreadable = new StringBuilder();
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            String name = moduleName(hardwareMap, module);
            String raw;
            try {
                raw = module.getNullableFirmwareVersionString();
            } catch (RuntimeException e) {
                // 旧固件不认识 LynxReadVersionStringCommand 时可能直接 NAK/超时抛异常，
                // 不能让日志查询反过来阻断 OpMode 初始化
                unreadable.append("\n    ").append(name).append(": (query failed) ")
                        .append(e.getClass().getSimpleName());
                continue;
            }
            LynxFirmwareVersion version = LynxFirmware.parse(raw);
            if (version == null) {
                unreadable.append("\n    ").append(name).append(": (unreadable) ").append(raw);
            } else if (version.compareTo(MIN_LYNX_FIRMWARE) < 0) {
                outdated.append("\n    ").append(name).append(": ").append(version);
            }
        }
        if (outdated.length() > 0) {
            throw new RuntimeException("One or more of the attached Lynx modules has outdated firmware"
                    + "\nMandatory minimum firmware version for Road Runner: " + MIN_LYNX_FIRMWARE
                    + outdated);
        }
        if (unreadable.length() > 0) {
            RobotLog.ww("RoadRunner",
                    "Lynx 固件版本读取失败（SDK 12 实时查询返回 null），已跳过版本校验："
                            + unreadable + "\n若机器人行为异常，请用 REV Hardware Client 更新 hub 固件。");
        }
    }

    /** 取模块在硬件配置中的名字（失败时退回类名），仅用于日志。 */
    private static String moduleName(HardwareMap hardwareMap, LynxModule module) {
        try {
            java.util.Set<String> names = hardwareMap.getNamesOf(module);
            if (names != null && !names.isEmpty()) {
                return names.iterator().next();
            }
        } catch (RuntimeException ignored) {
            // 名字只用于日志，取不到不影响逻辑
        }
        return module.getClass().getSimpleName();
    }

    /**
     * 构造函数：使用外部 Localizer（如 EKFLocalizer），并校验 Lynx 固件版本
     * （能读到版本才严格比较，读不到只告警，不阻断初始化）。
     *
     * @param hardwareMap 硬件映射
     * @param localizer   外部定位器实例
     */
    public MecanumDrive(HardwareMap hardwareMap, Localizer localizer) {
        // 检查 Lynx 模块固件（SDK 12：读不到版本时只告警，不再误判为过旧）
        checkLynxFirmware(hardwareMap);

        // 设置所有 Lynx 模块的缓存模式
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // TODO: 确保你的配置中有这些名称的电机（或修改它们）
        //   参考 https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        leftFront = hardwareMap.get(DcMotorEx.class, "fL");
        leftBack = hardwareMap.get(DcMotorEx.class, "bL");
        rightBack = hardwareMap.get(DcMotorEx.class, "bR");
        rightFront = hardwareMap.get(DcMotorEx.class, "fR");
        // 显式设置所有电机方向，确保运动学模型与物理方向一致
        // 标准配置：左侧 FORWARD，右侧 REVERSE
        // 如果 X 前进时偏向某一侧，优先用 MecanumMotorDirectionDebugger 排查
        // 哪个电机方向反了，对应改为 REVERSE/FORWARD
        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);

        // 设置电机零功率行为为制动
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // TODO: 确保你的配置中有这个名称的 IMU（可以是 BNO 或 BHI）
        //   参考 https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        lazyImu = new LazyHardwareMapImu(hardwareMap, "imu", new RevHubOrientationOnRobot(
                PARAMS.logoFacingDirection, PARAMS.usbFacingDirection));

        // 获取电压传感器
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // 使用外部传入的 Localizer
        this.localizer = localizer;

        // 记录参数
        FlightRecorder.write("MECANUM_PARAMS", PARAMS);
    }

    /**
     * 构造函数 — 使用内置轮式里程计定位器（向后兼容）。
     * @param hardwareMap 硬件映射
     * @param pose 初始位姿
     */
    public MecanumDrive(HardwareMap hardwareMap, Pose2d pose) {
        // 检查 Lynx 模块固件（SDK 12：读不到版本时只告警，不再误判为过旧）
        checkLynxFirmware(hardwareMap);

        // 设置所有 Lynx 模块的缓存模式
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // TODO: 确保你的配置中有这些名称的电机（或修改它们）
        //   参考 https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        leftFront = hardwareMap.get(DcMotorEx.class, "fL");
        leftBack = hardwareMap.get(DcMotorEx.class, "bL");
        rightBack = hardwareMap.get(DcMotorEx.class, "bR");
        rightFront = hardwareMap.get(DcMotorEx.class, "fR");
        // 显式设置所有电机方向，确保运动学模型与物理方向一致
        // 标准配置：左侧 FORWARD，右侧 REVERSE
        // 如果 X 前进时偏向某一侧，优先用 MecanumMotorDirectionDebugger 排查
        // 哪个电机方向反了，对应改为 REVERSE/FORWARD
        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);


        // 设置电机零功率行为为制动
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // TODO: 如果需要，反转电机方向
        //   leftFront.setDirection(DcMotorSimple.Direction.REVERSE);

        // TODO: 确保你的配置中有这个名称的 IMU（可以是 BNO 或 BHI）
        //   参考 https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        lazyImu = new LazyHardwareMapImu(hardwareMap, "imu", new RevHubOrientationOnRobot(
                PARAMS.logoFacingDirection, PARAMS.usbFacingDirection));

        // 获取电压传感器
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // 初始化定位器（Pinpoint 里程计；构造时对共享设备执行一次 resetPosAndIMU）
        localizer =  new PinpointLocalizer(hardwareMap, PARAMS.inPerTick, pose);

        // 记录参数
        FlightRecorder.write("MECANUM_PARAMS", PARAMS);
    }

    /**
     * 设置驱动功率
     * @param powers 机器人速度向量
     */
    public void setDrivePowers(PoseVelocity2d powers) {
        // 计算轮速
        MecanumKinematics.WheelVelocities<Time> wheelVels = new MecanumKinematics(1).inverse(
                PoseVelocity2dDual.constant(powers, 1));

        // 计算最大功率幅度，用于归一化
        double maxPowerMag = 1;
        for (DualNum<Time> power : wheelVels.all()) {
            maxPowerMag = Math.max(maxPowerMag, power.value());
        }

        // 设置电机功率
        leftFront.setPower(wheelVels.leftFront.get(0) / maxPowerMag);
        leftBack.setPower(wheelVels.leftBack.get(0) / maxPowerMag);
        rightBack.setPower(wheelVels.rightBack.get(0) / maxPowerMag);
        rightFront.setPower(wheelVels.rightFront.get(0) / maxPowerMag);
    }

    /**
     * 轨迹跟随动作
     */
    public final class FollowTrajectoryAction implements Action {
        /**
         * 时间轨迹
         */
        public final TimeTrajectory timeTrajectory;
        
        /**
         * 开始时间戳
         */
        private double beginTs = -1;

        /**
         * 轨迹的 x 和 y 坐标点，用于绘制
         */
        private final double[] xPoints, yPoints;

        /**
         * 构造函数
         * @param t 时间轨迹
         */
        public FollowTrajectoryAction(TimeTrajectory t) {
            timeTrajectory = t;

            // 生成轨迹点，用于绘制
            List<Double> disps = com.acmerobotics.roadrunner.Math.range(
                    0, t.path.length(),
                    Math.max(2, (int) Math.ceil(t.path.length() / 2)));
            xPoints = new double[disps.size()];
            yPoints = new double[disps.size()];
            for (int i = 0; i < disps.size(); i++) {
                Pose2d p = t.path.get(disps.get(i), 1).value();
                xPoints[i] = p.position.x;
                yPoints[i] = p.position.y;
            }
        }

        /**
         * 执行动作
         * @param p 遥测数据包
         * @return 是否继续执行
         */
        @Override
        public boolean run(@NonNull TelemetryPacket p) {
            double t;
            // 初始化开始时间
            if (beginTs < 0) {
                beginTs = Actions.now();
                t = 0;
            } else {
                t = Actions.now() - beginTs;
            }

            // 检查是否完成轨迹
            if (t >= timeTrajectory.duration) {
                // 停止所有电机
                leftFront.setPower(0);
                leftBack.setPower(0);
                rightBack.setPower(0);
                rightFront.setPower(0);

                return false;
            }

            // 获取目标位姿
            Pose2dDual<Time> txWorldTarget = timeTrajectory.get(t);
            targetPoseWriter.write(new PoseMessage(txWorldTarget.value()));

            // 复用本帧已推进的位姿与速度；若调用方未推进定位器（如 Actions.runBlocking），此处自行补上
            PoseVelocity2d robotVelRobot = updatePoseEstimateFromAction();

            // 计算控制命令
            PoseVelocity2dDual<Time> command = new HolonomicController(
                    PARAMS.axialGain, PARAMS.lateralGain, PARAMS.headingGain,
                    PARAMS.axialVelGain, PARAMS.lateralVelGain, PARAMS.headingVelGain
            )
                    .compute(txWorldTarget, localizer.getPose(), robotVelRobot);
            driveCommandWriter.write(new DriveCommandMessage(command));

            // 计算轮速
            MecanumKinematics.WheelVelocities<Time> wheelVels = kinematics.inverse(command);
            double voltage = voltageSensor.getVoltage();

            // 计算前馈控制
            final MotorFeedforward feedforward = new MotorFeedforward(PARAMS.kS,
                    PARAMS.kV / PARAMS.inPerTick, PARAMS.kA / PARAMS.inPerTick);
            double leftFrontPower = feedforward.compute(wheelVels.leftFront) / voltage;
            double leftBackPower = feedforward.compute(wheelVels.leftBack) / voltage;
            double rightBackPower = feedforward.compute(wheelVels.rightBack) / voltage;
            double rightFrontPower = feedforward.compute(wheelVels.rightFront) / voltage;
            mecanumCommandWriter.write(new MecanumCommandMessage(
                    voltage, leftFrontPower, leftBackPower, rightBackPower, rightFrontPower
            ));

            // 设置电机功率
            leftFront.setPower(leftFrontPower);
            leftBack.setPower(leftBackPower);
            rightBack.setPower(rightBackPower);
            rightFront.setPower(rightFrontPower);

            // 添加遥测数据
            p.put("x", localizer.getPose().position.x);
            p.put("y", localizer.getPose().position.y);
            p.put("heading (deg)", Math.toDegrees(localizer.getPose().heading.toDouble()));

            // 计算误差
            Pose2d error = txWorldTarget.value().minusExp(localizer.getPose());
            p.put("xError", error.position.x);
            p.put("yError", error.position.y);
            p.put("headingError (deg)", Math.toDegrees(error.heading.toDouble()));

            // 绘制轨迹和机器人
            Canvas c = p.fieldOverlay();
            drawPoseHistory(c);

            // 绘制目标机器人
            c.setStroke("#4CAF50");
            Drawing.drawRobot(c, txWorldTarget.value());

            // 绘制实际机器人
            c.setStroke("#3F51B5");
            Drawing.drawRobot(c, localizer.getPose());

            // 绘制轨迹
            c.setStroke("#4CAF50FF");
            c.setStrokeWidth(1);
            c.strokePolyline(xPoints, yPoints);

            return true;
        }

        /**
         * 预览动作
         * @param c 画布
         */
        @Override
        public void preview(Canvas c) {
            // 绘制轨迹预览
            c.setStroke("#4CAF507A");
            c.setStrokeWidth(1);
            c.strokePolyline(xPoints, yPoints);
        }
    }

    /**
     * 转向动作
     */
    public final class TurnAction implements Action {
        /**
         *
         *
         * 时间转向
         */
        private final TimeTurn turn;

        /**
         * 开始时间戳
         */
        private double beginTs = -1;

        /**
         * 构造函数
         * @param turn 时间转向
         */
        public TurnAction(TimeTurn turn) {
            this.turn = turn;
        }

        /**
         * 执行动作
         * @param p 遥测数据包
         * @return 是否继续执行
         */
        @Override
        public boolean run(@NonNull TelemetryPacket p) {
            double t;
            // 初始化开始时间
            if (beginTs < 0) {
                beginTs = Actions.now();
                t = 0;
            } else {
                t = Actions.now() - beginTs;
            }

            // 检查是否完成转向
            if (t >= turn.duration) {
                // 停止所有电机
                leftFront.setPower(0);
                leftBack.setPower(0);
                rightBack.setPower(0);
                rightFront.setPower(0);

                return false;
            }

            // 获取目标位姿
            Pose2dDual<Time> txWorldTarget = turn.get(t);
            targetPoseWriter.write(new PoseMessage(txWorldTarget.value()));

            // 复用本帧已推进的位姿与速度；若调用方未推进定位器（如 Actions.runBlocking），此处自行补上
            PoseVelocity2d robotVelRobot = updatePoseEstimateFromAction();

            // 计算控制命令
            PoseVelocity2dDual<Time> command = new HolonomicController(
                    PARAMS.axialGain, PARAMS.lateralGain, PARAMS.headingGain,
                    PARAMS.axialVelGain, PARAMS.lateralVelGain, PARAMS.headingVelGain
            )
                    .compute(txWorldTarget, localizer.getPose(), robotVelRobot);
            driveCommandWriter.write(new DriveCommandMessage(command));

            // 计算轮速
            MecanumKinematics.WheelVelocities<Time> wheelVels = kinematics.inverse(command);
            double voltage = voltageSensor.getVoltage();
            final MotorFeedforward feedforward = new MotorFeedforward(PARAMS.kS,
                    PARAMS.kV / PARAMS.inPerTick, PARAMS.kA / PARAMS.inPerTick);
            double leftFrontPower = feedforward.compute(wheelVels.leftFront) / voltage;
            double leftBackPower = feedforward.compute(wheelVels.leftBack) / voltage;
            double rightBackPower = feedforward.compute(wheelVels.rightBack) / voltage;
            double rightFrontPower = feedforward.compute(wheelVels.rightFront) / voltage;
            mecanumCommandWriter.write(new MecanumCommandMessage(
                    voltage, leftFrontPower, leftBackPower, rightBackPower, rightFrontPower
            ));

            // 设置电机功率
            leftFront.setPower(leftFrontPower);
            leftBack.setPower(leftBackPower);
            rightBack.setPower(rightBackPower);
            rightFront.setPower(rightFrontPower);

            // 绘制
            Canvas c = p.fieldOverlay();
            drawPoseHistory(c);

            // 绘制目标机器人
            c.setStroke("#4CAF50");
            Drawing.drawRobot(c, txWorldTarget.value());

            // 绘制实际机器人
            c.setStroke("#3F51B5");
            Drawing.drawRobot(c, localizer.getPose());

            // 绘制转向中心点
            c.setStroke("#7C4DFFFF");
            c.fillCircle(turn.beginPose.position.x, turn.beginPose.position.y, 2);

            return true;
        }

        /**
         * 预览动作
         * @param c 画布
         */
        @Override
        public void preview(Canvas c) {
            // 绘制转向中心点预览
            c.setStroke("#7C4DFF7A");
            c.fillCircle(turn.beginPose.position.x, turn.beginPose.position.y, 2);
        }
    }

    /**
     * 推进定位器并更新位姿历史。
     *
     * <p>主循环中应每帧由 {@code RobotPosition#update()} 在循环顶部调用一次。
     * 轨迹 / 转向 Action 内部通过 {@link #updatePoseEstimateFromAction()} 复用本帧结果，
     * 不会重复推进；即使调用方未推进（例如 tuning 的 {@code Actions.runBlocking}），
     * Action 也会自行补上一次，保证位姿不会冻结。
     *
     * @return 当前速度估计
     */
    public PoseVelocity2d updatePoseEstimate() {
        // 更新定位器
        lastVelocity = localizer.update();
        poseUpdateSeq++;

        // 添加到位姿历史：仅当相对上一个记录点移动超过阈值时才记录，
        // 使「实际运动路径」不被原地静止的帧挤出（见 POSE_HISTORY_MIN_STEP_IN）
        Pose2d pose = localizer.getPose();
        Pose2d last = poseHistory.peekLast();
        if (last == null
                || Math.hypot(pose.position.x - last.position.x,
                        pose.position.y - last.position.y) >= POSE_HISTORY_MIN_STEP_IN) {
            poseHistory.add(pose);
        }

        // 保持历史记录大小
        while (poseHistory.size() > POSE_HISTORY_MAX) {
            poseHistory.removeFirst();
        }

        // 记录估计位姿
        estimatedPoseWriter.write(new PoseMessage(localizer.getPose()));

        return lastVelocity;
    }

    /**
     * 取当前位姿估计，不推进定位器。
     */
    public Pose2d getPoseEstimate() {
        return localizer.getPose();
    }

    /**
     * 取最近一次 {@link #updatePoseEstimate()} 的速度估计，不推进定位器。
     */
    public PoseVelocity2d getLastVelocity() {
        return lastVelocity;
    }

    /**
     * 供 RoadRunner Action 每帧调用：优先复用本帧已推进的结果；
     * 若自本 Action 上次调用以来无人推进过定位器（说明当前不在
     * {@code RobotPosition#update()} 驱动的主循环里，例如 tuning 的
     * {@code Actions.runBlocking}），则就地推进一次，避免位姿与速度永久冻结。
     *
     * @return 当前速度估计
     */
    private PoseVelocity2d updatePoseEstimateFromAction() {
        if (poseUpdateSeq == poseUpdateSeqSeenByAction) {
            updatePoseEstimate();
        }
        poseUpdateSeqSeenByAction = poseUpdateSeq;
        return lastVelocity;
    }

    /**
     * 在画布上绘制机器人的<b>实际运动路径</b>（位姿历史，青色折线）。
     *
     * <p>供各 OpMode / ActionRunner 每帧调用，使实际走过的路径实时显示在
     * FTC Dashboard 的场地图（Field）视图上。与规划轨迹（绿色）颜色区分。
     *
     * @param c 画布
     */
    public void drawPoseHistory(Canvas c) {
        if (poseHistory.size() < 2) {
            return;
        }

        // 提取位姿历史点
        double[] xPoints = new double[poseHistory.size()];
        double[] yPoints = new double[poseHistory.size()];

        int i = 0;
        for (Pose2d t : poseHistory) {
            xPoints[i] = t.position.x;
            yPoints[i] = t.position.y;

            i++;
        }

        // 绘制实际运动路径
        c.setStrokeWidth(2);
        c.setStroke("#00BCD4");
        c.strokePolyline(xPoints, yPoints);
    }

    /**
     * 清空实际运动路径历史（例如新一局开始 / 位姿复位时调用）。
     */
    public void clearPoseHistory() {
        poseHistory.clear();
    }

    /**
     * 创建轨迹动作构建器
     * @param beginPose 起始位姿
     * @return 轨迹动作构建器
     */
    public TrajectoryActionBuilder actionBuilder(Pose2d beginPose) {
        return actionBuilder(beginPose, 0.0);
    }

    /**
     * 创建轨迹动作构建器，指定轨迹首尾速度。
     *
     * <p>{@code beginEndVel} 同时作为轨迹的<b>起点速度假设</b>与<b>终点速度</b>
     * （Road Runner 的 {@code TrajectoryActionBuilder} 用同一个值控制首尾）。
     * 用于「不停车衔接」或「末速度不为零」的场景，例如把末速度设为
     * {@link PARAMS#maxWheelVel}，使轨迹以最大移速结束。
     *
     * <p>注意：若机器人实际静止而 {@code beginEndVel} 非零，profile 会假定起点已有该速度，
     * 控制器会以最大加速度追赶，前段跟踪误差略大但不会失控；末速度则严格按此值生成。
     *
     * @param beginPose  起始位姿
     * @param beginEndVel 轨迹首尾速度 (in/s)
     * @return 轨迹动作构建器
     */
    public TrajectoryActionBuilder actionBuilder(Pose2d beginPose, double beginEndVel) {
        return new TrajectoryActionBuilder(
                TurnAction::new,
                FollowTrajectoryAction::new,
                new TrajectoryBuilderParams(
                        1e-6,
                        new ProfileParams(
                                0.25, 0.1, 1e-2
                        )
                ),
                beginPose, beginEndVel,
                defaultTurnConstraints,
                defaultVelConstraint, defaultAccelConstraint
        );
    }
}
