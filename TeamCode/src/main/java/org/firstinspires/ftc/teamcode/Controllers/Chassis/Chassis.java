 package org.firstinspires.ftc.teamcode.Controllers.Chassis;

 import com.acmerobotics.dashboard.config.Config;
 import com.acmerobotics.roadrunner.Pose2d;
 import com.acmerobotics.roadrunner.PoseVelocity2d;
 import com.acmerobotics.roadrunner.Vector2d;
 import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

 import org.firstinspires.ftc.robotcore.external.Telemetry;
 import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
 import org.firstinspires.ftc.teamcode.Processors.Sensors.VoltageGate;
 import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
 import org.firstinspires.ftc.teamcode.utility.ActionRunner;
 import org.firstinspires.ftc.teamcode.Parameter.HypParams;
 import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
/*
todo：
1. 根据定位与目标位置，实现一键转向目标瞄准
2. 瞄准状态下，一操右摇杆失效，
   有头时，左摇杆前后控制车与球门连线上的前进后退，左摇杆左右控制底盘绕球门旋转（始终指向球门）
   无头时，左摇杆前后控制沿场地的前后平移，左摇杆左右控制沿场地的左右平移，但始终指向球门。
 */
//todo: 限制车的最大功率，只在电压足够且按下GP1.leftstick时解除
@Config
public class Chassis {

    private final MecanumDrive drive;
    private final ActionRunner actionRunner;
    private boolean useNoHeadMode = HypParams.InitialUseNoHeadMode;
    private final Telemetry telemetry;
    private double lastKx = 0, lastKy = 0, lastKomega = 0;

    /** 刹车舵机（左/右）在 Robot Configuration 中的设备名，用 +L / +R 区分 */
    private static final String BRAKE_SERVO_L_NAME = "brakeServoL";
    private static final String BRAKE_SERVO_R_NAME = "brakeServoR";

    /** 左刹车抬起（不刹车）的舵机位置 [0,1]（todo: 实机标定） */
    public static double BrakeUpPosL = 1.0;
    /** 左刹车放下（刹车）的舵机位置 [0,1]（todo: 实机标定） */
    public static double BrakeDownPosL = 0.0;
    /** 右刹车抬起（不刹车）的舵机位置 [0,1]（todo: 实机标定） */
    public static double BrakeUpPosR = 1.0;
    /** 右刹车放下（刹车）的舵机位置 [0,1]（todo: 实机标定） */
    public static double BrakeDownPosR = 0.0;

    /** 底盘刹车舵机（左）：抬起 = 可自由移动，放下 = 压住地面刹车 */
    private final Servo brakeServoL;
    /** 底盘刹车舵机（右）：与左侧同步动作，预设位置独立配置 */
    private final Servo brakeServoR;

    /** 本帧是否请求停止底盘（由 {@link #stop()} 置位，update 消费） */
    private boolean stopRequested;

    /**
     * 本帧是否请求放下刹车（由 {@link #stop(boolean)} 且参数为 true 时置位，update 消费）。
     * 未置位时 update 会把刹车抬起。
     */
    private boolean brakeRequested;

    /** 瞄准模式航向环 P 增益 (rad/s per rad)，Dashboard 可调 */
    public static double aimKp = 3.0;
    /** 瞄准模式角速度指令上限 (rad/s)，防止过冲 */
    public static double aimMaxOmega = Math.PI;

    /** 受限时底盘指令系数的默认值（先取小，上车按实车手感再放大） */
    private static final double DEFAULT_LIMITED_POWER_SCALE = 0.4;

    /** 受限时的底盘指令系数，Dashboard 可调；作用在速度指令上，不下调电机功率 */
    public static double LimitedPowerScale = DEFAULT_LIMITED_POWER_SCALE;

    /** 电压闸门：仅 TeleOp 构造时创建；自动 / 标定不限制功率（null = 不限制） */
    private final VoltageGate voltageGate;

    /** 本帧是否请求解除功率限制（决策层登记，update 消费后清零） */
    private boolean boostRequested;

    /** 最近一帧的功率系数，供遥测读取（只在 update 内刷新） */
    private double lastPowerScale = 1.0;

    /** 最近一帧是否解除限速，供遥测读取（只在 update 内刷新） */
    private boolean lastBoost;

    private final TeamColor teamColor;

    public Chassis(HardwareMap hardwareMap, TeamColor teamColor, ActionRunner actionRunner, Telemetry telemetry, boolean isTeleOp) {
        this(hardwareMap, teamColor, actionRunner, telemetry,
                isTeleOp
                        ? (teamColor == TeamColor.RED ? HypParams.StopPoseRed : HypParams.StopPoseBlue)
                        : (teamColor == TeamColor.RED ? HypParams.startPoseRed : HypParams.startPoseBlue),
                isTeleOp);
    }

    /** 自动程序使用的位姿构造：默认恢复 60 的轨迹限制。 */
    public Chassis(HardwareMap hardwareMap, TeamColor teamColor, ActionRunner actionRunner, Telemetry telemetry, Pose2d startPose) {
        this(hardwareMap, teamColor, actionRunner, telemetry, startPose, false);
    }

    /** 指定位姿与运行阶段；阶段参数必须在 RobotPosition 创建 MecanumDrive 前设置。 */
    public Chassis(HardwareMap hardwareMap, TeamColor teamColor, ActionRunner actionRunner,
                   Telemetry telemetry, Pose2d startPose, boolean isTeleOp) {
        this(hardwareMap, teamColor, actionRunner, telemetry, startPose, isTeleOp, false);
    }

    /**
     * 指定位姿、运行阶段与定位方式。
     *
     * @param pinpointOnly true = 仅用 Pinpoint 里程计定位（不创建 Limelight / 不访问 Hub IMU，
     *                     不做融合），用于一操练习等场景；false = 原融合定位（Limelight + Pinpoint + EKF）
     */
    public Chassis(HardwareMap hardwareMap, TeamColor teamColor, ActionRunner actionRunner,
                   Telemetry telemetry, Pose2d startPose, boolean isTeleOp, boolean pinpointOnly) {
        this.teamColor = teamColor;
        if (isTeleOp) {
            MecanumDrive.useTeleOpProfile();
        } else {
            MecanumDrive.useAutoProfile();
        }
        if (pinpointOnly) {
            RobotPosition.RobotPositioninitPinpoint(hardwareMap, startPose, teamColor);
        } else {
            RobotPosition.RobotPositioninit(hardwareMap, startPose, teamColor);
        }
        this.drive = RobotPosition.getInstance().getDrive();
        this.actionRunner = actionRunner;
        this.telemetry = telemetry;
        this.brakeServoL = hardwareMap.get(Servo.class, BRAKE_SERVO_L_NAME);
        this.brakeServoR = hardwareMap.get(Servo.class, BRAKE_SERVO_R_NAME);
        // 上电默认抬起刹车，等待上层显式 stop(true) 放下
        applyBrake(false);
        // 只有 TeleOp 需要功率限制：自动轨迹与标定 OpMode 走同一个构造器时 isTeleOp=false，
        // 不创建电压闸门，天然不受限，避免调参结果被限速污染
        this.voltageGate = isTeleOp ? new VoltageGate(hardwareMap) : null;
    }

    public void setUseNoHeadMode(boolean useNoHeadMode){
        this.useNoHeadMode = useNoHeadMode;
    }
    public void exchangeUseNoHeadMode(){
        useNoHeadMode = !useNoHeadMode;
    }
    public boolean getUseNoHeadMode(){
        return useNoHeadMode;
    }

    /**
     * 登记本帧"请求解除功率限制"（每帧请求语义，与 {@link #stop()} 同一模式）。
     * 由决策层（OpMode）按住冲刺键时调用；是否真的解除还要看电压结论，
     * 两者同时成立才放行，调用后本帧由 {@code update} 消费并清零。
     *
     * @param requested true = 本帧请求解除限速
     */
    public void setBoostRequested(boolean requested) {
        this.boostRequested = requested;
    }

    /**
     * 解除限速的判定：请求与电压结论必须<b>同时</b>成立（"与"关系）。
     * 任何一条失效都回到限速，保证保护逻辑朝保守方向失效。
     */
    static boolean isBoostAllowed(boolean boostRequested, boolean voltageEnough) {
        return boostRequested && voltageEnough;
    }

    /**
     * @return 受限时的指令系数，钳位到 [0,1]；Dashboard 误填 NaN 时退回默认值，
     *         避免 NaN 流进 motor.setPower 导致驱动异常
     */
    static double limitedScale() {
        double scale = LimitedPowerScale;
        if (Double.isNaN(scale)) {
            return DEFAULT_LIMITED_POWER_SCALE;
        }
        return Math.max(0.0, Math.min(1.0, scale));
    }

    /**
     * 计算本帧底盘指令系数，并刷新遥测快照。
     *
     * <p>电压闸门只在这里推进一次（每帧唯一采样点）；没有闸门（自动 / 标定）时恒为 1.0。
     * 受限时返回 {@code LimitedPowerScale}，解除时返回 1.0。
     */
    private double powerScale() {
        if (voltageGate == null) {
            lastPowerScale = 1.0;
            lastBoost = false;
            return 1.0;
        }
        boolean voltageEnough = voltageGate.update();
        lastBoost = isBoostAllowed(boostRequested, voltageEnough);
        lastPowerScale = lastBoost ? 1.0 : limitedScale();
        return lastPowerScale;
    }
    /**
     * 请求停止底盘（每帧调用）：只登记停止请求，<b>不操作任何硬件</b>。
     * 零速与刹车舵机的实际下发统一在 {@code update} 内完成。
     */
    public void stop(){
        stopRequested = true;
    }

    /**
     * 请求停止底盘，并可按需放下刹车：只登记请求，<b>不操作任何硬件</b>。
     *
     * <p>刹车是"每帧请求"式语义：只有本帧调用过 {@code stop(true)}，
     * 下一次 {@link #update(double, double, double)} / {@link #update(double, double, Pose2d)}
     * 才会把刹车放下；否则 update 会把刹车抬起。
     * 因此需要持续刹车时应<b>每帧</b>调用 {@code stop(true)}。
     *
     * @param brake true = 本帧停止底盘并放下刹车；false = 只停止底盘
     */
    public void stop(boolean brake){
        stopRequested = true;
        if (brake) {
            brakeRequested = true;
        }
    }

    public void update(double Kx, double Ky, double Komega){
        // 消费本帧的 stop / 刹车请求：stop() 只登记，硬件只在这里下发
        boolean stopped = stopRequested;
        boolean brake = brakeRequested;
        stopRequested = false;
        brakeRequested = false;

        lastKx = Kx;
        lastKy = Ky;
        lastKomega = Komega;
        if(!stopped && !actionRunner.isBusy()){
            // 摇杆 → 底盘速度映射：Ky/Kx 取反以匹配 FTC SDK 手柄惯例（上推为负、右推为正）
            // 官方 SDK: forward = -gamepad1.left_stick_y, strafe = gamepad1.left_stick_x
            // Road Runner: PoseVelocity2d.y 正值 = 向左横移，故 strafe 也需取反
            // 功率限制乘在"速度指令"上（不是电机功率）：受限时整条指令等比缩小，
            // 归一化后的实际轮功率随之下降；停止分支不经过这里，保持零速语义
            double powerScale = powerScale();
            double forwardVel = -Ky * powerScale;
            double strafeVel = -Kx * powerScale;
            double omega = -Komega * powerScale;
            if(useNoHeadMode){
                // 操作手基础朝向：BLUE 面向 -pi/2 (y-为前), RED 面向 pi/2 (y+为前)
                double driverHeading = (teamColor == TeamColor.RED) ? Math.PI / 2 : -Math.PI / 2;
                // 摇杆输入在操作手主观坐标系中，旋转到场地坐标系后再旋转到机器人坐标系
                // 复合效果等价于用 (theta - driverHeading) 替代原 theta
                double theta = RobotPosition.getInstance().getTheta() - driverHeading;
                double cos = Math.cos(theta);
                double sin = Math.sin(theta);
                // 将操作手坐标系速度旋转到机器人坐标系
                double forwardRobot = forwardVel * cos + strafeVel * sin;
                double strafeRobot = -forwardVel * sin + strafeVel * cos;
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forwardRobot, strafeRobot), omega));
            }
            else{
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forwardVel, strafeVel), omega));
            }
        } else {
            // 本帧有 stop 请求，或 Action 运行期间手柄输入被屏蔽：主动刹停，
            // 避免电机维持上一帧功率；Action 的实际驱动由 ActionRunner.update() 下发
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        }
        applyBrake(brake);
        // 每帧请求语义：消费后清零，松手（或本帧没登记）自然回到限速
        boostRequested = false;
    }

    /** 同时下发左右刹车舵机：true = 放下刹车，false = 抬起 */
    private void applyBrake(boolean brake) {
        brakeServoL.setPosition(brake ? BrakeDownPosL : BrakeUpPosL);
        brakeServoR.setPosition(brake ? BrakeDownPosR : BrakeUpPosR);
    }

    /**
     * 瞄准模式重载：右摇杆失效，航向自动锁定目标，左摇杆只控制平移。
     *
     * <p>目标方位角由定位位姿解算 des = atan2(targetY - y, targetX - x)，
     * 经 P 环 ({@link #aimKp} / {@link #aimMaxOmega}) 输出角速度指令，且始终走最短转向方向。
     *
     * <ul>
     *   <li><b>有头</b>（useNoHeadMode=false）：车头已锁定目标，机器人前方即"车-球门连线"方向，
     *       左摇杆前后 = 沿连线前进后退，左摇杆左右 = 绕球门旋转（沿连线切向）；</li>
     *   <li><b>无头</b>（useNoHeadMode=true）：左摇杆前后/左右 = 沿场地前后/左右平移，
     *       摇杆方向由操作手坐标系旋转到机器人坐标系，同时车头始终指向目标。</li>
     * </ul>
     *
     * @param Kx         左摇杆左右（FTC 惯例：右推为正）
     * @param Ky         左摇杆前后（FTC 惯例：上推为负）
     * @param targetPose 目标位置（仅取 x/y，heading 忽略）
     */
    public void update(double Kx, double Ky, Pose2d targetPose){
        // 消费本帧的 stop / 刹车请求：stop() 只登记，硬件只在这里下发
        boolean stopped = stopRequested;
        boolean brake = brakeRequested;
        stopRequested = false;
        brakeRequested = false;

        lastKx = Kx;
        lastKy = Ky;
        if(!stopped && !actionRunner.isBusy()){
            double powerScale = powerScale();
            double forwardVel = -Ky * powerScale;
            double strafeVel = -Kx * powerScale;
            // 右摇杆失效：角速度由"始终指向目标"的航向环给出；
            // 瞄准期同样受功率闸门约束，避免自动转向绕过限速
            double omega = aimOmega(targetPose) * powerScale;
            if(useNoHeadMode){
                // 无头：摇杆输入在操作手/场地坐标系中，旋转到机器人坐标系
                double driverHeading = (teamColor == TeamColor.RED) ? Math.PI / 2 : -Math.PI / 2;
                double theta = RobotPosition.getInstance().getTheta() - driverHeading;
                double cos = Math.cos(theta);
                double sin = Math.sin(theta);
                double forwardRobot = forwardVel * cos + strafeVel * sin;
                double strafeRobot = -forwardVel * sin + strafeVel * cos;
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forwardRobot, strafeRobot), omega));
            }
            else{
                // 有头：车头锁定目标后，机器人前方即指向球门的方向
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forwardVel, strafeVel), omega));
            }
        } else {
            // 本帧有 stop 请求，或 Action 运行期间手柄输入被屏蔽：主动刹停（同普通重载）
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        }
        applyBrake(brake);
        // 每帧请求语义：消费后清零，松手（或本帧没登记）自然回到限速
        boostRequested = false;
    }

    /**
     * todo：P控制不够精确，改成PD或PID
     * 解算"始终指向目标"的角速度指令：目标在场地坐标系中的方位角
     * des = atan2(targetY - y, targetX - x)，与当前航向求最短转向误差后做 P 控制并限幅。
     *
     * @param targetPose 目标位置（仅取 x/y）
     * @return 角速度指令 (rad/s，逆时针为正)
     */
    private double aimOmega(Pose2d targetPose){
        RobotPosition robotPosition = RobotPosition.getInstance();
        double desiredHeading = Math.atan2(
                targetPose.position.y - robotPosition.getY(),
                targetPose.position.x - robotPosition.getX());
        // 误差归一化到 [-π, π)，保证始终走最短转向方向
        double error = Math.atan2(
                Math.sin(desiredHeading - robotPosition.getTheta()),
                Math.cos(desiredHeading - robotPosition.getTheta()));
        // 2° 死区：融合估计的小幅摆动不再传给底盘，避免瞄准期底盘来回抖
        if (Math.abs(error) < Math.toRadians(2.0)) {
            return 0;
        }
        double omega = aimKp * error;
        return Math.max(-aimMaxOmega, Math.min(aimMaxOmega, omega));
    }

    public void telemetry(){
        /*
        telemetry.addData("X",RobotPosition.getInstance().getX());
        telemetry.addData("Y",RobotPosition.getInstance().getY());
        telemetry.addData("Heading",Math.toDegrees(RobotPosition.getInstance().getTheta()));
        telemetry.addData("useNoHeadMode", useNoHeadMode);
        telemetry.addData("HeadingPID_kP", headingPID.getKP());
        telemetry.addData("HeadingPID_kI", headingPID.getKI());
        telemetry.addData("HeadingPID_kD", headingPID.getKD());
        /*
        telemetry.addData("lfP",drive.leftFront.getPower());
        telemetry.addData("rfP",drive.rightFront.getPower());
        telemetry.addData("lbP",drive.leftBack.getPower());
        telemetry.addData("rbP",drive.rightBack.getPower());
        */
        // 功率限制现场调试：电压、当前系数、是否解除（都读 update 内缓存的快照，不重采样）
        if (voltageGate != null) {
            telemetry.addData("Battery V", "%.2f", voltageGate.getVoltage());
            telemetry.addData("Power scale", lastPowerScale);
            telemetry.addData("Boost", lastBoost);
        }
        telemetry.addData("Vx",RobotPosition.getInstance().getVx());
        telemetry.addData("Vy",RobotPosition.getInstance().getVy());
        telemetry.addData("Omega",Math.toDegrees(RobotPosition.getInstance().getOmega()));
        /*
        telemetry.addData("lfV",drive.leftFront.getVelocity());
        telemetry.addData("rfV",drive.rightFront.getVelocity());
        telemetry.addData("lbV",drive.leftBack.getVelocity());
        telemetry.addData("rbV",drive.rightBack.getVelocity());
        
        telemetry.addData("Kx", lastKx);
        telemetry.addData("Ky", lastKy);
        telemetry.addData("Komega", lastKomega);
        */
        
    }
}