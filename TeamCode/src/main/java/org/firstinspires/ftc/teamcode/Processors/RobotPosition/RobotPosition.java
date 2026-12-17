package org.firstinspires.ftc.teamcode.Processors.RobotPosition;

import android.graphics.Color;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.FusionLocalizer.AdaptiveEKFLocalizer;
import org.firstinspires.ftc.teamcode.Processors.Sensors.BallCounter;
import org.firstinspires.ftc.teamcode.Processors.Sensors.BreakBeamSensor;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.RoadRunner.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.utility.filter.EMA;
import org.firstinspires.ftc.teamcode.utility.DashboardFieldPublisher;
//负责除视觉以外的所有状态估计
@Config
public class RobotPosition {
    static MecanumDrive drive;
    HardwareMap hardwareMap;

    /** 融合定位器：Pinpoint 速度 + Limelight 视觉 + 自适应 EKF（权威位姿来源） */
    private AdaptiveEKFLocalizer fusionLocalizer;

    /**
     * 本局启动的 Limelight 实例。
     * 用于在下一局 {@link #RobotPositioninit} 时停掉上一局遗留的轮询线程——
     * 每局都会 {@code new Limelight3A} 并 {@code start()}，若不停旧实例，
     * 新旧两个轮询会话会同时连同一台设备，导致设备侧连接挂死
     * （现象：视觉冻结、换 OpMode 仍不恢复，需重新插拔 Limelight 才恢复）。
     */
    private Limelight3A limelight;

    /**
     * HIVE 状态跟踪值：MT1 有观测时更新为观测值，无观测 / 解算被拒时保持上一状态。
     * 初值取 MIDDLE（HIVE 水平），跟踪值不会为 {@link MT1Localizer.HiveState#UNKNOWN}。
     */
    private MT1Localizer.HiveState hiveState = MT1Localizer.HiveState.MIDDLE;

    /** IMU，复用 Road Runner 已初始化的实例（设备名 "imu"），仅用于 resetYaw() */
    private IMU imu;

    /** 队伍颜色（init 时保存，用于按颜色选择球门） */
    private TeamColor teamColor = TeamColor.RED;

    /**
     * 当前瞄准的球门是否位于 AudienceDown 侧。
     * 非 MIDDLE 观测期间由 {@link #update()} 按 MT1 的 HIVE 状态自动推导；
     * 无有效观测（本帧无读数或 MIDDLE）时保持上一帧选择，并允许
     * {@link #setManualGoalDown(boolean)} 手动改写。<b>全程只有一条约定（抬升侧 = 打同侧）</b>：
     * HIVE 在 AUDIENCE_UP 侧 → 打 AudienceUp 门；AUDIENCE_DOWN 侧 → 打 AudienceDown 门；
     * 从未观测到抬升侧且未手动设置时默认 AudienceUp。
     */
    private boolean goalDown = false;

    /**
     * 最近一次有效的抬升侧（{@code AUDIENCE_UP} / {@code AUDIENCE_DOWN}）。
     * 由 MT1 的非 MIDDLE 观测或操作手手动设置（{@link #setManualGoalDown(boolean)}）更新。
     * {@code null} 表示尚未观测到有效抬升侧，此时退化为默认的 AudienceUp 门。
     */
    private MT1Localizer.HiveState lastLiftedSide = null;

    /** 当前球门的缓存值：在 init 与每帧 update 中刷新，getGoalPose 只读该缓存 */
    private Pose2d cachedGoalPose = HypParams.RedAudienceUp;

    /** 球道计数器（对射光电门上升沿计数，reset 时清零），对外只做透传 */
    private BallCounter ballCounter;

    /**
     * 本帧计数方向：由 {@code Sweeper.update()} 依据<b>实际下发</b>的电机指令通过
     * {@link #setBallMode(int)} 写入，在 {@link #update()} 中随「更新下级」一起传给
     * BallCounter。初值为进球模式；未设置时沿用上一次方向。
     */
    private int ballMode = BallCounter.MODE_INTAKE;

    /** 球道光电门在机器人配置中的设备名 */
    private static final String BREAK_BEAM_NAME = "breakBeam";

    /**
     * 炮台磁标定用的预设 y：磁传感器触发时炮台的<b>实际</b>平转角（人工预先测出的磁铁安装角，
     * 弧度，车体相对，0 = 朝车头）。由上层 {@code Turret} 写入；<b>不是</b> Turret 下发的目标 y。
     * 供 {@code MagnetSensor} 判定"是否在预设 y 上"、供 {@code YawController} 计算初始角 x0。
     * NaN = 尚未预设（解算器退回 {@code YawController.magnetYawRad}）。
     */
    private double turretYawPreset = Double.NaN;

    /** 磁传感器本帧是否确认炮台位于预设 y（由 YawController 每帧写入；无磁传感器时恒为 false） */
    private boolean magnetYawMatched = false;

    public Pose2d currentPose;
    public PoseVelocity2d currentVelocity2d;

    private static RobotPosition instance;

    public static RobotPosition getInstance(){
        if(instance==null){
            throw new IllegalStateException("RobotPosition not initialized, call setInstance first");
        }
        return instance;
    }

    /**
     * @return 已初始化的实例；未初始化时返回 null。
     *         供可视化等「可选」功能安全访问，避免 {@link #getInstance()} 抛异常。
     */
    public static RobotPosition getInstanceOrNull(){
        return instance;
    }
    private RobotPosition(){
    }

;
    /**
     * 按红方初始化（Limelight pipeline 0）。
     */
    public static RobotPosition RobotPositioninit(HardwareMap hardwareMap, Pose2d initpose) {
        return RobotPositioninit(hardwareMap, initpose, TeamColor.RED);
    }

    /**
     * @param hardwareMap 硬件映射
     * @param initpose    初始位姿
     * @param teamColor   队伍颜色: 红方加载 Limelight pipeline 0, 蓝方加载 pipeline 1
     */
    public static RobotPosition RobotPositioninit(HardwareMap hardwareMap, Pose2d initpose,
                                                  TeamColor teamColor) {

        // 先停掉上一局遗留的 Limelight 轮询线程（详见 limelight 字段注释）：
        // 防止多个 Limelight3A 轮询会话叠加把设备连接挂死。
        stopPreviousLimelight();

        instance=new RobotPosition();
        instance.hardwareMap = hardwareMap;

        instance.currentPose = initpose != null ? initpose : new Pose2d(0,0,0);

        // --- 每次 init 清空 Dashboard 轨迹历史，避免上一局的灰色 polyline 残留 ---
        DashboardFieldPublisher.reset();

        // ---- 球门选择：保存队伍颜色并刷新默认球门（AudienceUp） ----
        instance.teamColor = (teamColor != null) ? teamColor : TeamColor.RED;
        instance.goalDown = false;
        instance.cachedGoalPose = instance.goalPose(false);

        // ---- 先构造融合定位器：Pinpoint 速度预测 + Limelight 视觉更新 + 自适应 Q/R ----
        // 队伍颜色决定 Limelight pipeline（红 0 / 蓝 1），由 MT1Localizer 按颜色切换。
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
        instance.limelight = limelight;
        instance.fusionLocalizer = new AdaptiveEKFLocalizer(
                hardwareMap, limelight, "imu", instance.currentPose, false, teamColor);

        // ---- 把融合定位器注入 RoadRunner，作为 MecanumDrive 唯一的定位器 ----
        // 位姿与速度都直接来自 EKF，不再需要外部 setPose 回写；
        // 定位器每帧仅由 RobotPosition.update() 调用一次 drive.updatePoseEstimate() 推进，
        // 轨迹 / 转向 Action 内部改为复用该帧结果。
        instance.drive = new MecanumDrive(hardwareMap, instance.fusionLocalizer);
        // IMU 复用 Road Runner 已初始化的实例
        instance.imu = instance.drive.lazyImu.get();

        // ---- 球道计数器：光电门由 BallCounter 自行创建与读取，本类只持有并透传 ----
        // 满球停吸由 Sweeper 依据 getBallCount() 执行。
        // 配置中缺少该模拟口时降级为不计数（ballCounter = null），
        // 避免与球道无关的 OpMode（含自动）在 Init 阶段直接失败
        try {
            instance.ballCounter = new BallCounter(hardwareMap, BREAK_BEAM_NAME);
        } catch (RuntimeException e) {
            instance.ballCounter = null;
        }
        return instance;
    }

    /** 停掉上一局遗留的 Limelight 轮询线程，防止多个轮询会话叠加把设备连接挂死。 */
    private static void stopPreviousLimelight() {
        if (instance != null && instance.limelight != null) {
            try {
                instance.limelight.stop();
            } catch (RuntimeException ignored) {
                // 旧实例可能已随上一局 hardwareMap 关闭，忽略
            }
            instance.limelight = null;
        }
    }

    /**
     * 仅使用 Pinpoint 里程计的初始化：<b>不创建 Limelight、不访问 Hub IMU、不做视觉融合</b>。
     *
     * <p>定位器为 {@link PinpointLocalizer}（独立 2D 里程计），直接作为
     * {@link MecanumDrive} 的唯一 localizer；后续 {@link #update()} 只推进里程计，
     * 跳过 MT1/HIVE 观测逻辑，球门选择保持默认（AudienceUp）或由
     * {@link #setManualGoalDown(boolean)} 手动设置。
     * 适用于一操练习等不装/不启用视觉与 Hub IMU 的场景。
     *
     * @param hardwareMap 硬件映射（需含 "pinpoint" 设备）
     * @param initpose    初始位姿
     * @param teamColor   队伍颜色（决定默认球门）
     */
    public static RobotPosition RobotPositioninitPinpoint(HardwareMap hardwareMap, Pose2d initpose,
                                                          TeamColor teamColor) {
        stopPreviousLimelight();

        instance = new RobotPosition();
        instance.hardwareMap = hardwareMap;
        instance.currentPose = initpose != null ? initpose : new Pose2d(0, 0, 0);
        DashboardFieldPublisher.reset();

        instance.teamColor = (teamColor != null) ? teamColor : TeamColor.RED;
        instance.goalDown = false;
        instance.cachedGoalPose = instance.goalPose(false);

        // 不创建 Limelight / AdaptiveEKFLocalizer，也不读取 drive.lazyImu
        instance.limelight = null;
        instance.fusionLocalizer = null;
        instance.drive = new MecanumDrive(hardwareMap,
                new PinpointLocalizer(hardwareMap, MecanumDrive.PARAMS.inPerTick, instance.currentPose));

        try {
            instance.ballCounter = new BallCounter(hardwareMap, BREAK_BEAM_NAME);
        } catch (RuntimeException e) {
            instance.ballCounter = null;
        }
        return instance;
    }

    /**
     * 重置机器人位姿。
     * MecanumDrive 的 localizer 就是融合定位器本身，因此一次 setPose
     * 即同时复位 EKF 状态与内部 Pinpoint 里程计。
     *
     * @param pose 目标位姿（真实位姿）
     */
    public void ResetPoseTo(Pose2d pose) {
        drive.localizer.setPose(pose);
        currentPose = pose;
    }

    /** 开局视觉复位只接受与已知起点相距在该半径内的位姿，避免单帧误检把定位甩飞 */
    private static final double START_RESET_GATE_IN = 18.0;

    /** 开局复位实际写入定位器的位姿（Dashboard 可观测） */
    public Pose2d lastStartResetPose = null;
    /** 开局复位采到的有效视觉样本数；0 = 无有效观测，退回已知起点位姿 */
    public int lastStartResetSamples = 0;

    /**
     * 开局融合定位复位：在 START 按下后、首个动作下发前调用。
     *
     * <p>连续推进 EKF 并采集 MT1（Limelight MegaTag1）解算位姿，取均值后写入
     * {@link #ResetPoseTo} —— 一次 setPose 同时复位 EKF 状态与内部 Pinpoint 里程计，
     * 因此视觉与里程计从同一位姿重新对齐。
     *
     * <p>采样判据与手动复位键（{@code TeleOpMainBase} 的 P1-A）完全一致：
     * {@code isValid() && isHiveEstimated() && !isEkfUpdateRejected()}。
     * 无有效观测、或样本偏离已知起点超过 {@value #START_RESET_GATE_IN} in 时退回
     * {@code nominalStart}：至少清掉开局前的静止漂移，且不会引入错误位姿。
     *
     * @param nominalStart 该 OpMode 的已知起点位姿
     * @param sampleFrames 采样帧数（每帧约 20 ms，12 帧 ≈ 0.24 s）
     * @return 实际写入定位器的位姿
     */
    public Pose2d resetWithVisionAtStart(Pose2d nominalStart, int sampleFrames) {
        double sx = 0, sy = 0, sinH = 0, cosH = 0;
        int n = 0;
        for (int i = 0; i < Math.max(1, sampleFrames); i++) {
            update();   // 每帧唯一推进点：先推进 EKF，再读本帧 MT1 观测
            MT1Localizer mt1 = fusionLocalizer.getMT1();
            if (mt1.isValid() && mt1.isHiveEstimated() && !mt1.isEkfUpdateRejected()) {
                Pose2d p = mt1.getPose();
                if (Math.hypot(p.position.x - nominalStart.position.x,
                        p.position.y - nominalStart.position.y) <= START_RESET_GATE_IN) {
                    sx += p.position.x;
                    sy += p.position.y;
                    sinH += Math.sin(p.heading.toDouble());
                    cosH += Math.cos(p.heading.toDouble());
                    n++;
                }
            }
            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
        Pose2d applied = (n > 0)
                ? new Pose2d(sx / n, sy / n, Math.atan2(sinH / n, cosH / n))
                : nominalStart;
        ResetPoseTo(applied);
        lastStartResetPose = applied;
        lastStartResetSamples = n;
        return applied;
    }

    // 每帧调用：推进融合定位器并返回当前位姿
    public Pose2d update() {
        // 唯一推进点：每帧只调用一次，避免同一帧的视觉观测被重复计入 EKF
        // （MecanumDrive 的轨迹 / 转向 Action 内部已改为复用本帧结果）
        currentVelocity2d = drive.updatePoseEstimate();

        // 仅融合定位模式有 MT1/HIVE 观测；纯 Pinpoint 模式（无 Limelight）跳过本段，
        // 球门保持默认 AudienceUp 或手动设置值。
        if (fusionLocalizer != null) {
            // HIVE 状态跟踪：MT1 成功解出倾角观测时更新，否则保持上一状态
            MT1Localizer mt1 = fusionLocalizer.getMT1();
            boolean freshObservation = mt1.isHiveEstimated();
            if (freshObservation) {
                hiveState = mt1.getHiveState();
            }

            // 自动估计瞄准球门：全程只有一条约定 —— 抬升侧 = 打同侧
            //   AUDIENCE_UP   → 瞄准 AudienceUp 侧球门
            //   AUDIENCE_DOWN → 瞄准 AudienceDown 侧球门
            //   MIDDLE / 本帧无观测 → 保持上一帧选择（含操作手手动设置）
            // 只有本帧真正拿到非 MIDDLE 观测时才覆盖；这样操作手输入在 MT1 无读数或
            // MIDDLE 时不会每帧被上一帧的残留状态冲掉。
            // 早期实现让 MIDDLE 取「最近一次抬升侧的相反侧」，与上面两个分支的符号约定相反：
            // HIVE 只要抖出一帧 MIDDLE，目标就翻到对侧，炮台随即 180° 回转、档位与转速目标全变。
            if (freshObservation
                    && (hiveState == MT1Localizer.HiveState.AUDIENCE_UP
                    || hiveState == MT1Localizer.HiveState.AUDIENCE_DOWN)) {
                lastLiftedSide = hiveState;
                goalDown = (hiveState == MT1Localizer.HiveState.AUDIENCE_DOWN);
            } else if (lastLiftedSide == null) {
                goalDown = false;   // 尚未观测到有效抬升侧：默认 AudienceUp
            }
            // MIDDLE 且有历史：goalDown 保持不变（滞回，与"抬升侧=同侧"同一约定）
            cachedGoalPose = goalPose(goalDown);
        }

        currentPose = drive.localizer.getPose();
        // 球道计数：本类每帧「更新」其下级 BallCounter（见球道计数架构图），
        // 并把本帧的吸/吐方向一并传下去（进球 +1 / 出球 -1）；
        // 光电门采样只在这里发生一次，getBallCount() 只读缓存值
        if (ballCounter != null) {
            ballCounter.update(ballMode);
        }

        // --- 每帧发布 FTC Dashboard Field overlay + 速度遥测 ---
        // 所有 OpMode 都在主循环里调用一次本方法，因此这一行即覆盖全部自动/手动 OpMode
        DashboardFieldPublisher.publish(currentPose, currentVelocity2d, getVx(), getVy());

        return currentPose;
    }


    public Pose2d getPose2d(){        return currentPose;    }

    public double getX(){     return currentPose.position.x;    }
    public double getY(){   return currentPose.position.y;    }
    public double getTheta(){ return currentPose.heading.toDouble();    }

    // ==================== 球门估计（由 HIVE 状态自动推导，供炮台自动瞄准读取） ====================

    /** @return 当前是否瞄准 AudienceDown 侧球门（由 HIVE 状态自动推导） */
    public boolean isGoalDown() {
        return goalDown;
    }

    /** @return 当前球门点（仅 x/y 有效，heading 无意义） */
    public Pose2d getGoalPose() {
        return cachedGoalPose;
    }

    /**
     * 操作手手动指定当前瞄准球门（TeleOp 中由副控 LT/RT 映射而来）。
     *
     * <p>优先级：MT1 本帧的<b>非 MIDDLE</b> 观测最高，{@link #update()} 会覆盖本选择；
     * 无有效观测时本选择生效，并作为"最近一次抬升侧"保持，直到出现新的非 MIDDLE 观测。
     * 因此应在同一帧的 {@link #update()} <b>之前</b>调用。
     *
     * @param down true = AudienceDown 侧球门，false = AudienceUp 侧球门
     */
    public void setManualGoalDown(boolean down) {
        goalDown = down;
        lastLiftedSide = down ? MT1Localizer.HiveState.AUDIENCE_DOWN
                : MT1Localizer.HiveState.AUDIENCE_UP;
        cachedGoalPose = goalPose(down);
    }

    /**
     * @param down true = AudienceDown 侧，false = AudienceUp 侧
     * @return 按队伍颜色选取的球门点
     */
    private Pose2d goalPose(boolean down) {
        if (teamColor == TeamColor.BLUE) {
            return down ? HypParams.BlueAudienceDown : HypParams.BlueAudienceUp;
        }
        return down ? HypParams.RedAudienceDown : HypParams.RedAudienceUp;
    }
    /** @return 场坐标系 X 轴线速度 (英寸/秒)。输入为体坐标系速度，按 R(θ) 旋转到场坐标系。 */
    public double getVx(){
        double vxBody = currentVelocity2d.linearVel.x;
        double vyBody = currentVelocity2d.linearVel.y;
        double theta = getTheta();
        return vxBody * Math.cos(theta) - vyBody * Math.sin(theta);
    }
    /** @return 场坐标系 Y 轴线速度 (英寸/秒)。输入为体坐标系速度，按 R(θ) 旋转到场坐标系。 */
    public double getVy(){
        double vxBody = currentVelocity2d.linearVel.x;
        double vyBody = currentVelocity2d.linearVel.y;
        double theta = getTheta();
        return vxBody * Math.sin(theta) + vyBody * Math.cos(theta);
    }
    public MecanumDrive getDrive(){return drive;}
    /** @return 自适应 EKF 融合定位器（可读取 MT1 HIVE 倾角/状态观测与 Q、R 调试量） */
    public AdaptiveEKFLocalizer getFusionLocalizer(){return fusionLocalizer;}

    /**
     * @return 当前跟踪的 HIVE 状态 (MIDDLE / AUDIENCE_UP / AUDIENCE_DOWN)。
     *         在 {@link #update()} 中于 MT1 成功解出倾角观测时更新为观测值，
     *         无观测 / 解算被拒时保持上一状态，永不为 UNKNOWN。
     */
    public MT1Localizer.HiveState getHiveState(){return hiveState;}
    public double getOmega(){return currentVelocity2d.angVel;}

    // ---- 球道计数透传（BallCounter：进球上升沿 +1 / 出球下降沿 -1，reset 时重置为光路中的球数） ----

    /**
     * 设置本帧的吸/吐状态（透传给 BallCounter）。
     * 由 {@code Sweeper.update()} 每帧在电机指令下发后调用（方向来自实际功率符号），
     * OpMode 不再按手柄按键推断。由于 {@link #update()} 早于同一帧的
     * {@code sweeper.update()}，该方向实际作用于<b>下一帧</b>的光电门采样。
     *
     * @param externalState {@link BallCounter#MODE_INTAKE}（进球 +1）
     *                      、{@link BallCounter#MODE_OUTPUT}（出球 -1）
     *                      或 {@link BallCounter#MODE_IDLE}（无请求，出球意图锁存逐帧衰减）
     */
    public void setBallMode(int externalState) {
        this.ballMode = externalState;
    }

    /** @return 球道内累计小球个数（上升沿计数，resetBallCount 后重置为光路中的球数 0/1；无光电门时恒为 0） */
    public int getBallCount() {
        return ballCounter == null ? 0 : ballCounter.getCount();
    }

    /** 重置球道计数并复位边缘检测基准（光路中仍有球时计为 1，透传 {@link BallCounter#reset()}） */
    public void resetBallCount() {
        if (ballCounter == null) {
            return;
        }
        ballCounter.reset();
    }

    /**
     * @return 球道光电门，供遥测读取原始/滤波电压与遮挡判定；未配置该模拟口时返回 {@code null}。
     *         采样点固定在 {@link #update()} 链内，外部<b>只读</b>，不要调用其 {@code update()}。
     */
    public BreakBeamSensor getBreakBeam() {
        return ballCounter == null ? null : ballCounter.getBreakBeam();
    }

    // ==================== 炮台磁标定（预设 y 与匹配结果） ====================

    /**
     * 写入炮台磁标定用的预设 y：磁传感器触发时炮台的<b>实际</b>平转角，
     * 即人工预先测出的磁铁安装角，<b>不是</b> Turret 每帧下发的目标 y。
     * 由 {@code Turret} 调用；本类只保存，不判断是否匹配。
     *
     * @param yaw 实际 y（弧度，车体相对，0 = 朝车头）；NaN 表示未预设，
     *            此时解算器退回 {@code YawController.magnetYawRad}
     */
    public void setTurretYawPreset(double yaw) {
        turretYawPreset = yaw;
    }

    /** @return 炮台磁标定用的预设 y（弧度）；尚未预设时为 NaN */
    public double getTurretYawPreset() {
        return turretYawPreset;
    }

    /**
     * 写入本帧磁传感器判定结果。
     *
     * <p>由 {@code YawController} 在每帧的磁传感器更新后调用；本类不读硬件、不改零位。
     *
     * @param matched true = 磁触发且炮台位于预设 y
     */
    public void setMagnetYawMatched(boolean matched) {
        magnetYawMatched = matched;
    }

    /** @return 本帧磁传感器是否确认炮台位于预设 y（无磁传感器时恒为 false） */
    public boolean isMagnetYawMatched() {
        return magnetYawMatched;
    }

    // ---- IMU 功能（原 IMUSensor.java 合并于此） ----

    /**
     * 最近一帧的 IMU 的 yaw/pitch/roll 角。
     * 由 {@code AdaptiveEKFLocalizer.update()} 每帧采样一次后上传，此处不读硬件。
     */
    public YawPitchRollAngles getYawPitchRollAngles() {
        return fusionLocalizer.getImuAngles();
    }

    /**
     * 获取指定单位的 yaw（航向角），取自 {@code AdaptiveEKFLocalizer} 最近一帧的 IMU 采样。
     * @param angleUnit 角度单位
     */
    public double getYaw(AngleUnit angleUnit) {
        return fusionLocalizer.getImuAngles().getYaw(angleUnit);
    }

    /**
     * 重置 IMU yaw 为 0。
     * 注意：Road Runner 定位依赖 IMU yaw 计算航向增量，运行中调用会破坏位姿估计，仅应在初始化/标定时使用。
     */
    public void resetYaw() {
        imu.resetYaw();
    }

}