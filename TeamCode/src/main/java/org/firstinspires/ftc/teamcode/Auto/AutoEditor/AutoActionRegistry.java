package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import com.acmerobotics.roadrunner.Action;

import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoAimAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ChassisAimShootAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoTurretAimShootWithChassisAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ContinuousRouteAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoCycleAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.EatAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToEatPointAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToNearestEatPointAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToNearestShootAreaAvoidHiveAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToShootAreaNearestVerticesAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ParkInZoneAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ShootAreaApproachAction;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineMoveAction;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;

/**
 * Action 注册表：id → {@link ActionSpec}（含真实 {@code factory}）。
 *
 * <p>为什么用 factory 而不是反射（README §3.1）：action 的构造函数普遍依赖
 * {@code RobotPosition.getInstance()} / {@code Sweeper} / {@code Turret} 这些运行期才存在的对象，
 * 反射无法表达"用哪个单例"。factory 是 {@code Function<ParsedParams, Action>}，
 * 在 {@link AutoProgramOpMode} 主循环里 {@code spec.factory.apply(params)} 直接产出实例。</p>
 *
 * <p><b>每次投递必须新建实例</b>：{@code ActionRunner.add()} 对同一个实例重复入队会静默跳过
 * （{@code if (action != null && !pendingActions.contains(action))}），复用对象会导致第二次投递
 * 什么也不发生。</p>
 */
public final class AutoActionRegistry {

    /** 分类 id（CONTRACT §2 categories）。 */
    public static final String CAT_SHOOT = "shoot";
    public static final String CAT_MOTION = "motion";
    public static final String CAT_INTAKE = "intake";
    public static final String CAT_SYSTEM = "system";

    private static AutoActionRegistry instance;
    private static AutoContext staticContext;

    private final Map<String, ActionSpec> specs = new LinkedHashMap<String, ActionSpec>();

    private AutoActionRegistry() {
        registerBuiltins();
    }

    /** 进程级单例（注册表内容只依赖 classpath，不依赖硬件，可安全共享）。 */
    public static synchronized AutoActionRegistry getInstance() {
        if (instance == null) {
            instance = new AutoActionRegistry();
        }
        return instance;
    }

    /** 新建一份独立注册表（单测用，避免与单例互相污染）。 */
    public static AutoActionRegistry create() {
        return new AutoActionRegistry();
    }

    // ==================== 上下文注入 ====================

    /**
     * 由 {@link AutoProgramOpMode} 在 init 时注入的上下文；factory 从这里取硬件。
     * 未注入时返回一个空上下文（仅用于单测做非空断言，此时 factory 产出的 action 拿不到真硬件）。
     */
    public static AutoContext context() {
        if (staticContext == null) {
            staticContext = new AutoContext();
        }
        return staticContext;
    }

    public static void setContext(AutoContext context) {
        staticContext = context;
    }

    // ==================== 注册 / 查询 ====================

    public AutoActionRegistry register(ActionSpec spec) {
        if (spec == null || spec.id == null || spec.id.isEmpty()) {
            return this;
        }
        specs.put(spec.id, spec);
        return this;
    }

    public ActionSpec get(String id) {
        return id == null ? null : specs.get(id);
    }

    public boolean contains(String id) {
        return id != null && specs.containsKey(id);
    }

    /** 按注册顺序返回全部 id。 */
    public List<String> ids() {
        return Collections.unmodifiableList(new ArrayList<String>(specs.keySet()));
    }

    public List<ActionSpec> all() {
        return Collections.unmodifiableList(new ArrayList<ActionSpec>(specs.values()));
    }

    public int size() {
        return specs.size();
    }

    /**
     * 用 IR 的 action id + 参数构造一个<b>新</b> action 实例。
     *
     * @return 新实例；id 未注册或 factory 抛异常时返回 {@code null}
     */
    public Action instantiate(String actionId, ParsedParams params) {
        ActionSpec spec = get(actionId);
        if (spec == null || spec.factory == null) {
            return null;
        }
        try {
            return spec.factory.apply(params);
        } catch (RuntimeException e) {
            return null;
        }
    }

    // ==================== JSON ====================

    /** 输出 CONTRACT §2 的完整 registry JSON。 */
    public Json.Value toJson() {
        Json.Value root = Json.obj();
        root.put("version", 1L);
        root.put("generatedAt", nowIso8601());
        root.put("categories", categoriesJson());

        Json.Value actions = Json.arr();
        for (ActionSpec spec : specs.values()) {
            actions.add(spec.toJson());
        }
        root.put("actions", actions);
        return root;
    }

    public String toJsonString() {
        return toJson().toString();
    }

    private static Json.Value categoriesJson() {
        Json.Value categories = Json.arr();
        categories.add(category(CAT_SHOOT, "发射", "#ef4444"));
        categories.add(category(CAT_MOTION, "移动", "#3b82f6"));
        categories.add(category(CAT_INTAKE, "集球", "#22c55e"));
        categories.add(category(CAT_SYSTEM, "系统", "#a855f7"));
        return categories;
    }

    private static Json.Value category(String id, String name, String color) {
        Json.Value value = Json.obj();
        value.put("id", id);
        value.put("name", name);
        value.put("color", color);
        return value;
    }

    private static String nowIso8601() {
        // 不用 java.time（保持与团队风格一致，且避免 minSdk 边界问题）
        java.text.SimpleDateFormat format =
                new java.text.SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ssXXX", java.util.Locale.US);
        return format.format(new java.util.Date());
    }

    // ==================== 内置注册 ====================

    private void registerBuiltins() {
        registerAutoAim();
        registerChassisAimShoot();
        registerEat();
        registerGoToEatPoint();
        registerGoToNearestEatPoint();
        registerGoToShootArea();
        registerGoToStopPose();
        registerParkInZone();
        registerAutoCycle();
        registerGoToNearestShootAreaAvoidHive();
        registerRoutineMove();
        // 第二批：让 AutoActions/ 目录下每个 implements Action 的类都有对应 id
        registerAimShootWithChassis();
        registerContinuousRoute();
        registerGoToShootAreaNearestVertices();
        registerShootAreaApproach();
    }

    /**
     * {@code shoot.autoAim} → {@code new AutoAimAction(MecanumDrive, Turret)}。
     * 构造签名：{@code AutoAimAction(MecanumDrive drive, Turret turret)}。
     */
    private void registerAutoAim() {
        ActionSpec spec = new ActionSpec("shoot.autoAim", "自动瞄准", CAT_SHOOT,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        return new AutoAimAction(context().drive(), context().turret());
                    }
                })
                .impl(AutoAimAction.class)
                .doc("原地转向把炮塔对准发射目标点，直到角度误差进入容差。")
                .duration(ActionSpec.DurKind.OPEN, 2500L, 5000L)
                .reads("pose")
                .writes("turret");
        // AutoAimAction 只有 (MecanumDrive, Turret) 一个构造签名，没有可调参数。
        register(spec);
    }

    /**
     * {@code shoot.chassisAim} → {@code new ChassisAimShootAction(MecanumDrive, Turret, Sweeper)}。
     *
     * <p>与 {@code shoot.autoAim} 的区别：底盘转到正对球门，炮台平转锁 0，只做俯仰与飞轮。
     */
    private void registerChassisAimShoot() {
        ActionSpec spec = new ActionSpec("shoot.chassisAim", "底盘瞄准发射", CAT_SHOOT,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        return new ChassisAimShootAction(context().drive(), context().turret(),
                                context().sweeper());
                    }
                })
                .impl(ChassisAimShootAction.class)
                .doc("车头转向球门后自动解算仰角/射速并发射；炮台平转保持居中。")
                .duration(ActionSpec.DurKind.OPEN, 2500L, 6000L)
                .reads("pose", "goal")
                .writes("turret", "chassis");
        register(spec);
    }

    /**
     * {@code intake.eat} → {@code new EatAction(Sweeper, long)}。
     * 构造签名：{@code EatAction(Sweeper sweeper, long durationMs)}。
     */
    private void registerEat() {
        ActionSpec spec = new ActionSpec("intake.eat", "吸球", CAT_INTAKE,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        return new EatAction(context().sweeper(),
                                params.getLong("durationMs", 2500L));
                    }
                })
                .impl(EatAction.class)
                .doc("吸球电机正转，直到球满或超时。")
                .duration(ActionSpec.DurKind.FIXED, 2500L, 4000L)
                .writes("sweeper");
        spec.param(ActionSpec.ParamSpec.integer("durationMs", "持续时间", 2500)
                .unit("ms").range(200.0d, 6000.0d).group("timing"));
        register(spec);
    }

    /**
     * {@code motion.goToEatPoint} → {@code new GoToEatPointAction(int pointIndex, Sweeper)}。
     */
    private void registerGoToEatPoint() {
        ActionSpec spec = new ActionSpec("motion.goToEatPoint", "去集球点", CAT_MOTION,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        return new GoToEatPointAction(params.getInt("pointIndex", 1),
                                context().sweeper());
                    }
                })
                .impl(GoToEatPointAction.class)
                .doc("沿预定轨迹前往指定的集球点（1 起）。")
                .duration(ActionSpec.DurKind.ESTIMATED, 3000L, 8000L)
                .reads("pose")
                .writes("drive");
        spec.param(ActionSpec.ParamSpec.integer("pointIndex", "集球点", 1)
                .range(1.0d, 9.0d).group("main"));
        register(spec);
    }

    /**
     * {@code motion.goToNearestEatPoint} → {@code new GoToNearestEatPointAction(Sweeper)}。
     */
    private void registerGoToNearestEatPoint() {
        ActionSpec spec = new ActionSpec("motion.goToNearestEatPoint", "去最近集球点", CAT_MOTION,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        return new GoToNearestEatPointAction(context().sweeper());
                    }
                })
                .impl(GoToNearestEatPointAction.class)
                .doc("就近选择未被访问过的集球点并前往。")
                .duration(ActionSpec.DurKind.ESTIMATED, 3000L, 8000L)
                .reads("pose")
                .writes("drive");
        // GoToNearestEatPointAction(Sweeper) 没有可调参数。
        register(spec);
    }

    /**
     * {@code motion.goToShootArea} →
     * {@code new GoToShootAreaAction(TeamColor, int areaIndex, Pose2d goal, boolean throughHive)}。
     * areaIndex 只接受 {@code FIRST=1} / {@code SECOND=2}，否则构造函数抛 IllegalArgumentException。
     */
    private void registerGoToShootArea() {
        ActionSpec spec = new ActionSpec("motion.goToShootArea", "去发射区", CAT_MOTION,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        int areaIndex = params.getInt("areaIndex", GoToShootAreaAction.FIRST);
                        if (areaIndex != GoToShootAreaAction.FIRST
                                && areaIndex != GoToShootAreaAction.SECOND) {
                            areaIndex = GoToShootAreaAction.FIRST;
                        }
                        return new GoToShootAreaAction(context().teamColor(), areaIndex,
                                context().goalPose(), params.getBool("throughHive", false));
                    }
                })
                .impl(GoToShootAreaAction.class)
                .doc("前往第一/第二发射区。areaIndex 只接受 1（FIRST）或 2（SECOND）。")
                .duration(ActionSpec.DurKind.ESTIMATED, 3000L, 9000L)
                .reads("pose")
                .writes("drive");
        spec.param(ActionSpec.ParamSpec.integer("areaIndex", "发射区", 1)
                .range(1.0d, 2.0d).group("main"));
        spec.param(ActionSpec.ParamSpec.bool("throughHive", "绕行蜂巢", false).group("path"));
        register(spec);
    }

    /**
     * {@code motion.goToStopPose} → {@code new GoToStopPose(MecanumDrive, Pose2d)}。
     */
    private void registerGoToStopPose() {
        ActionSpec spec = new ActionSpec("motion.goToStopPose", "回安全位", CAT_MOTION,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        return new GoToStopPose(context().drive(), params.getPose("target"));
                    }
                })
                .impl(GoToStopPose.class)
                .doc("从当前位置直行到给定安全位（禁区脱困用）。")
                .duration(ActionSpec.DurKind.ESTIMATED, 1500L, 5000L)
                .reads("pose")
                .writes("drive");
        spec.param(ActionSpec.ParamSpec.pose("target", "安全位", 0.0d, 0.0d, 0.0d).group("main"));
        register(spec);
    }

    /**
     * {@code system.park} →
     * {@code new ParkInZoneAction(MecanumDrive, TeamColor, ElapsedTime matchTime, long durationMs, long leadTimeMs)}。
     */
    private void registerParkInZone() {
        ActionSpec spec = new ActionSpec("system.park", "停泊", CAT_SYSTEM,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        AutoContext ctx = context();
                        return new ParkInZoneAction(ctx.drive(), ctx.teamColor(), ctx.matchTime(),
                                ctx.durationMs(), params.getLong("leadMs", 3000L));
                    }
                })
                .impl(ParkInZoneAction.class)
                .doc("在比赛末尾开进停泊区并停机。兜底逻辑会在剩余时间不足时自动投递它。")
                .duration(ActionSpec.DurKind.FIXED, 3000L, 6000L)
                .reads("pose", "remaining")
                .writes("drive");
        spec.param(ActionSpec.ParamSpec.integer("leadMs", "提前量", 3000)
                .unit("ms").range(0.0d, 10000.0d).group("timing"));
        register(spec);
    }

    /**
     * {@code shoot.autoCycle} →
     * {@code new AutoCycleAction(TeamColor, Sweeper, Turret, Pose2d goal, int targetShootAreaIndex)}。
     * {@code includeAim} 是类内 static 字段，投递时同步设置。
     */
    private void registerAutoCycle() {
        ActionSpec spec = new ActionSpec("shoot.autoCycle", "自动循环", CAT_SHOOT,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        AutoContext ctx = context();
                        AutoCycleAction.includeAim = params.getBool("includeAim", true);
                        return new AutoCycleAction(ctx.teamColor(), ctx.sweeper(), ctx.turret(),
                                ctx.goalPose(), params.getInt("areaIndex", 0));
                    }
                })
                .impl(AutoCycleAction.class)
                .doc("一轮完整的吸球→瞄准→发射循环。")
                .duration(ActionSpec.DurKind.OPEN, 8000L, 15000L)
                .reads("pose", "ballCount")
                .writes("drive", "sweeper", "turret");
        spec.param(ActionSpec.ParamSpec.integer("areaIndex", "发射区(0=自动)", 0)
                .range(0.0d, 2.0d).group("main"));
        spec.param(ActionSpec.ParamSpec.bool("includeAim", "包含瞄准", true).group("main"));
        register(spec);
    }

    /**
     * {@code motion.goToNearestShootAreaAvoidHive} →
     * {@code new GoToNearestShootAreaAvoidHiveAction(TeamColor, Pose2d goal, Sweeper)}。
     */
    private void registerGoToNearestShootAreaAvoidHive() {
        ActionSpec spec = new ActionSpec("motion.goToNearestShootAreaAvoidHive",
                "去最近发射区(避蜂巢)", CAT_MOTION,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        AutoContext ctx = context();
                        return new GoToNearestShootAreaAvoidHiveAction(ctx.teamColor(),
                                ctx.goalPose(), ctx.sweeper());
                    }
                })
                .impl(GoToNearestShootAreaAvoidHiveAction.class)
                .doc("就近选择发射区并绕开蜂巢区域前往。")
                .duration(ActionSpec.DurKind.ESTIMATED, 3500L, 9000L)
                .reads("pose")
                .writes("drive", "sweeper");
        // GoToNearestShootAreaAvoidHiveAction(TeamColor, Pose2d, Sweeper) 没有可调参数。
        register(spec);
    }

    /**
     * {@code motion.routineMove} →
     * {@code new RoutineMoveAction(TeamColor, Pose2d targetPose, Sweeper)}。
     */
    private void registerRoutineMove() {
        ActionSpec spec = new ActionSpec("motion.routineMove", "移动到点", CAT_MOTION,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        AutoContext ctx = context();
                        return new RoutineMoveAction(ctx.teamColor(), params.getPose("target"),
                                ctx.sweeper());
                    }
                })
                .impl(RoutineMoveAction.class)
                .doc("直线移动到一个指定位姿（x, y, headingDeg）。")
                .duration(ActionSpec.DurKind.ESTIMATED, 2000L, 6000L)
                .reads("pose")
                .writes("drive");
        spec.param(ActionSpec.ParamSpec.pose("target", "目标位姿", 0.0d, 0.0d, 0.0d).group("main"));
        register(spec);
    }

    /**
     * {@code shoot.aimShootChassis} →
     * {@code new AutoTurretAimShootWithChassisAction(MecanumDrive, Turret)}。
     */
    private void registerAimShootWithChassis() {
        ActionSpec spec = new ActionSpec("shoot.aimShootChassis", "炮塔瞄准并发射(底盘参与)", CAT_SHOOT,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        AutoContext ctx = context();
                        return new AutoTurretAimShootWithChassisAction(ctx.drive(), ctx.turret());
                    }
                })
                .impl(AutoTurretAimShootWithChassisAction.class)
                .doc("炮塔瞄准的同时允许底盘微调，角度进入容差后发射。")
                .duration(ActionSpec.DurKind.OPEN, 2500L, 5000L)
                .reads("pose")
                .writes("turret", "drive");
        // 该类没有可配置构造参数，角度容差是类内 static 字段
        // （AutoTurretAimShootWithChassisAction.headingTol），此处不暴露无效旋钮。
        register(spec);
    }

    /**
     * {@code shoot.continuousRoute} →
     * {@code new ContinuousRouteAction(TeamColor, Sweeper, Turret, Pose2d goal, int areaIndex)}。
     */
    private void registerContinuousRoute() {
        ActionSpec spec = new ActionSpec("shoot.continuousRoute", "连续巡航发射", CAT_SHOOT,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        AutoContext ctx = context();
                        return new ContinuousRouteAction(ctx.teamColor(), ctx.sweeper(),
                                ctx.turret(), ctx.goalPose(), params.getInt("areaIndex", 0));
                    }
                })
                .impl(ContinuousRouteAction.class)
                .doc("不停车，边移动边瞄准发射，直到本段弹药打完。")
                .duration(ActionSpec.DurKind.OPEN, 6000L, 12000L)
                .reads("pose")
                .writes("turret", "sweeper", "drive");
        spec.param(ActionSpec.ParamSpec.integer("areaIndex", "发射区(0=自动)", 0)
                .range(0.0d, 2.0d).group("main"));
        register(spec);
    }

    /**
     * {@code motion.goToShootAreaNearestVertices} →
     * {@code new GoToShootAreaNearestVerticesAction(TeamColor, Pose2d goal)}。
     */
    private void registerGoToShootAreaNearestVertices() {
        ActionSpec spec = new ActionSpec("motion.goToShootAreaNearestVertices", "去最近发射区顶点",
                CAT_MOTION,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        AutoContext ctx = context();
                        return new GoToShootAreaNearestVerticesAction(ctx.teamColor(), ctx.goalPose());
                    }
                })
                .impl(GoToShootAreaNearestVerticesAction.class)
                .doc("比较两个发射区的所有顶点，去几何距离最近的那个。")
                .duration(ActionSpec.DurKind.ESTIMATED, 2500L, 6000L)
                .reads("pose")
                .writes("drive");
        // GoToShootAreaNearestVerticesAction(TeamColor, Pose2d) 没有可调参数。
        register(spec);
    }

    /**
     * {@code motion.shootAreaApproach} →
     * {@code new ShootAreaApproachAction(TeamColor, Pose2d startPose, List<Pose2d> waypoints, int targetAreaIndex, boolean replanThroughHive)}。
     */
    private void registerShootAreaApproach() {
        ActionSpec spec = new ActionSpec("motion.shootAreaApproach", "发射区接近段", CAT_MOTION,
                new Function<ParsedParams, Action>() {
                    @Override
                    public Action apply(ParsedParams params) {
                        AutoContext ctx = context();
                        return new ShootAreaApproachAction(ctx.teamColor(), ctx.pose(),
                                params.getPoseList("waypoints"), params.getInt("areaIndex", 1),
                                params.getBool("throughHive", false));
                    }
                })
                .impl(ShootAreaApproachAction.class)
                .doc("按给定的基础航点接近指定发射区，可指定是否绕行 Hive。")
                .duration(ActionSpec.DurKind.ESTIMATED, 2500L, 6000L)
                .reads("pose")
                .writes("drive");
        spec.param(ActionSpec.ParamSpec.integer("areaIndex", "发射区", 1)
                .range(1.0d, 2.0d).group("main"));
        spec.param(ActionSpec.ParamSpec.bool("throughHive", "绕行 Hive", false).group("path"));
        register(spec);
    }
}
