package org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoOpModes;

import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.AutoAimAction;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

/**
 * 实机测试：{@link AutoAimAction} —— 底盘不动，炮台自动瞄准并发射。
 * Init：A/B 选红蓝（决定球门颜色与视觉 pipeline），START 后执行。
 * 测试前机器人应放在发射位置附近，使 Limelight 能看到目标侧。
 */
@Autonomous(name = "ConservativeTest: AutoAim", group = "ActionTest")
public class TestAutoAim extends ActionTestBase {

    @Override
    protected String testName() {
        return "AutoAim";
    }

    @Override
    protected Action createTestAction() {
        Turret turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        Turret turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
        // 登记给基类：主循环每帧替它们上报飞轮遥测
        publishTurretTelemetry(turretBig, turretSmall);
        return new AutoAimAction(RobotPosition.getInstance().getDrive(), turretBig, turretSmall);
    }
}
