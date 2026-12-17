package org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoOpModes;

import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;

/**
 * 实机测试：{@link GoToShootAreaAction} —— 到所选发射区域内最近点并预瞄球门。
 * Init：A/B 选红蓝，十字键上下选 FIRST/SECOND，X 选 AudienceUp/Down，START 后执行。
 */
@Autonomous(name = "ConservativeTest: GoToShootArea", group = "ActionTest")
public class TestGoToShootArea extends ActionTestBase {

    @Override
    protected String testName() {
        return "GoToShootArea (#" + optionIndex + ", goal "
                + (goalDown ? "Down" : "Up") + ")";
    }

    @Override
    protected boolean hasIndexOption() {
        return true;
    }

    @Override
    protected boolean hasGoalOption() {
        return true;
    }

    @Override
    protected Action createTestAction() {
        Turret turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        Turret turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
        publishTurretTelemetry(turretBig, turretSmall);
        return new GoToShootAreaAction(teamColor, optionIndex, selectedGoal(), false,
                turretBig, turretSmall);
    }
}
