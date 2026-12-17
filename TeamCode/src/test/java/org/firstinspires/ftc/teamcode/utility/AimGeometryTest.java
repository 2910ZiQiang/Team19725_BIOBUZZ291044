package org.firstinspires.ftc.teamcode.utility;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * {@link AimGeometry} 新增双炮口几何判据的单元测试。
 *
 * <p>约定：场地坐标系，heading 逆时针为正；球门开口为直线 {@code x = goalX} 上的
 * 线段 {@code y ∈ goalY ± halfWidth}。
 */
public class AimGeometryTest {

    private static final double EPS = 1e-6;

    // ==================== rayHitYAtX ====================

    @Test
    public void rayHitYAtX_headingZero_hitsAtSameY() {
        double y = AimGeometry.rayHitYAtX(new Vector2D(0, 0), 0, 10);
        assertEquals(0, y, EPS);
    }

    @Test
    public void rayHitYAtX_heading45_hitsAtSameDistance() {
        double y = AimGeometry.rayHitYAtX(new Vector2D(0, 0), Math.PI / 4, 10);
        assertEquals(10, y, EPS);
    }

    @Test
    public void rayHitYAtX_parallelToLine_isNaN() {
        assertTrue(Double.isNaN(AimGeometry.rayHitYAtX(
                new Vector2D(0, 0), Math.PI / 2, 10)));
    }

    @Test
    public void rayHitYAtX_pointingAway_isNaN() {
        assertTrue(Double.isNaN(AimGeometry.rayHitYAtX(
                new Vector2D(0, 0), Math.PI, 10)));
    }

    // ==================== rayIntersectionT ====================

    @Test
    public void rayIntersectionT_crossingAhead_returnsDistance() {
        // 射线1：从 (0,0) 向 +x；射线2：从 (10,-5) 向 +y → 交点 (10,0)，t1 = 10
        double t = AimGeometry.rayIntersectionT(
                new Vector2D(0, 0), 0, new Vector2D(10, -5), Math.PI / 2);
        assertEquals(10, t, EPS);
    }

    @Test
    public void rayIntersectionT_parallel_isNaN() {
        assertTrue(Double.isNaN(AimGeometry.rayIntersectionT(
                new Vector2D(0, 0), 0, new Vector2D(0, 5), 0)));
    }

    @Test
    public void rayIntersectionT_behindSecondRay_isNaN() {
        // 交点 (10,0) 在射线2（从 (10,5) 向 +y）的反方向
        assertTrue(Double.isNaN(AimGeometry.rayIntersectionT(
                new Vector2D(0, 0), 0, new Vector2D(10, 5), Math.PI / 2)));
    }

    @Test
    public void rayIntersectionT_behindFirstRay_isNaN() {
        // 射线1 指向 -x，交点 (10,0) 在其反方向
        assertTrue(Double.isNaN(AimGeometry.rayIntersectionT(
                new Vector2D(0, 0), Math.PI, new Vector2D(10, -5), Math.PI / 2)));
    }

    // ==================== dualBeamFeasible ====================

    private static final double GOAL_X = 100;
    private static final double GOAL_Y = 0;
    private static final double HALF = 10;
    private static final Vector2D P_A = new Vector2D(0, -4);
    private static final Vector2D P_B = new Vector2D(0, 4);

    @Test
    public void dualBeamFeasible_parallelBothHit_isTrue() {
        assertTrue(AimGeometry.dualBeamFeasible(
                P_A, 0, P_B, 0, GOAL_X, GOAL_Y, HALF));
    }

    @Test
    public void dualBeamFeasible_smallToeInCrossesBeyondGoal_isTrue() {
        // 内收 ±2°：交点约 x = 114.5 > 100，命中点约 y = ∓0.5，均在开口内
        assertTrue(AimGeometry.dualBeamFeasible(
                P_A, Math.toRadians(2), P_B, Math.toRadians(-2),
                GOAL_X, GOAL_Y, HALF));
    }

    @Test
    public void dualBeamFeasible_largeToeInCrossesBeforeGoal_isFalse() {
        // 内收 ±10°：交点约 x = 22.7 < 100，在进门前相交
        assertFalse(AimGeometry.dualBeamFeasible(
                P_A, Math.toRadians(10), P_B, Math.toRadians(-10),
                GOAL_X, GOAL_Y, HALF));
    }

    @Test
    public void dualBeamFeasible_oneBeamMissesOpening_isFalse() {
        // A 偏转 20°：命中点约 y = 32.4，超出 ±10
        assertFalse(AimGeometry.dualBeamFeasible(
                P_A, Math.toRadians(20), P_B, 0,
                GOAL_X, GOAL_Y, HALF));
    }
}
