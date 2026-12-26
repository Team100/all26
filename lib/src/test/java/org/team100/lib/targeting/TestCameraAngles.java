package org.team100.lib.targeting;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Offset;
import org.team100.lib.geometry.s2.Unit3d;
import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;

class TestCameraAngles {
    private static final double DELTA = 0.001;

    @Test
    void testCameraAngles1() {
        // camera down 30
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(30), 0)).plus(Offset.FIX);
        // on-bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // 30-60-90 triangle, so sqrt(3) in x
        assertEquals(1.732, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testCameraAngles2() {
        // camera down 30
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(30), 0)).plus(Offset.FIX);
        // down, right
        Target target = new Target(0, new Unit3d(1, 1, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        assertEquals(0.268, position.getX(), DELTA);
        assertEquals(-0.732, position.getY(), DELTA);
    }

    @Test
    void testCameraAngles3() {
        // camera down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(45), 0)).plus(Offset.FIX);
        // on bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // 45 down means distance = height
        assertEquals(1, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testCameraAngles4() {
        // camera offset in all axes, down 30
        Transform3d camera = new Transform3d(1, 1, 1, new Rotation3d(0, Math.toRadians(30), 0)).plus(Offset.FIX);
        // on bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Transform3d transform = TargetLocalizer.lookAtTarget(camera, target.bearing());
        // offset, sqrt(3) + 1
        // offset should be the same.
        assertEquals(1, transform.getX(), DELTA);
        assertEquals(1, transform.getY(), DELTA);
        assertEquals(1, transform.getZ(), DELTA);
        assertEquals(0, transform.getRotation().getX(), DELTA);
        assertEquals(0.523, transform.getRotation().getY(), DELTA);
        assertEquals(0, transform.getRotation().getZ(), DELTA);
    }

    @Test
    void testCameraAngles5() {
        // camera offset in all axes, down 30
        Transform3d camera = new Transform3d(1, 1, 1, new Rotation3d(0, Math.toRadians(30), 0)).plus(Offset.FIX);
        // on bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // offset, sqrt(3) + 1
        assertEquals(2.732, position.getX(), DELTA);
        assertEquals(1, position.getY(), DELTA);
    }

    @Test
    void testCameraAngles6() {
        // down 45, yaw 180
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(45), Math.PI)).plus(Offset.FIX);
        // on bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // facing back
        assertEquals(-1, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testCameraAngles7() {
        // down 45, left 90
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(45), Math.PI / 2))
                .plus(Offset.FIX);
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // facing left
        assertEquals(0, position.getX(), DELTA);
        assertEquals(1, position.getY(), DELTA);
    }

    @Test
    void testCameraAngles8() {
        // roll inverted, down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(Math.PI, Math.toRadians(45), 0)).plus(Offset.FIX);
        // 45 to the left
        Target target = new Target(0, new Unit3d(-1, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // camera still pointing at x=1
        assertEquals(1, position.getX(), DELTA);
        // left sight is to the right due to inversion
        assertEquals(-1.414, position.getY(), DELTA);
    }

    @Test
    void testCameraAngles9() {
        // camera down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(45), 0)).plus(Offset.FIX);
        // 45 to the left
        Target target = new Target(0, new Unit3d(-1, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // camera still pointing at x=1
        assertEquals(1, position.getX(), DELTA);
        // distance to the floor is sqrt(2), so y sight at 45 is the same
        assertEquals(1.414, position.getY(), DELTA);
    }

    @Test
    void testCameraAngles10() {
        // roll 90 right, down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(Math.PI / 2, Math.toRadians(45), 0))
                .plus(Offset.FIX);
        // down 45
        Target target = new Target(0, new Unit3d(0, 1, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // this was wrong before; roll to the right and look "down" -- you're looking to
        // the left.
        // assertEquals(-1, t.getY(), DELTA);
        assertEquals(1, position.getX(), DELTA);
        assertEquals(1.414, position.getY(), DELTA);
    }
}