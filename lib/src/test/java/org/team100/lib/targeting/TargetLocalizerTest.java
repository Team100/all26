package org.team100.lib.targeting;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Offset;
import org.team100.lib.geometry.s2.Unit3d;
import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.VecBuilder;

class TargetLocalizerTest {
    private static final boolean DEBUG = false;
    private static final double DELTA = 0.001;

    @Test
    void testLocalize1() {
        // the camera rotations are all created the way the camera would do it,
        // with initial (x-ahead) and final (normalized pixels) vectors
        // robot at origin
        Pose2d worldToRobot = new Pose2d();
        // camera level
        Transform3d robotToCamera = new Transform3d(new Translation3d(0, 0, 1), new Rotation3d()).plus(Offset.FIX);
        // sight on bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        // sight on horizon, skip it
        assertTrue(TargetLocalizer.world(
                worldToRobot, robotToCamera, target, 0.2).isEmpty());
    }

    @Test
    void testLocalize2() {
        // robot at origin
        Pose2d worldToRobot = new Pose2d();
        // camera level
        Transform3d robotToCamera = new Transform3d(new Translation3d(0, 0, 1), new Rotation3d()).plus(Offset.FIX);
        // sight down 45
        Target target = new Target(0, new Unit3d(0, 1, 1), 1);
        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, target, 0.2).get();
        // camera is 1m high, pointing 45 down so 1m away
        assertEquals(1, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testLocalize3() {
        // robot at origin
        Pose2d worldToRobot = new Pose2d();
        // camera level
        Transform3d robotToCamera = new Transform3d(new Translation3d(0, 0, 1), new Rotation3d()).plus(Offset.FIX);
        // sight down 45, left 45
        Target target = new Target(0, new Unit3d(-1, 1, 1), 1);
        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, target, 0.2).get();
        // camera is 1m high, pointing 45 down so 1m away
        assertEquals(1, position.getX(), DELTA);
        assertEquals(1, position.getY(), DELTA);
    }

    @Test
    void testRobotToTarget3d1() {
        // camera level
        Transform3d camera = new Transform3d(new Translation3d(0, 0, 0), new Rotation3d()).plus(Offset.FIX);
        // on bore, 1 radian
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Transform3d robotToTarget = TargetLocalizer.robotToTarget3d(camera, target, 1);
        // straight ahead, 1m away
        assertEquals(1, robotToTarget.getX(), DELTA);
        assertEquals(0, robotToTarget.getY(), DELTA);
        assertEquals(0, robotToTarget.getZ(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getX(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getY(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getZ(), DELTA);
    }

    @Test
    void testRobotToTarget3d2() {
        // camera level
        Transform3d camera = new Transform3d(new Translation3d(0, 0, 0), new Rotation3d()).plus(Offset.FIX);
        // 45 down, 1 radian
        Target target = new Target(0, new Unit3d(0, 1, 1), 1);
        Transform3d robotToTarget = TargetLocalizer.robotToTarget3d(camera, target, 1);
        // straight ahead and down
        assertEquals(0.707, robotToTarget.getX(), DELTA);
        assertEquals(0, robotToTarget.getY(), DELTA);
        assertEquals(-0.707, robotToTarget.getZ(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getX(), DELTA);
        assertEquals(0.785, robotToTarget.getRotation().getY(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getZ(), DELTA);
    }

    @Test
    void testRobotToTarget3d3() {
        // camera down
        Transform3d camera = new Transform3d(new Translation3d(0, 0, 0),
                new Rotation3d(0, Math.PI / 4, 0)).plus(Offset.FIX);
        // on bore, 1 radian
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Transform3d robotToTarget = TargetLocalizer.robotToTarget3d(camera, target, 1);
        // straight ahead and down
        assertEquals(0.707, robotToTarget.getX(), DELTA);
        assertEquals(0, robotToTarget.getY(), DELTA);
        assertEquals(-0.707, robotToTarget.getZ(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getX(), DELTA);
        assertEquals(0.785, robotToTarget.getRotation().getY(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getZ(), DELTA);
    }

    @Test
    void testRobotToTarget3d4() {
        // camera level
        Transform3d camera = new Transform3d(new Translation3d(0, 0, 0), new Rotation3d()).plus(Offset.FIX);
        // on bore, 0.5 radian (further away)
        Target target = new Target(0, new Unit3d(0, 0, 1), 0.5f);
        Transform3d robotToTarget = TargetLocalizer.robotToTarget3d(camera, target, 1);
        // straight ahead, 2m away
        assertEquals(2, robotToTarget.getX(), DELTA);
        assertEquals(0, robotToTarget.getY(), DELTA);
        assertEquals(0, robotToTarget.getZ(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getX(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getY(), DELTA);
        assertEquals(0, robotToTarget.getRotation().getZ(), DELTA);
    }

    @Test
    void testRobotToTarget2d1() {
        // camera level
        Transform3d camera = new Transform3d(new Translation3d(0, 0, 1), new Rotation3d()).plus(Offset.FIX);
        // down 45
        Target target = new Target(0, new Unit3d(0, 1, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        assertEquals(1, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testRobotToTarget2d2() {
        // camera down 45
        Transform3d camera = new Transform3d(new Translation3d(0, 0, 1), new Rotation3d(0, Math.PI / 4, 0))
                .plus(Offset.FIX);
        // on-bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        assertEquals(1, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testRobotToTarget2d3() {
        // pitch 45 down, straight ahead, roll doesn't matter for this case.
        Transform3d camera = new Transform3d(new Translation3d(0, 0, 1), new Rotation3d(1, Math.PI / 4, 0))
                .plus(Offset.FIX);
        // on-bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        assertEquals(1, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testRotation3d() {
        // constructor uses extrinsic rotations in x, y, z order,
        // so this pitches down and then yaws.
        Rotation3d r = new Rotation3d(0, Math.PI / 2, -Math.PI / 2);
        // we get the same angles out
        assertEquals(0, r.getX(), DELTA);
        assertEquals(Math.PI / 2, r.getY(), DELTA);
        assertEquals(-Math.PI / 2, r.getZ(), DELTA);
        // this is one of the ways to get back to zero
        Rotation3d r2 = r.rotateBy(new Rotation3d(-Math.PI / 2, 0, Math.PI / 2));
        assertEquals(0, r2.getX(), DELTA);
        assertEquals(0, r2.getY(), DELTA);
        assertEquals(0, r2.getZ(), DELTA);
    }

    @Test
    void testRobotToTarget1() {
        // given a robot-relative camera offset and a camera-relative rotation,
        // produce the corresponding robot-relative transform
        // camera level
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, 0, 0)).plus(Offset.FIX);
        // sight on-bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Transform3d robotRelative = TargetLocalizer.lookAtTarget(camera, target.bearing());
        assertEquals(0, robotRelative.getX(), DELTA);
        assertEquals(0, robotRelative.getY(), DELTA);
        assertEquals(1, robotRelative.getZ(), DELTA);
        // robot relative rotation is the same as the camera-relative translation since
        // the camera is parallel
        assertEquals(0, robotRelative.getRotation().getX(), DELTA);
        assertEquals(0, robotRelative.getRotation().getY(), DELTA);
        assertEquals(0, robotRelative.getRotation().getZ(), DELTA);
    }

    @Test
    void testRobotToTarget2() {
        // camera down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI / 4, 0)).plus(Offset.FIX);
        // sight on-bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Transform3d robotRelative = TargetLocalizer.lookAtTarget(camera, target.bearing());
        assertEquals(0, robotRelative.getX(), DELTA);
        assertEquals(0, robotRelative.getY(), DELTA);
        assertEquals(1, robotRelative.getZ(), DELTA);
        // robot relative rotation is down 45
        assertEquals(0, robotRelative.getRotation().getX(), DELTA);
        assertEquals(Math.PI / 4, robotRelative.getRotation().getY(), DELTA);
        assertEquals(0, robotRelative.getRotation().getZ(), DELTA);
    }

    @Test
    void testRobotToTarget3() {
        // camera down 90, facing the floor
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI / 2, 0)).plus(Offset.FIX);
        // sight is on bore
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        Transform3d robotRelative = TargetLocalizer.lookAtTarget(camera, target.bearing());
        assertEquals(0, robotRelative.getX(), DELTA);
        assertEquals(0, robotRelative.getY(), DELTA);
        assertEquals(1, robotRelative.getZ(), DELTA);
        //
        assertEquals(0.0, robotRelative.getRotation().getX(), DELTA);
        // this just yields the same thing as the camera
        assertEquals(1.571, robotRelative.getRotation().getY(), DELTA);
        //
        assertEquals(0.0, robotRelative.getRotation().getZ(), DELTA);
    }

    @Test
    void testRobotToTarget4() {
        // camera is pitched down 90, facing the floor
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI / 2, 0)).plus(Offset.FIX);
        // sight left 45
        Target target = new Target(0, new Unit3d(-1, 0, 1), 1);
        Transform3d robotRelative = TargetLocalizer.lookAtTarget(camera, target.bearing());
        assertEquals(0, robotRelative.getX(), DELTA);
        assertEquals(0, robotRelative.getY(), DELTA);
        assertEquals(1, robotRelative.getZ(), DELTA);
        // pi/2 roll, this is irrelevant
        assertEquals(1.571, robotRelative.getRotation().getX(), DELTA);
        // pi/4 pitch
        assertEquals(0.785, robotRelative.getRotation().getY(), DELTA);
        // pi/2 yaw
        assertEquals(1.571, robotRelative.getRotation().getZ(), DELTA);
        // result is 45 left, which is correct.
    }

    @Test
    void testRobotToTarget5() {
        // camera down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI / 4, 0)).plus(Offset.FIX);
        // sight left 45
        Target target = new Target(0, new Unit3d(-1, 0, 1), 1);
        Transform3d robotRelative = TargetLocalizer.lookAtTarget(camera, target.bearing());
        assertEquals(0, robotRelative.getX(), DELTA);
        assertEquals(0, robotRelative.getY(), DELTA);
        assertEquals(1, robotRelative.getZ(), DELTA);
        // irrelevant roll
        assertEquals(0.615, robotRelative.getRotation().getX(), DELTA);
        // down less than 45, since the yaw pulls it down
        assertEquals(0.523, robotRelative.getRotation().getY(), DELTA);
        // left more than 45, due to the camera tilt
        assertEquals(0.955, robotRelative.getRotation().getZ(), DELTA);
    }

    @Test
    void testRobotToTarget6() {
        // this case is similar to the case above, down and left
        // but the camera is not rotated so the actual angles are different
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, 0, 0)).plus(Offset.FIX);
        // sight is down and to the left
        Target target = new Target(0, new Unit3d(-1, 1, 1), 1);
        Transform3d robotRelative = TargetLocalizer.lookAtTarget(camera, target.bearing());
        // robot relative translation is the same as the camera translation
        assertEquals(0, robotRelative.getX(), DELTA);
        assertEquals(0, robotRelative.getY(), DELTA);
        assertEquals(1, robotRelative.getZ(), DELTA);
        // irrelevant roll
        assertEquals(0.262, robotRelative.getRotation().getX(), DELTA);
        // down less than 45 because the yaw pulls it down
        assertEquals(0.615, robotRelative.getRotation().getY(), DELTA);
        // left exactly 45 because the camera is level
        assertEquals(0.785, robotRelative.getRotation().getZ(), DELTA);
    }

    @Test
    void testRobotToTarget7() {
        // camera is rolled 90 and pitched down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(Math.PI / 2, Math.PI / 4, 0)).plus(Offset.FIX);
        // in camera sight is down 45 which means left 45 in the rotated frame
        Target target = new Target(0, new Unit3d(0, 1, 1), 1);
        Transform3d robotRelative = TargetLocalizer.lookAtTarget(camera, target.bearing());
        // robot relative translation is the same as the camera translation
        assertEquals(0, robotRelative.getX(), DELTA);
        assertEquals(0, robotRelative.getY(), DELTA);
        assertEquals(1, robotRelative.getZ(), DELTA);
        // irrelevant roll
        assertEquals(2.186, robotRelative.getRotation().getX(), DELTA);
        // just like the non-rolled case
        assertEquals(0.523, robotRelative.getRotation().getY(), DELTA);
        // just like the non-rolled case.
        assertEquals(0.955, robotRelative.getRotation().getZ(), DELTA);
    }

    @Test
    void testFloorIntersection1() {
        // camera 45 down
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI / 4, 0)).plus(Offset.FIX);
        // sight 45 left
        Target target = new Target(0, new Unit3d(-1, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // bore is pointing at x=1
        assertEquals(1, position.getX(), DELTA);
        // distance to the floor is sqrt(2) so y is equal to that
        assertEquals(1.414, position.getY(), DELTA);
    }

    @Test
    void testFloorIntersection2() {
        // camera level
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, 0, 0)).plus(Offset.FIX);
        // target is down and to the left
        Target target = new Target(0, new Unit3d(-1, 1, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        assertEquals(1, position.getX(), DELTA);
        assertEquals(1, position.getY(), DELTA);
    }

    @Test
    void testFloorIntersection3() {
        // camera level
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, 0, 0)).plus(Offset.FIX);
        // target is down and to the left
        Target target = new Target(0, new Unit3d(-1, 0.5, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        // shallow angle means further away.
        assertEquals(2, position.getX(), DELTA);
        assertEquals(2, position.getY(), DELTA);
    }

    @Test
    void testFloorIntersection4() {
        // camera 90 down, facing the floor
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI / 2, 0)).plus(Offset.FIX);
        // sight is to the left
        Target target = new Target(0, new Unit3d(-1, 0, 1), 1);
        Translation2d position = TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).get();
        assertEquals(0, position.getX(), DELTA);
        // camera altitude is 1, sight is 45 off bore, so Y is 1
        assertEquals(1, position.getY(), DELTA);
    }

    @Test
    void testAboveHorizon1() {
        // what happens above the horizon?
        Transform3d robotRelative = new Transform3d(0, 0, 1, new Rotation3d(0, -1, 0));
        assertTrue(TargetLocalizer.intersectFloor(robotRelative).isEmpty());
    }

    @Test
    void testAboveHorizon2() {
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, -Math.PI / 4, 0)).plus(Offset.FIX);
        Target target = new Target(0, new Unit3d(0, 0, 1), 1);
        assertTrue(TargetLocalizer.robotToTarget2d(
                camera, target, 0.2).isEmpty());
    }

    @Test
    void testIntersectFloor1() {
        // straight down should be zero
        Translation2d t = TargetLocalizer.intersectFloor(
                new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI / 2, 0))).orElseThrow();
        assertEquals(0, t.getX(), DELTA);
        assertEquals(0, t.getY(), DELTA);
    }

    @Test
    void testIntersectFloor2() {
        // 45 ahead
        Translation2d t = TargetLocalizer.intersectFloor(
                new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI / 4, 0))).orElseThrow();
        assertEquals(1, t.getX(), DELTA);
        assertEquals(0, t.getY(), DELTA);
    }

    @Test
    void testIntersectFloor3() {
        // 45 left
        Translation2d t = TargetLocalizer.intersectFloor(
                new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI / 4, Math.PI / 2))).orElseThrow();
        assertEquals(0, t.getX(), DELTA);
        assertEquals(1, t.getY(), DELTA);
    }

    @Test
    void testIntersectFloor4() {
        // 45 ahead constructed the way the camera does
        Rotation3d r = new Rotation3d(VecBuilder.fill(1, 0, 0), VecBuilder.fill(1, 0, -1));
        assertEquals(0, r.getX(), DELTA);
        assertEquals(Math.PI / 4, r.getY(), DELTA);
        assertEquals(0, r.getZ(), DELTA);
        Translation2d t = TargetLocalizer.intersectFloor(
                new Transform3d(0, 0, 1, r)).orElseThrow();
        assertEquals(1, t.getX(), DELTA);
        assertEquals(0, t.getY(), DELTA);
    }

    @Test
    void testIntersectFloor5() {
        // oblique constructed the way the camera does
        Rotation3d r = new Rotation3d(VecBuilder.fill(1, 0, 0), VecBuilder.fill(1, 1, -1));
        // note weird roll
        assertEquals(0.262, r.getX(), DELTA);
        assertEquals(0.615, r.getY(), DELTA);
        assertEquals(0.785, r.getZ(), DELTA);
        Translation2d t = TargetLocalizer.intersectFloor(
                new Transform3d(0, 0, 1, r)).orElseThrow();
        // but the answer turns out right
        assertEquals(1, t.getX(), DELTA);
        assertEquals(1, t.getY(), DELTA);
    }

    @Test
    void testIntersectFloor6() {
        // oblique constructed the way the camera does
        Rotation3d r = new Rotation3d(VecBuilder.fill(1, 0, 0), VecBuilder.fill(1, 1, -0.5));
        assertEquals(0.142, r.getX(), DELTA);
        assertEquals(0.340, r.getY(), DELTA);
        assertEquals(0.785, r.getZ(), DELTA);
        Translation2d t = TargetLocalizer.intersectFloor(
                new Transform3d(0, 0, 1, r)).orElseThrow();
        assertEquals(2, t.getX(), DELTA);
        assertEquals(2, t.getY(), DELTA);
    }

    @Test
    void testIntersectFloor7() {
        // oblique constructed the way the camera does
        Rotation3d r = new Rotation3d(VecBuilder.fill(1, 0, 0), VecBuilder.fill(1, 0.5, -0.5));
        assertEquals(0.101, r.getX(), DELTA);
        assertEquals(0.420, r.getY(), DELTA);
        assertEquals(0.464, r.getZ(), DELTA);
        Translation2d t = TargetLocalizer.intersectFloor(
                new Transform3d(0, 0, 1, r)).orElseThrow();
        assertEquals(2, t.getX(), DELTA);
        assertEquals(1, t.getY(), DELTA);
    }

    @Test
    void testSightInRobotCoordsToTranslation2d8() {
        for (double y = -1; y <= 1; y += 0.1) {
            for (double z = -1; z < -0.1; z += 0.1) {
                if (DEBUG)
                    System.out.printf("y %6.3f z %6.3f\n", y, z);
                Rotation3d r = new Rotation3d(VecBuilder.fill(1, 0, 0), VecBuilder.fill(1, y, z));
                Translation2d t = TargetLocalizer.intersectFloor(
                        new Transform3d(0, 0, 1, r)).orElseThrow();
                assertEquals(-1 / z, t.getX(), DELTA);
                assertEquals(-y / z, t.getY(), DELTA);
            }
        }
    }

    @Test
    void testLocalToWorld1() {
        Pose2d worldToRobot = new Pose2d();
        Translation2d robotToTarget = new Translation2d(1, 0);
        Translation2d position = TargetLocalizer.localToWorld(
                worldToRobot, robotToTarget);
        // since the robot is at the origin this doesn't do anything.
        assertEquals(1, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testLocalToWorld2() {
        Pose2d worldToRobot = new Pose2d(1, 0, new Rotation2d());
        Translation2d robotToTarget = new Translation2d(1, 0);
        Translation2d position = TargetLocalizer.localToWorld(
                worldToRobot, robotToTarget);
        // since the robot is at the origin this doesn't do anything.
        assertEquals(2, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testLocalToWorld3() {
        Pose2d worldToRobot = new Pose2d(1, 0, new Rotation2d(Math.PI / 4));
        Translation2d robotToTarget = new Translation2d(1, 0);
        Translation2d position = TargetLocalizer.localToWorld(
                worldToRobot, robotToTarget);
        // since the robot is at the origin this doesn't do anything.
        assertEquals(1.707, position.getX(), DELTA);
        assertEquals(0.707, position.getY(), DELTA);
    }

}
