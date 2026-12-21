package org.team100.lib.targeting.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Offset;
import org.team100.lib.targeting.TargetLocalizer;
import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class SimulatedObjectDetectorTest {
    private static final double DELTA = 0.001;

    @BeforeAll
    static void tunable() {
        // Stop the TunableRegistry complaining about a missing backend.
        TunableRegistry.registerBackend("", new MockTunableBackend());
    }

    @Test
    void testPose() {
        // camera is 1m up, down 45
        Transform3d robotToCamera = new Transform3d(
                new Translation3d(0, 0, 1),
                new Rotation3d(0, Math.toRadians(45), 0)).plus(Offset.FIX);

        Pose2d worldToRobot = new Pose2d();

        // goal is straight ahead, same as height, so should be on-bore
        Translation2d[] objects = { new Translation2d(1, 0) };
        List<Target> targets = SimulatedObjectDetector.getTargets(
                0, worldToRobot, robotToCamera, objects, 1);

        assertEquals(1, targets.size());
        // on-bore
        assertEquals(0, targets.get(0).bearing().getX(), DELTA);
        assertEquals(0, targets.get(0).bearing().getY(), DELTA);
        assertEquals(1, targets.get(0).bearing().getZ(), DELTA);

        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, targets.get(0), 0.2).get();
        // we should get back the goal
        assertEquals(1, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testPose2() {
        // camera is 1m up, level
        Transform3d robotToCamera = new Transform3d(
                new Translation3d(0, 0, 1),
                new Rotation3d()).plus(Offset.FIX);

        Pose2d worldToRobot = new Pose2d();

        // goal is straight ahead, 2x further than height, so ~26 degrees down
        Translation2d[] objects = { new Translation2d(2, 0) };

        List<Target> targets = SimulatedObjectDetector.getTargets(
                0, worldToRobot, robotToCamera, objects, 1);

        assertEquals(1, targets.size());
        assertEquals(0, targets.get(0).bearing().getX(), DELTA);
        assertEquals(0.447, targets.get(0).bearing().getY(), DELTA);
        assertEquals(0.894, targets.get(0).bearing().getZ(), DELTA);

        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, targets.get(0), 0.2).get();
        // we should get back the goal
        assertEquals(2, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);
    }

    @Test
    void testPose3() {
        // camera is 1m up, level
        Transform3d robotToCamera = new Transform3d(
                new Translation3d(0, 0, 1),
                new Rotation3d()).plus(Offset.FIX);

        Pose2d worldToRobot = new Pose2d();

        // object is to the left, 2x further than height, so ~26 degrees
        Translation2d[] objects = { new Translation2d(2, 1) };
        List<Target> targets = SimulatedObjectDetector.getTargets(
                0, worldToRobot, robotToCamera, objects, 1);

        assertEquals(1, targets.size());
        assertEquals(-0.408, targets.get(0).bearing().getX(), DELTA);
        assertEquals(0.408, targets.get(0).bearing().getY(), DELTA);
        assertEquals(0.816, targets.get(0).bearing().getZ(), DELTA);

        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, targets.get(0), 0.2).get();
        // we should get back the goal
        assertEquals(2, position.getX(), DELTA);
        assertEquals(1, position.getY(), DELTA);
    }

    @Test
    void testPose5() {
        // camera is 1m up, 90 left
        Transform3d robotToCamera = new Transform3d(
                new Translation3d(0, 0, 1),
                new Rotation3d(0, 0, Math.PI / 2)).plus(Offset.FIX);

        Pose2d worldToRobot = new Pose2d();

        Translation2d[] objects = { new Translation2d(0, 2) };
        List<Target> targets = SimulatedObjectDetector.getTargets(
                0, worldToRobot, robotToCamera, objects, 1);

        assertEquals(1, targets.size());
        // camera should see target straight ahead
        assertEquals(0, targets.get(0).bearing().getX(), DELTA);
        assertEquals(0.447, targets.get(0).bearing().getY(), DELTA);
        assertEquals(0.894, targets.get(0).bearing().getZ(), DELTA);

        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, targets.get(0), 0.2).get();

        // we should get back the goal
        assertEquals(0, position.getX(), DELTA);
        assertEquals(2, position.getY(), DELTA);
    }

    @Test
    void testPose6a() {
        Pose2d robot = new Pose2d();
        Pose2d object = new Pose2d(new Translation2d(2, 0), new Rotation2d());
        Translation2d relative = object.relativeTo(robot).getTranslation();
        assertEquals(2, relative.getX(), DELTA);
        assertEquals(0, relative.getY(), DELTA);
    }

    @Test
    void testPose6b() {
        Pose2d robot = new Pose2d(new Translation2d(), new Rotation2d(Math.PI / 2));
        Pose2d object = new Pose2d(new Translation2d(2, 0), new Rotation2d());
        Translation2d relative = object.relativeTo(robot).getTranslation();
        assertEquals(0, relative.getX(), DELTA);
        assertEquals(-2, relative.getY(), DELTA);
    }

    @Test
    void testPose6c() {
        Pose2d robot = new Pose2d();
        Pose2d object = new Pose2d(new Translation2d(2, 0), new Rotation2d());
        Translation2d relative = object.relativeTo(robot).getTranslation();
        assertEquals(2, relative.getX(), DELTA);
        assertEquals(0, relative.getY(), DELTA);
        Transform3d robotToObject = new Transform3d(
                new Translation3d(relative.getX(), relative.getY(), 0),
                new Rotation3d());
        // camera 1m up
        Transform3d robotToCamera = new Transform3d(new Translation3d(0, 0, 1), new Rotation3d());
        Transform3d cameraToRobot = robotToCamera.inverse();
        Transform3d cameraToObject = robotToObject.plus(cameraToRobot);
        // 2m ahead
        assertEquals(2, cameraToObject.getX(), DELTA);
        assertEquals(0, cameraToObject.getY(), DELTA);
        // 1m down from camera
        assertEquals(-1, cameraToObject.getZ(), DELTA);
        // no rotation
        assertEquals(0, cameraToObject.getRotation().getX(), DELTA);
        assertEquals(0, cameraToObject.getRotation().getY(), DELTA);
        assertEquals(0, cameraToObject.getRotation().getZ(), DELTA);
    }

    @Test
    void testCameraToObject7() {

        // robot at origin
        Pose2d worldToRobot = new Pose2d();

        // camera 1m up, level
        Transform3d robotToCamera = new Transform3d(
                new Translation3d(0, 0, 1), new Rotation3d()).plus(Offset.FIX);

        Translation2d location = new Translation2d(1, 0);

        Transform3d cameraToObject = SimulatedObjectDetector.getCameraToObject(
                worldToRobot, robotToCamera, location);

        // 1m ahead
        assertEquals(0, cameraToObject.getX(), DELTA);
        assertEquals(1, cameraToObject.getY(), DELTA);
        // 1m down from camera
        assertEquals(1, cameraToObject.getZ(), DELTA);
        //
        assertEquals(0, cameraToObject.getRotation().getX(), DELTA);
        assertEquals(-Math.PI / 2, cameraToObject.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 2, cameraToObject.getRotation().getZ(), DELTA);

        Target target = SimulatedObjectDetector.getTarget(
                0, worldToRobot, robotToCamera, location, 1).get();

        assertEquals(0, target.bearing().getX(), DELTA);
        assertEquals(0.707, target.bearing().getY(), DELTA);
        assertEquals(0.707, target.bearing().getZ(), DELTA);

        // do we get back the original pose?

        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, target, 0.2).get();
        // we should get back the goal
        assertEquals(1, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);

    }

    @Test
    void testCameraToObject7a() {

        // this is the same case as above, but further away
        // robot at origin
        Pose2d worldToRobot = new Pose2d();

        // camera 1m up, level
        Transform3d robotToCamera = new Transform3d(
                new Translation3d(0, 0, 1), new Rotation3d()).plus(Offset.FIX);

        // further away
        Translation2d location = new Translation2d(2, 0);

        Transform3d cameraToObject = SimulatedObjectDetector.getCameraToObject(
                worldToRobot, robotToCamera, location);

        assertEquals(0, cameraToObject.getX(), DELTA);
        assertEquals(1, cameraToObject.getY(), DELTA);
        assertEquals(2, cameraToObject.getZ(), DELTA);
        assertEquals(0, cameraToObject.getRotation().getX(), DELTA);
        assertEquals(-Math.PI / 2, cameraToObject.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 2, cameraToObject.getRotation().getZ(), DELTA);

        Target target = SimulatedObjectDetector.getTarget(
                0, worldToRobot, robotToCamera, location, 1).get();

        assertEquals(0, target.bearing().getX(), DELTA);
        assertEquals(0.447, target.bearing().getY(), DELTA);
        assertEquals(0.894, target.bearing().getZ(), DELTA);

        // do we get back the original pose?

        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, target, 0.2).get();
        // we should get back the goal
        assertEquals(2, position.getX(), DELTA);
        assertEquals(0, position.getY(), DELTA);

    }

    @Test
    void testCameraToObject8() {

        // robot at origin
        Pose2d robotPose = new Pose2d();

        // camera 1m up, looking left
        Transform3d cameraInRobotCoordinates = new Transform3d(
                new Translation3d(0, 0, 1), new Rotation3d(0, 0, Math.PI / 2)).plus(Offset.FIX);

        Translation2d location = new Translation2d(0, 2);

        Transform3d cameraToObject = SimulatedObjectDetector.getCameraToObject(
                robotPose, cameraInRobotCoordinates, location);

        assertEquals(0, cameraToObject.getX(), DELTA);
        assertEquals(1, cameraToObject.getY(), DELTA);
        assertEquals(2, cameraToObject.getZ(), DELTA);
        assertEquals(Math.PI / 2, cameraToObject.getRotation().getX(), DELTA);
        assertEquals(0, cameraToObject.getRotation().getY(), DELTA);
        assertEquals(0, cameraToObject.getRotation().getZ(), DELTA);

    }

    @Test
    void testPose9() {
        Pose2d robotPose = new Pose2d();
        Transform3d cameraInRobotCoordinates = new Transform3d(
                new Translation3d(0, 0, 1),
                new Rotation3d(0, Math.PI / 4, Math.PI / 2)).plus(Offset.FIX);
        Translation2d location = new Translation2d(0, 2);
        Transform3d cameraToObject = SimulatedObjectDetector.getCameraToObject(
                robotPose, cameraInRobotCoordinates, location);
        assertEquals(0, cameraToObject.getX(), DELTA);
        assertEquals(-0.707, cameraToObject.getY(), DELTA);
        assertEquals(2.121, cameraToObject.getZ(), DELTA);
        assertEquals(2.356, cameraToObject.getRotation().getX(), DELTA);
        assertEquals(0, cameraToObject.getRotation().getY(), DELTA);
        assertEquals(0, cameraToObject.getRotation().getZ(), DELTA);

    }

    @Test
    void testPose10() {
        Pose2d worldToRobot = new Pose2d();
        Transform3d robotToCamera = new Transform3d(
                new Translation3d(0, 0, 1), new Rotation3d(0, Math.PI / 4, Math.PI / 2)).plus(Offset.FIX);
        Translation2d object = new Translation2d(0, 2);
        Target target = SimulatedObjectDetector.getTarget(
                0, worldToRobot, robotToCamera, object, 1).get();
        assertEquals(0, target.bearing().getX(), DELTA);
        assertEquals(-0.316, target.bearing().getY(), DELTA);
        assertEquals(0.949, target.bearing().getZ(), DELTA);

        // do we get back the original pose?

        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, target, 0.2).get();
        // we should get back the goal
        assertEquals(0, position.getX(), DELTA);
        assertEquals(2, position.getY(), DELTA);

    }

    @Test
    void testPose11() {
        Pose2d worldToRobot = new Pose2d();
        // camera 1m up, looking left
        Transform3d robotToCamera = new Transform3d(
                new Translation3d(0, 0, 1), new Rotation3d(0, Math.PI / 4, Math.PI / 2)).plus(Offset.FIX);
        Translation2d object = new Translation2d(0, 1);
        Target target = SimulatedObjectDetector.getTarget(
                0, worldToRobot, robotToCamera, object, 1).get();

        assertEquals(0, target.bearing().getX(), DELTA);
        assertEquals(0, target.bearing().getY(), DELTA);
        assertEquals(1, target.bearing().getZ(), DELTA);

        // do we get back the original pose?

        Translation2d position = TargetLocalizer.world(
                worldToRobot, robotToCamera, target, 0.2).get();
        // we should get back the goal
        assertEquals(0, position.getX(), DELTA);
        assertEquals(1, position.getY(), DELTA);

    }
}
