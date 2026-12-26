package org.team100.lib.targeting.simulation;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.team100.lib.geometry.s2.Unit3d;
import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

public class SimulatedObjectDetector {
    private static final boolean DEBUG = false;

    /**
     * Gets a list of Targets. This does not implement rolling-shutter timing.
     * 
     * @param timeUs       timestamp in microseconds
     * @param robotPose    Pose of the robot
     * @param cameraOffset relative to the robot
     * @param objects      field relative translation of any objects
     * @param size         actual size in meters
     */
    public static List<Target> getTargets(
            long timeUs,
            Pose2d robotPose,
            Transform3d cameraOffset,
            Translation2d[] objects,
            double size) {
        ArrayList<Target> list = new ArrayList<>();
        for (Translation2d object : objects) {
            if (DEBUG) {
                System.out.printf("object %s\n", object);
            }
            getTarget(timeUs, robotPose, cameraOffset, object, size).ifPresent(list::add);
        }
        return list;
    }

    /**
     * Return the camera-relative rotation for the object, given the robot pose.
     * 
     * @param timeUs       including rolling shutter
     * @param robotPose    at the time
     * @param cameraOffset relative to robot
     * @param object       field-relative location
     * @param size         in meters
     */
    static Optional<Target> getTarget(
            long timeUs,
            Pose2d robotPose,
            Transform3d cameraOffset,
            Translation2d object,
            double size) {
        Transform3d cameraToObject = getCameraToObject(robotPose, cameraOffset, object);
        if (DEBUG)
            System.out.printf("getTarget %s\n", cameraToObject);

        Translation3d translation = cameraToObject.getTranslation();
        if (translation.getZ() < 0) {
            // behind
            return Optional.empty();
        }
        Unit3d bearing = new Unit3d(translation);
        Rotation3d rot = bearing.rotationFromZ();
        if (Math.abs(rot.getY()) >= 0.5 || Math.abs(rot.getZ()) >= 0.7) {
            if (DEBUG) {
                System.out.print("out of frame\n");
            }
            return Optional.empty();
        }
        if (DEBUG) {
            System.out.printf("unit3d %s\n", bearing);
        }

        // approximate angle is the ratio of size to distance.
        double distance = translation.getNorm();
        float subtendedAngle = (float) (size / distance);

        return Optional.of(new Target(timeUs, bearing, subtendedAngle));
    }

    /**
     * Find the transform relative to the camera.
     * 
     * @param robotPose    world-to-robot
     * @param cameraOffset robot-to-camera
     * @param location     world-to-object
     */
    static Transform3d getCameraToObject(
            Pose2d robotPose, Transform3d cameraOffset, Translation2d location) {
        Pose3d camera = new Pose3d(robotPose).plus(cameraOffset);
        Pose3d object = new Pose3d(new Translation3d(location), Rotation3d.ZERO);
        return new Transform3d(camera, object);
    }
}
