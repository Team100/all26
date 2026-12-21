package org.team100.lib.targeting;

import java.util.Optional;

import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.geometry.s2.Unit3d;
import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.util.Nat;

public class TargetLocalizer {
    private static final boolean DEBUG = false;

    /**
     * Adjust the camera offset so that the sighting turns out robot-relative.
     * 
     * This is the inverse of Offset.FIX.
     */
    private static Transform3d FIX = new Transform3d(0, 0, 0, new Rotation3d(
            MatBuilder.fill(Nat.N3(), Nat.N3(),
                    0, -1, 0, //
                    0, 0, -1, //
                    1, 0, 0)));

    /**
     * Using the robot pose and camera offset, compute the field-relative position
     * of the target.
     * 
     * Returns empty for impossible geometry (camera underground, target midair)
     * 
     * @param worldToRobot  for the target timestamp
     * @param robotToCamera camera offset to z-bore
     * @param target        from camera
     * @param size          target size in meters, for computing range
     */
    public static Optional<Translation2d> world(
            Pose2d worldToRobot, Transform3d robotToCamera, Target target, double size) {
        if (DEBUG) {
            System.out.print("world\n");
            System.out.printf("robotToCamera %s\n", robotToCamera);
        }

        Optional<Translation2d> opt = robotToTarget2d(robotToCamera, target, size);
        if (opt.isEmpty()) {
            if (DEBUG) {
                System.out.print("empty\n");
            }
            return Optional.empty();
        }
        Translation2d robotToTarget = opt.get();
        if (DEBUG)
            System.out.printf("robotRelative %s\n", robotToTarget);
        return Optional.of(localToWorld(worldToRobot, robotToTarget));
    }

    /**
     * Given a target and camera offset, compute the 2d robot-relative position of
     * the target.
     * 
     * Returns empty for impossible geometry (camera underground, target midair)
     * 
     * @param robotToCamera camera offset to z-bore
     * @param target        from camera
     * @param size          target size in meters, for computing range
     */
    static Optional<Translation2d> robotToTarget2d(
            Transform3d robotToCamera, Target target, double size) {
        if (Experiments.INSTANCE.enabled(Experiment.UseTargetRange)) {
            Transform3d robotToTarget3d = robotToTarget3d(robotToCamera, target, size);
            Translation2d robotToTarget2d = robotToTarget3d.getTranslation().toTranslation2d();
            return Optional.of(robotToTarget2d);
        } else {
            Transform3d lookAtTarget = lookAtTarget(robotToCamera, target.bearing());
            if (DEBUG)
                System.out.printf("robotToTarget %s\n", lookAtTarget);
            return intersectFloor(lookAtTarget);
        }
    }

    /**
     * Returns a transform from the robot pose to the target.
     * 
     * Does not check for impossible geometry.
     * 
     * @param robotToCamera camera offset to z-bore
     * @param target        from camera
     * @param size          actual target size, to compute actual range
     */
    static Transform3d robotToTarget3d(Transform3d robotToCamera, Target target, double size) {
        Rotation3d rotationFromZ = target.bearing().rotationFromZ();
        double rangeM = target.rangeMeters(size);
        // transform from camera to target
        Transform3d targetTransform = new Transform3d(0, 0, 0, rotationFromZ)
                .plus(new Transform3d(0, 0, rangeM, Rotation3d.ZERO));
        // compose camera offset with target and then rotate to x-forward.
        return robotToCamera.plus(targetTransform).plus(FIX);
    }

    /**
     * Convert a camera-relative target bearing into a robot-relative transform,
     * looking at the target with the x axis.
     */
    public static Transform3d lookAtTarget(Transform3d robotToCamera, Unit3d bearing) {
        // The camera offset is z-bore, and the target is z-bore, but we want the
        // robot-relative target to be x-bore, so we can compare it to the robot zero.
        if (DEBUG) {
            System.out.printf("robotToCamera %s\n", robotToCamera);
            System.out.printf("bearing %s\n", bearing);
        }
        Rotation3d rotationFromZ = bearing.rotationFromZ();
        Transform3d targetTransform = new Transform3d(0, 0, 0, rotationFromZ);
        // Compose the camera and target, and rotate to x-bore.
        return robotToCamera.plus(targetTransform).plus(FIX);
    }

    /**
     * Given a transform looking at the target, find the intersection with the
     * floor, and use that as the 2d target location.
     * 
     * Returns empty for impossible geometry (camera underground, target midair)
     */
    public static Optional<Translation2d> intersectFloor(Transform3d lookAtTarget) {
        if (DEBUG)
            System.out.printf("lookAtTarget %s\n", lookAtTarget);

        // the translation is just the camera position.
        double cameraX = lookAtTarget.getX();
        double cameraY = lookAtTarget.getY();
        double cameraZ = lookAtTarget.getZ();

        if (cameraZ <= 0) {
            if (DEBUG) {
                System.out.printf("camera is below the floor %f\n", cameraZ);
            }
            return Optional.empty();
        }

        double yaw = lookAtTarget.getRotation().getZ();
        if (DEBUG)
            System.out.printf("yaw %f\n", yaw);

        double pitch = lookAtTarget.getRotation().getY();
        if (DEBUG)
            System.out.printf("pitch %f\n", pitch);
        if (pitch <= 0) {
            if (DEBUG) {
                System.out.printf("target is above the horizon %f\n", pitch);
            }
            return Optional.empty();
        }
        // distance in 2d
        double distance2d = cameraZ / Math.tan(pitch);
        if (DEBUG)
            System.out.printf("d %f\n", distance2d);
        return Optional.of(new Translation2d(
                cameraX + distance2d * Math.cos(yaw),
                cameraY + distance2d * Math.sin(yaw)));
    }

    private TargetLocalizer() {
        //
    }

    /**
     * Convert local (robot-relative) translation to world (field-relative)
     * translation.
     */
    static Translation2d localToWorld(Pose2d worldToRobot, Translation2d robotToTarget) {
        return worldToRobot
                .transformBy(new Transform2d(robotToTarget, new Rotation2d()))
                .getTranslation();
    }
}
