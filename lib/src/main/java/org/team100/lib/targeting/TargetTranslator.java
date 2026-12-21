package org.team100.lib.targeting;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.state.StateSE2;
import org.team100.lib.targeting.Targets.TargetMeasurement;
import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Transform targets into field-relative targets.
 */
public class TargetTranslator {
    private static final boolean DEBUG = false;

    /** Ignore targets farther away than this. */
    private static final double MAX_DISTANCE = 4.0;

    /** state = f(takt seconds) from history. */
    private final DoubleFunction<StateSE2> m_history;

    public TargetTranslator(DoubleFunction<StateSE2> history) {
        m_history = history;
    }

    /**
     * Convert camera-observed Targets into field-relative TargetMeasurements.
     * 
     * @param camera  for offset
     * @param targets from the camera
     * @param size    of the target, meters, for computing range.
     */
    List<TargetMeasurement> convert(Camera camera, Target[] targets, double size) {
        if (DEBUG)
            System.out.println("TargetTranslator.convert()");
        List<TargetMeasurement> measurements = new ArrayList<>();
        for (Target target : targets) {
            // Server timestamp in sec
            double timeSec = (double) target.getTimestamp() / 1e6;
            if (DEBUG)
                System.out.printf("sight %s\n", target.bearing());
            Pose2d worldToRobot = m_history.apply(timeSec).pose();
            if (DEBUG)
                System.out.printf("pose %s\n", worldToRobot);
            // note this is the z-bore offset
            Transform3d robotToCamera = Offset.get(camera).offset();
            if (DEBUG)
                System.out.printf("offset %s\n", robotToCamera);
            Optional<Translation2d> ot = TargetLocalizer.world(
                    worldToRobot, robotToCamera, target, size);
            if (ot.isEmpty())
                continue;
            Translation2d position = ot.get();
            double distance = position.getDistance(worldToRobot.getTranslation());
            if (distance > MAX_DISTANCE) {
                if (DEBUG) {
                    System.out.println("Target is too far away.");
                    System.out.printf("%s %s %f", position, worldToRobot, distance);
                }
                continue;
            }
            measurements.add(new TargetMeasurement(timeSec, position));
        }
        return measurements;
    }

}
