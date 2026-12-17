package org.team100.lib.localization.gtsam;

import java.util.Collection;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

import gtsam.Cal3DS2;
import gtsam.FixedLagSmoother.KeyTimestampMap;
import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.PlanarProjectionFactor1;
import gtsam.PlanarProjectionFactor4;
import gtsam.Values;
import gtsam.Vector2;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;
import gtsam.noiseModel.Robust;
import gtsam.noiseModel.mEstimator.Huber;

public class Vision {

    /**
     * Calibration for "calibrated camera" with unit focal length, zero center, and
     * no distortion.
     */
    public static final Cal3DS2 CALIBRATED = new Cal3DS2(1, 1, 0, 0, 0, 0, 0);
    // The camera itself is good to a pixel; the apriltag detector
    // might be good to a few pixels, depending on the lens, and the
    // lens calibration might be good to a pixel.
    // TODO: look carefully at camera accuracy
    // TODO: add noise near the edges.
    // note normalized pixel noise scales with focal length
    static final shared_ptr<Diagonal> PX_NOISE_LOW = Diagonal.Sigmas(
            new Vector2(2e-3, 2e-3));

    // Pixel noise.
    // note normalized pixel noise scales with focal length
    static final shared_ptr<Diagonal> PX_NOISE_HIGH = Diagonal.Sigmas(
            new Vector2(2e-2, 2e-2));

    // Huber loss is quadratic for small values (like least-squares) but
    // linear for large values (to avoid overweighing them).
    // https://en.wikipedia.org/wiki/Huber_loss
    // note normalized pixel noise scales with focal length
    static final shared_ptr<Robust> PX_NOISE = Robust.Create(
            Huber.Create(2),
            Diagonal.Sigmas(new Vector2(2e-3, 2e-3)));

    /**
     * @return A list of microsecond timestamps that need pose values, timestamps,
     *         prior factors, and between factors (if possible).
     */
    static Collection<Long> vision(
            Values m_result,
            List<Correspondence> corners,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        // Accumulate unique timestamps since they can be repeated.
        Set<Long> timestamps = new TreeSet<>();
        for (Correspondence corner : corners) {
            projection(corner, newFactors, newValues, newTimestamps);
            timestamps.add((long) (corner.timestampSec * 1e6));
        }
        return timestamps;
    }

    /** Add a planar projection factor for each corner. */
    private static void projection(
            Correspondence corner,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        double timestamp = corner.timestampSec;
        // Pose2 key
        Key x = Keys.poseKey(timestamp);
        Translation3d[] landmark = corner.landmarks;
        Translation2d[] measurement = corner.measurements;
        // z axis is pointing down the bore, x to the right.
        Transform3d offset = corner.offset;

        for (int i = 0; i < 4; ++i) {
            // Use CalibratedCamera.
            newFactors.add(PlanarProjectionFactor4.newPlanarProjectionFactor4(
                    x,
                    Geometry.toPoint3(landmark[i]),
                    Geometry.toPoint2(measurement[i]),
                    Geometry.toPose3(offset),
                    noise()));
        }
    }

    /** Add a planar projection factor for each corner. */
    @SuppressWarnings("unused")
    private static void projection1(
            Correspondence corner,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        double timestamp = corner.timestampSec;
        // Pose2 key
        Key x = Keys.poseKey(timestamp);
        Translation3d[] landmark = corner.landmarks;
        Translation2d[] measurement = corner.measurements;
        // z axis is pointing down the bore, x to the right.
        Transform3d offset = corner.offset;

        for (int i = 0; i < 4; ++i) {
            // Admits non-unity calibration if desired.
            newFactors.add(PlanarProjectionFactor1.newPlanarProjectionFactor1(
                    x,
                    Geometry.toPoint3(landmark[i]),
                    Geometry.toPoint2(measurement[i]),
                    Geometry.toPose3(offset),
                    Vision.CALIBRATED,
                    noise()));
        }
    }

    static shared_ptr<? extends gtsam.noiseModel.Base> noise() {
        if (Experiments.INSTANCE.enabled(Experiment.HighVisionNoise))
            return PX_NOISE_HIGH;
        return PX_NOISE_LOW;
    }

}
