package org.team100.lib.localization.gtsam;

import java.util.Collection;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

import gtsam.FixedLagSmoother.KeyTimestampMap;
import gtsam.GenericProjectionFactor4;
import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.Values;
import gtsam.Vector2;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;

/** Same as Vision.java but for 3d pose. */
public class Vision3d {

    static final shared_ptr<Diagonal> PX_NOISE = Diagonal.Sigmas(
            new Vector2(2e-3, 2e-3));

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

    private static void projection(
            Correspondence corner,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        double timestamp = corner.timestampSec;
        // Pose3 key
        Key x = Keys.poseKey(timestamp);
        Translation3d[] landmark = corner.landmarks;
        Translation2d[] measurement = corner.measurements;
        // z axis is pointing down the bore, x to the right.
        Transform3d offset = corner.offset;

        for (int i = 0; i < 4; ++i) {
            newFactors.add(GenericProjectionFactor4.newGenericProjectionFactor4(
                    x,
                    Geometry.toPoint3(landmark[i]),
                    Geometry.toPoint2(measurement[i]),
                    Geometry.toPose3(offset),
                    PX_NOISE,
                    false));
        }
    }
}
