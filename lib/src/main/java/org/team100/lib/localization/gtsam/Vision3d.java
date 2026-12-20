package org.team100.lib.localization.gtsam;

import java.util.Collection;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

import org.team100.lib.localization.network.Fix;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

import gtsam.FixedLagSmoother.KeyTimestampMap;
import gtsam.GenericProjectionFactor4;
import gtsam.Key;
import gtsam.Matrix;
import gtsam.NonlinearFactorGraph;
import gtsam.Values;
import gtsam.noiseModel.Gaussian;

/**
 * Same as Vision.java but for 3d pose.
 * 
 * TODO: wrap fix noise with Robust?
 */
public class Vision3d {

    // static final shared_ptr<Diagonal> PX_NOISE = Diagonal.Sigmas(
    // new Vector2(2e-3, 2e-3));

    static Collection<Long> vision(
            Values m_result,
            List<Correspondence> correspondences,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        // Accumulate unique timestamps since they can be repeated.
        Set<Long> timestamps = new TreeSet<>();
        for (Correspondence correspondence : correspondences) {
            projection(correspondence, newFactors, newValues, newTimestamps);
            timestamps.add((long) (correspondence.meanTimestampSec() * 1e6));
        }
        return timestamps;
    }

    private static void projection(
            Correspondence correspondence,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        double timestamp = correspondence.meanTimestampSec();
        // Pose3 key
        Key poseKey = Keys.poseKey(timestamp);
        Translation3d[] landmark = correspondence.getTag().corners();
        Fix[] measurement = correspondence.getMeasurements();
        // z axis is pointing down the bore, x to the right.
        Transform3d offset = correspondence.getOffset();
        // this offset is assumed to be noiseless, which is very wrong
        // TODO: transform fixed offset noise into pixels, depending on range
        // TODO: just inflate the pixel noise by a fixed amount?
        // TODO: make offset a variable?
        for (int i = 0; i < 4; ++i) {
            Fix fix = measurement[i];
            newFactors.add(GenericProjectionFactor4.newGenericProjectionFactor4(
                    poseKey,
                    Geometry.toPoint3(landmark[i]),
                    Geometry.toPoint2(fix.pd()),
                    Geometry.toPose3(offset),
                    Gaussian.Covariance(new Matrix(fix.covd()), false),
                    false));
        }
    }
}
