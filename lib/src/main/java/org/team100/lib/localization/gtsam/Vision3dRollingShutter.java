package org.team100.lib.localization.gtsam;

import java.util.List;
import java.util.Map.Entry;

import org.team100.lib.localization.OdoGyroMeasurement;
import org.team100.lib.localization.network.Fix;
import org.team100.lib.util.DiscreteTimeInterpolatableBuffer100;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

import gtsam.GenericProjectionFactor5;
import gtsam.Key;
import gtsam.Matrix;
import gtsam.NonlinearFactorGraph;
import gtsam.Values;
import gtsam.noiseModel.Gaussian;

/**
 * Same as Vision.java but for 3d pose.
 * 
 * TODO: wrap fix noise with Robust?
 * 
 * Note: camera offset is assumed to be noiseless, which is very wrong
 * TODO: transform fixed offset noise into pixels, depending on range
 * TODO: just inflate the pixel noise by a fixed amount?
 * TODO: make offset a variable?
 */
public class Vision3dRollingShutter {

    private final DiscreteTimeInterpolatableBuffer100<OdoGyroMeasurement<Rotation3d>> m_measurements;

    // static final shared_ptr<Diagonal> PX_NOISE = Diagonal.Sigmas(
    // new Vector2(2e-3, 2e-3));

    public Vision3dRollingShutter(
            DiscreteTimeInterpolatableBuffer100<OdoGyroMeasurement<Rotation3d>> measurements) {
        m_measurements = measurements;
    }

    void vision(
            Values m_result,
            List<Correspondence> correspondences,
            NonlinearFactorGraph newFactors) {
        for (Correspondence correspondence : correspondences) {
            projection(m_result, correspondence, newFactors);
        }
    }

    private void projection(
            Values m_result,
            Correspondence correspondence,
            NonlinearFactorGraph newFactors) {
        Translation3d[] landmarks = correspondence.getTag().corners();
        Fix[] measurements = correspondence.getMeasurements();
        // z axis is pointing down the bore, x to the right.
        Transform3d offset = correspondence.getOffset();

        for (int i = 0; i < 4; ++i) {
            Translation3d landmark = landmarks[i];
            Fix fix = measurements[i];
            long tus = fix.getTimestamp();

            // Find the bracketing timestamps, if they exist.
            Entry<Long, OdoGyroMeasurement<Rotation3d>> before = m_measurements.lowerEntry(tus);
            if (before == null)
                continue;
            Entry<Long, OdoGyroMeasurement<Rotation3d>> after = m_measurements.higherEntry(tus);
            if (after == null)
                continue;
            long t0us = before.getKey();
            Key x0 = Keys.poseKey(t0us);
            if (!m_result.exists(x0))
                continue;
            long t1us = after.getKey();
            Key x1 = Keys.poseKey(t1us);
            if (!m_result.exists(x1))
                continue;

            // Compute the interpolation parameter.
            double alpha = (double) (tus - t0us) / (t1us - t0us);
            newFactors.add(GenericProjectionFactor5.newGenericProjectionFactor5(
                    x0, x1, alpha,
                    Geometry.toPoint3(landmark),
                    Geometry.toPoint2(fix.pd()),
                    Geometry.toPose3(offset),
                    Gaussian.Covariance(new Matrix(fix.covd()), false),
                    false));
        }
    }
}
