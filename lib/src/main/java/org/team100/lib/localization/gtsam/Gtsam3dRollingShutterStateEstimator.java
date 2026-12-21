package org.team100.lib.localization.gtsam;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Map.Entry;
import java.util.Optional;
import java.util.TreeMap;
import java.util.function.Supplier;

import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.localization.ImmutableSwerveHistory;
import org.team100.lib.localization.OdoGyroMeasurement;
import org.team100.lib.localization.StateEstimator;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.DoubleArrayLogger;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.team100.lib.logging.LoggerFactory.LongLogger;
import org.team100.lib.logging.LoggerFactory.Pose3dLogger;
import org.team100.lib.state.StateSE2;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveDriveKinematics100;
import org.team100.lib.subsystems.swerve.module.state.SwerveModulePositions;
import org.team100.lib.uncertainty.IsotropicNoiseSE2;
import org.team100.lib.uncertainty.NoisyStateSE2;
import org.team100.lib.util.DiscreteTimeInterpolatableBuffer100;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

import gtsam.BatchFixedLagSmoother;
import gtsam.FixedLagSmoother;
import gtsam.FixedLagSmoother.Result;
import gtsam.IndeterminateSystemException;
import gtsam.Key;
import gtsam.KeyVector;
import gtsam.LevenbergMarquardtParams;
import gtsam.Marginals;
import gtsam.Matrix;
import gtsam.Matrix3;
import gtsam.NonlinearFactor;
import gtsam.NonlinearFactorGraph;
import gtsam.Pose3;
import gtsam.PreintegratedRotationParams;
import gtsam.Symbol;
import gtsam.Values;
import gtsam.Vector;
import gtsam.Vector3;
import gtsam.shared_ptr;

/**
 * Copy of the 3d state estimator with rolling shutter timing.
 * 
 * The only poses are from the odometry; vision only ever uses interpolating
 * factors.
 * 
 * Fixed landmarks, fixed offset, solving for robot position in SE(3), and then
 * projecting into SE(2).
 * 
 * The idea is to address issues the planar solver has when vision input is
 * infeasible, e.g. in hand-held cases. In that case, there aren't enough
 * degrees of freedom to solve anything at all. Using the full SE(3) space means
 * that there is always a solution for a single tag.
 */
public class Gtsam3dRollingShutterStateEstimator implements StateEstimator {
    private static final boolean DEBUG = false;
    private static final double LAG_SECONDS = 0.2;
    private static final long LAG_US = (long) (LAG_SECONDS * 1e6);

    // note use of 3d rotations
    private final Supplier<Rotation3d> m_gyro;
    private final Supplier<SwerveModulePositions> m_positions;
    private final CornerSource m_vision;
    private final SwerveDriveKinematics100 m_kinematics;
    private final Odometry3d m_odometry;

    private final DiscreteTimeInterpolatableBuffer100<OdoGyroMeasurement<Rotation3d>> m_measurements;

    private final Vision3dRollingShutter m_visionFactors;
    // private shared_ptr<PlanarGyroParams> m_params;
    private final shared_ptr<PreintegratedRotationParams> m_params;
    private final DoubleArrayLogger m_log_gyro_bias;
    private final LongLogger m_log_iterations;
    private final DoubleLogger m_log_et;
    private final Pose3dLogger m_log_pose3d;

    // these are not final because reset() makes new ones.
    private BatchFixedLagSmoother m_smoother;
    private NonlinearFactorGraph m_newFactors;
    private Values m_newValues;
    /** key is Key, "X(timestamp in us)", value is timestamp in seconds */
    private FixedLagSmoother.KeyTimestampMap m_newTimestamps;
    private Values m_result;

    public Gtsam3dRollingShutterStateEstimator(
            LoggerFactory parent,
            double initialTimestampSec,
            Transform3d gyroOffset,
            Supplier<Rotation3d> gyro,
            Supplier<SwerveModulePositions> positions,
            CornerSource vision,
            SwerveDriveKinematics100 kinematics) {
        LoggerFactory log = parent.type(this);
        m_log_gyro_bias = log.doubleArrayLogger(Level.TRACE, "gyro bias");
        m_log_pose3d = log.pose3dLogger(Level.TRACE, "pose3d");
        m_log_iterations = log.longLogger(Level.TRACE, "iterations");
        m_log_et = log.doubleLogger(Level.COMP, "elapsed time");
        m_gyro = gyro;
        m_positions = positions;
        m_vision = vision;
        m_kinematics = kinematics;

        m_odometry = new Odometry3d(
                m_kinematics, m_gyro, m_positions);

        OdoGyroMeasurement<Rotation3d> initialMeasurement = new OdoGyroMeasurement<>(
                m_gyro.get(), positions.get());
        m_measurements = new DiscreteTimeInterpolatableBuffer100<>(
                LAG_US, (long) (initialTimestampSec * 1e6), initialMeasurement);
        m_visionFactors = new Vision3dRollingShutter(m_measurements);

        // m_params = PlanarGyroParams.makeSharedPlanarGyroParams(
        // whiteNoise, biasNoise);

        // this is "white noise" or "ARW". Elsewhere we compute the actual noise
        // using the sample period, but gtsam does that for us, and wants the
        // "continuous time" measurement.
        Matrix3 kMeasuredOmegaCovariance = Matrix3.identity().times(5e-4);
        // note we want to use the sensor offset; in 2d we just need the sensor to be
        // horizontal but in 3d the other two axes matter.
        Pose3 gyroOffsetPose3 = Geometry.toPose3(gyroOffset);
        m_params = PreintegratedRotationParams.newPreintegratedRotationParams(
                kMeasuredOmegaCovariance, Optional.empty(), Optional.of(gyroOffsetPose3));

        reset(0, new NoisyStateSE2(
                new StateSE2(Pose2d.ZERO, VelocitySE2.ZERO),
                IsotropicNoiseSE2.high()));
    }

    @Override
    public ImmutableSwerveHistory update(double timestamp) {
        // here x1 is the key for the 3d pose.
        Key x1 = Keys.poseKey(timestamp);
        if (m_result.exists(x1)) {
            // skip duplicate
            if (DEBUG)
                System.out.printf("duplicate key: %s\n", x1);
            return immutableCopy();
        }
        long t0 = System.nanoTime();

        m_odometry.odoGyro(
                m_result, m_params, timestamp, m_measurements,
                m_newFactors, m_newValues, m_newTimestamps);

        m_visionFactors.vision(
                m_result, m_vision.read(), m_newFactors);

        GtsamUtil.dedupe(m_newValues, m_result);

        try {
            if (DEBUG) {
                System.out.println("update");
                m_newFactors.print("new factors");
            }

            Result result = m_smoother.update(m_newFactors, m_newValues, m_newTimestamps);

            m_log_iterations.log(result::getIterations);

        } catch (IndeterminateSystemException e) {
            System.out.printf("#### IndeterminateSystemException %s", e);
            // it can get stuck here so try just resetting
            reset(timestamp, new NoisyStateSE2(lastState(), IsotropicNoiseSE2.high()));
        }

        m_result = m_smoother.calculateEstimate();

        if (DEBUG) {
            System.out.println("### show factor errors");
            NonlinearFactorGraph factors = m_smoother.getFactors();
            // factors.printErrors(m_result, "errors");
            for (int i = 0; i < factors.size(); ++i) {
                shared_ptr<NonlinearFactor> factor = factors.at(i);
                NonlinearFactor f = factor.get();
                if (f == null)
                    continue;
                double err = f.error(m_result);
                System.out.printf("\n### factor %d err %f\n", i, err);
                f.print();
            }
        }

        m_newFactors.resize(0);
        m_newValues.clear();
        m_newTimestamps.clear();
        long t1 = System.nanoTime();
        m_log_et.log(() -> (double) (t1 - t0) / 1e9);
        return immutableCopy();
    }

    /** reset to the most-recent pose, with high uncertainty. */
    public void reset(double timestamp) {
        NoisyStateSE2 state = new NoisyStateSE2(lastState(), IsotropicNoiseSE2.high());
        reset(timestamp, state);
    }

    private StateSE2 lastState() {
        return new StateSE2(Geometry.toPose3d(GtsamUtil.lastPose3(m_result)).toPose2d());
    }

    public ImmutableSwerveHistory immutableCopy() {
        try {

            NonlinearFactorGraph factors = m_smoother.getFactors();
            // throws IndeterminateSystemException
            Marginals marginals = Marginals.QR(factors, m_result);

            TreeMap<Double, NoisyStateSE2> states = new TreeMap<>();
            TreeMap<Double, Vector3> biases = new TreeMap<>();
            // all keys of all types known by the model
            KeyVector keys = m_result.keys();
            // extract the poses from the model
            for (int i = 0; i < keys.size(); ++i) {
                Key key = keys.at(i);
                Symbol symbol = new Symbol(key);
                double timestamp = Keys.sec(symbol);
                switch (symbol.chr()) {
                    case 'x' -> {
                        if (m_result.exists(key)) {
                            Pose3 x = m_result.atPose3(key);
                            Pose2d meanPose2d = Geometry.toPose3d(x).toPose2d();
                            // zero velocity here, fixed below.
                            StateSE2 state = new StateSE2(meanPose2d);
                            // throws NoSuchElementException but it should never happen.
                            Matrix cov = marginals.marginalCovariance(key);
                            // this is 6d, (rrr,ttt)
                            Vector stdev = cov.diagonal_cwiseSqrt();
                            // i think yaw is cov(2) (x,y,z) but i'm not sure.
                            // x and y are cov(3) and cov(4)
                            IsotropicNoiseSE2 noise = IsotropicNoiseSE2.fromStdDev(
                                    (stdev.at(3) + stdev.at(4)) / 2.0, stdev.at(2));
                            // IsotropicNoiseSE2 noise = IsotropicNoiseSE2.fromStdDev(0.1, 0.1);
                            NoisyStateSE2 estimate = new NoisyStateSE2(state, noise);
                            states.put(timestamp, estimate);
                        }
                    }
                    case 'b' -> {
                        if (m_result.exists(key)) {
                            Vector3 b = m_result.atVector3(key);
                            biases.put(timestamp, b);
                        }
                    }
                    default -> {
                        continue;
                    }
                }
            }
            // Log the most-recent bias.
            Entry<Double, Vector3> lastBias = biases.lastEntry();
            if (lastBias != null) {
                m_log_gyro_bias.log(() -> Geometry.toArray(lastBias.getValue()));
            }
            // Infer the velocities by walking through the timestamps
            // TODO: maybe the consumer can do this if they care?
            List<Map.Entry<Double, NoisyStateSE2>> resultList = new ArrayList<>();
            Map.Entry<Double, NoisyStateSE2> prev = null;
            for (Map.Entry<Double, NoisyStateSE2> e : states.entrySet()) {
                if (prev == null) {
                    prev = e;
                    resultList.add(e);
                    continue;
                }
                double t1 = e.getKey();
                NoisyStateSE2 s1 = e.getValue();
                double dt = t1 - prev.getKey();
                // if (DEBUG)
                // System.out.printf("%f\n", dt);
                Pose2d p0 = prev.getValue().pose();
                Pose2d p1 = s1.pose();
                VelocitySE2 v1 = VelocitySE2.velocity(p0, p1, dt);
                NoisyStateSE2 s1v = new NoisyStateSE2(
                        new StateSE2(p1, v1), s1.noise());
                resultList.add(Map.entry(t1, s1v));
                prev = e;
            }

            // log the latest 3d pose
            m_log_pose3d.log(() -> Geometry.toPose3d(GtsamUtil.lastPose3(m_result)));

            if (!resultList.isEmpty()) {
                // return the results if there are any
                return ImmutableSwerveHistory.fromStates(resultList, LAG_SECONDS);
            }
        } catch (IndeterminateSystemException e) {
            System.out.printf("*** WARNING: IndeterminateSystemException %s", e);
        }

        // This should never happen.
        System.out.println("*** WARNING: using empty history ***");
        NoisyStateSE2 state = new NoisyStateSE2(new StateSE2(), IsotropicNoiseSE2.high());
        return ImmutableSwerveHistory.fromStates(
                List.of(Map.entry(0.0, state)),
                LAG_SECONDS);
    }

    @Override
    public NoisyStateSE2 getState(double timestampS) {
        return immutableCopy().get(timestampS);
    }

    @Override
    public void reset(double timestamp, NoisyStateSE2 state) {
        if (DEBUG)
            System.out.printf("#### GtsamStateEstimator.reset() %f\n", timestamp);
        // Truncate the input queue.
        m_vision.truncate();
        m_measurements.reset(
                (long) (timestamp * 1e6),
                new OdoGyroMeasurement<>(
                        m_gyro.get(),
                        m_positions.get()));

        // forget everything
        // the lag in seconds is compared to the max of the timestamp key map.
        m_smoother = new BatchFixedLagSmoother(
                LAG_SECONDS, new LevenbergMarquardtParams());
        m_result = new Values();
        m_newFactors = new NonlinearFactorGraph();
        m_newValues = new Values();
        m_newTimestamps = new FixedLagSmoother.KeyTimestampMap();

        Key x0 = Keys.poseKey(timestamp);
        Key b0 = Keys.biasKey(timestamp);

        Pose2d pose2dPrior = state.pose();
        Pose3 posePrior = new Pose3(Geometry.toPose2(pose2dPrior));

        //
        Priors.pose3Prior(m_newFactors, x0, posePrior);
        m_newValues.insert(x0, posePrior);
        m_newTimestamps.put(x0, timestamp);

        //
        Priors.biasPrior3d(m_newFactors, b0, new Vector3(0, 0, 0));
        m_newValues.insert(b0, new Vector3(0, 0, 0));
        m_newTimestamps.put(b0, timestamp);

        try {
            m_smoother.update(m_newFactors, m_newValues, m_newTimestamps);
        } catch (IndeterminateSystemException e) {
            System.out.println("reset(): smoother.update() Indeterminate System Exception: This should never happen.");
        }

        m_result = m_smoother.calculateEstimate();
        m_newFactors.resize(0);
        m_newValues.clear();
        m_newTimestamps.clear();
    }

    @Override
    public Map<Double, NoisyStateSE2> all() {
        return immutableCopy().all();
    }

    @Override
    public void close() {
    }

    void dump() {
        m_result.print("dump");
        m_measurements.dump();
    }

}
