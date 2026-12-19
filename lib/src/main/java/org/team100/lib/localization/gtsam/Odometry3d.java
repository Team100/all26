package org.team100.lib.localization.gtsam;

import java.util.Map.Entry;
import java.util.function.Supplier;

import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.localization.OdoGyroMeasurement;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveDriveKinematics100;
import org.team100.lib.subsystems.swerve.module.state.SwerveModuleDeltas;
import org.team100.lib.subsystems.swerve.module.state.SwerveModulePositions;
import org.team100.lib.util.DiscreteTimeInterpolatableBuffer100;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Twist2d;

import gtsam.AHRSPose3Factor;
import gtsam.BetweenFactorPose3;
import gtsam.BetweenFactorVector3;
import gtsam.FixedLagSmoother.KeyTimestampMap;
import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.Pose2;
import gtsam.Pose3;
import gtsam.PreintegratedAhrsMeasurements;
import gtsam.PreintegratedRotationParams;
import gtsam.Values;
import gtsam.Vector;
import gtsam.Vector3;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;
import gtsam.noiseModel.Isotropic;

/** Same as Odometry.java but for 3d pose, and without noise for now. */
public class Odometry3d {
    private static final boolean DEBUG = false;
    public static boolean DISORIENT = false;
    private final SwerveDriveKinematics100 m_kinematics;

    // note use of 3d rotations
    private final Supplier<Rotation3d> m_gyro;
    private final Supplier<SwerveModulePositions> m_positions;

    public Odometry3d(
            SwerveDriveKinematics100 kinematics,
            Supplier<Rotation3d> gyro,
            Supplier<SwerveModulePositions> positions) {
        m_kinematics = kinematics;
        m_gyro = gyro;
        m_positions = positions;
    }

    shared_ptr<BetweenFactorPose3> getOdometryFactor(
            SwerveDriveKinematics100 m_kinematics,
            Key x0,
            Key x1,
            SwerveModulePositions m0,
            SwerveModulePositions m1) {
        SwerveModuleDeltas deltas = SwerveModuleDeltas.modulePositionDelta(m0, m1);
        Twist2d twist = m_kinematics.forward(deltas);
        Vector3 twistVector = new Vector3(twist.dx, twist.dy, twist.dtheta);
        Pose2 measurement = new Pose2().expmap(twistVector);
        // the twist is applied in the XY plane
        Pose3 m3 = new Pose3(measurement);
        return BetweenFactorPose3.newBetweenFactorPose3(
                x0, x1, m3, noise(twistVector));
    }

    static shared_ptr<Diagonal> noise(Vector3 twist) {
        double distance = twist.norm();
        // TODO: nonisotropic noise
        return Diagonal.Sigmas(new Vector(new double[] {
                noise(distance),
                noise(distance),
                noise(distance),
                noise(distance),
                noise(distance),
                noise(distance) }));
    }

    private static double noise(double distance) {
        if (DISORIENT)
            return 1;
        if (Experiments.INSTANCE.enabled(Experiment.IgnoreOdometry)) {
            return 1;
        }
        return 0.001 + 0.02 * distance;
    }

    void odoGyro(
            Values m_result,
            shared_ptr<PreintegratedRotationParams> m_params,
            double t1,
            DiscreteTimeInterpolatableBuffer100<OdoGyroMeasurement<Rotation3d>> m_measurements,
            NonlinearFactorGraph factors,
            Values newValues,
            KeyTimestampMap newTimestamps) {

        long t1us = (long) (t1 * 1e6);

        // Record the new measurement.
        Rotation3d yaw1 = m_gyro.get();
        SwerveModulePositions pos1 = m_positions.get();
        OdoGyroMeasurement<Rotation3d> m1 = new OdoGyroMeasurement<>(yaw1, pos1);
        m_measurements.put(t1us, m1);

        // Keys for the new time.
        Key x1 = Keys.poseKey(t1us);
        Key b1 = Keys.biasKey(t1us);

        // Record timestamps of the new measurement.
        newTimestamps.put(x1, t1);
        newTimestamps.put(b1, t1);

        // Add values for the new timestamp.
        Entry<Long, OdoGyroMeasurement<Rotation3d>> m = m_measurements.lowerEntry(t1us);
        if (m == null) {
            // There is no previous state.
            // This should only happen for the initial update.
            //
            // Use zeroes as the initial values.
            Pose3 pose1 = new Pose3();
            newValues.insert(x1, pose1);
            Priors.pose3Prior(factors, x1, pose1);
            Vector3 bias1 = new Vector3(0, 0, 0);
            newValues.insert(b1, bias1);
            Priors.biasPrior3d(factors, b1, bias1);
            return;
        }

        // We found a previous state, so use the latest estimates.
        //
        // Timestamp of previous value.
        long t0us = m.getKey();
        // Keys for the previous timestamp.
        Key x0 = Keys.poseKey(t0us);
        Key b0 = Keys.biasKey(t0us);

        if (DEBUG)
            System.out.printf("x0 %s x1 %s\n", x0.toString(), x1.toString());

        // Previous estimates
        Pose3 pose0 = m_result.atPose3(x0);
        Vector3 bias0 = m_result.atVector3(b0);

        // Use the previous estimates as the initial values
        newValues.insert(x1, pose0);
        newValues.insert(b1, bias0);

        // Also add prior factors with these same values, to limit variation.
        // if the model does the wrong thing these priors will also make it
        // "stick" longer.
        // Priors.poseSmoother(factors, x1, pose0);
        // Priors.biasSmoother(factors, b0, bias0);

        // Measurement at previous time.
        OdoGyroMeasurement<Rotation3d> m0 = m.getValue();

        // Factor linking the previous odometry-derived pose to the new pose.
        factors.add(getOdometryFactor(m_kinematics, x0, x1, m0.odo(), pos1));

        // rotation factor
        Rotation3d dr = yaw1.relativeTo(m0.gyro());
        Vector3 measuredOmega = Geometry.toVector3(dr.toVector());
        double dt = (t1us - t0us) / 1e6;
        if (DEBUG)
            System.out.printf("ODO DT (sec) = %f\n", dt);

        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(m_params);
        pim.integrateMeasurement(measuredOmega, dt);
        factors.add(AHRSPose3Factor.newAHRSPose3Factor(x0, x1, b0, pim));

        // factors.add(PlanarGyroFactor.FromRotation(x0, x1, b0, m_params, dr, dt));

        // TODO: move this somewhere else
        // this is "bias instability"
        shared_ptr<Isotropic> biasNoise = Isotropic.Sigma(3, 1e-5);
        // change in bias averages zero, with the stddev specified here.
        factors.add(BetweenFactorVector3.newBetweenFactorVector3(
                b0, b1, new Vector3(), biasNoise));

        // factors.add(PlanarGyroBiasFactor.makeSharedPlanarGyroBiasFactor(
        // b0, b1, m_params));
    }

}
