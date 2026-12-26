package org.team100.lib.sensor.gyro;

import org.team100.lib.coherence.Cache;
import org.team100.lib.coherence.DoubleCache;
import org.team100.lib.coherence.ObjectCache;
import org.team100.lib.coherence.Takt;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LogPoller;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.BooleanLogger;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.team100.lib.logging.LoggerFactory.IntLogger;
import org.team100.lib.logging.LoggerFactory.Rotation2dLogger;
import org.team100.lib.util.CanId;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.Units;

import com.reduxrobotics.sensors.canandgyro.Canandgyro;
import com.reduxrobotics.sensors.canandgyro.CanandgyroFaults;
import com.reduxrobotics.sensors.canandgyro.CanandgyroSettings;
import com.reduxrobotics.sensors.canandgyro.QuaternionFrame;

/**
 * The Redux gyro folk say that the measurements provided are within 1ms of the
 * CAN packet being sent, and the CAN latency is quite low, but the CAN packet
 * might be received sometime before the RoboRIO interrupt fires; the logic
 * here corrects for that difference.
 * 
 * NOTE: the Redux config app is hosted by the rio/systemcore here
 * 
 * http://robot.local:7244/
 * 
 * Read about how to use it here:
 * 
 * https://docs.reduxrobotics.com/configurator
 */
public class ReduxGyro implements Gyro {
    /**
     * Gyro data rate in Hz.
     * 
     * For the purpose of estimating sample noise, we assume the averaging period is
     * the same.
     */
    private static final double SAMPLE_RATE = 100;
    /**
     * Standard deviation of rate measurements in rad/s.
     */
    private static final double NOISE = 4e-4 * Math.sqrt(SAMPLE_RATE);
    /**
     * Standard deviation of bias in rad/s.
     */
    private static final double BIAS_NOISE = 1e-5;

    private final Canandgyro m_gyro;

    private final ObjectCache<Rotation2d> m_yaw;
    private final DoubleCache m_yawRate;
    private final ObjectCache<Rotation2d> m_pitch;
    private final ObjectCache<Rotation2d> m_roll;

    // LOGGERS
    private final DoubleLogger m_log_age;
    private final Rotation2dLogger m_log_yaw;
    private final DoubleLogger m_log_yaw_rate;
    private final Rotation2dLogger m_log_pitch;
    private final Rotation2dLogger m_log_roll;

    private final DoubleLogger m_log_accel_x;
    private final DoubleLogger m_log_accel_y;
    private final DoubleLogger m_log_accel_z;

    private final BooleanLogger m_log_calibrating;
    private final IntLogger m_log_fault;

    public ReduxGyro(LoggerFactory parent, CanId canID) {
        LoggerFactory log = parent.type(this);
        m_gyro = new Canandgyro(canID.id);
        m_gyro.clearStickyFaults();

        // Both position and velocity should be reasonably fresh.
        CanandgyroSettings settings = new CanandgyroSettings();
        settings.setAngularPositionFramePeriod(1 / SAMPLE_RATE);
        settings.setAngularVelocityFramePeriod(1 / SAMPLE_RATE);

        if (!m_gyro.setSettings(settings, 0.1)) {
            System.out.println("WARNING: !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
            System.out.println("WARNING: !!                                          !!");
            System.out.println("WARNING: !!           GYRO SETTING FAILED!           !!");
            System.out.println("WARNING: !!                                          !!");
            System.out.println("WARNING: !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
        }
        m_gyro.clearStickyFaults();
        m_gyro.setYaw(0);
        m_yaw = Cache.of(this::yaw);
        m_yawRate = Cache.ofDouble(this::yawRate);
        m_pitch = Cache.of(this::pitch);
        m_roll = Cache.of(this::roll);

        m_log_age = log.doubleLogger(Level.TRACE, "Position frame age (s)");
        m_log_yaw = log.rotation2dLogger(Level.TRACE, "Yaw NWU (rad)");
        m_log_yaw_rate = log.doubleLogger(Level.TRACE, "Yaw Rate NWU (rad_s)");
        m_log_pitch = log.rotation2dLogger(Level.TRACE, "Pitch NWU (rad)");
        m_log_roll = log.rotation2dLogger(Level.TRACE, "Roll NWU (rad)");

        m_log_accel_x = log.doubleLogger(Level.TRACE, "Accel X (g)");
        m_log_accel_y = log.doubleLogger(Level.TRACE, "Accel Y (g)");
        m_log_accel_z = log.doubleLogger(Level.TRACE, "Accel Z (g)");

        m_log_calibrating = log.booleanLogger(Level.TRACE, "Calibrating");
        m_log_fault = log.intLogger(Level.TRACE, "Fault");

        LogPoller.register(this::log);
    }

    private void log() {
        m_log_yaw.log(() -> getYawNWU());
        m_log_yaw_rate.log(() -> getYawRateNWU());
        m_log_pitch.log(() -> getPitchNWU());
        m_log_roll.log(() -> getRollNWU());
        m_log_accel_x.log(m_gyro::getAccelerationX);
        m_log_accel_y.log(m_gyro::getAccelerationY);
        m_log_accel_z.log(m_gyro::getAccelerationZ);
        m_log_calibrating.log(m_gyro::isCalibrating);
        CanandgyroFaults faults = m_gyro.getActiveFaults();
        if (faults.faultsValid()) {
            m_log_fault.log(faults::faultBitField);
        } else {
            m_log_fault.log(() -> 0);
        }
    }

    @Override
    public double white_noise() {
        return NOISE;
    }

    @Override
    public double bias_noise() {
        return BIAS_NOISE;
    }

    /** This is latency-compensated to the sample Takt time. */
    @Override
    public Rotation2d getYawNWU() {
        return m_yaw.get();
    }

    private Rotation2d yaw() {
        final QuaternionFrame q = m_gyro.getAngularPositionFrame();
        final double t = q.getTimestamp();
        final double yaw = q.getYaw();
        final double rate = m_gyro.getAngularVelocityYaw();
        double now = Takt.get();
        double dt = now - t;
        m_log_age.log(() -> now - t);
        // It's ok if takt is slightly behind the gyro, in case a CAN packet came in
        // before we got here.
        if (dt < -0.04) {
            dt = 0;
        }
        // This seems to happen when the whole robot is running behind.
        // It's not that harmful, it just means we don't extrapolate.
        if (dt > 0.04) {
            dt = 0;
        }
        final double correctedYaw = yaw + rate * dt;
        return Rotation2d.fromRotations(correctedYaw);
    }

    @Override
    public double getYawRateNWU() {
        return m_yawRate.getAsDouble();
    }

    private double yawRate() {
        return Units.rotationsToRadians(m_gyro.getAngularVelocityYaw());
    }

    /** Not latency-compensated. */
    @Override
    public Rotation2d getPitchNWU() {
        return m_pitch.get();
    }

    private Rotation2d pitch() {
        return Rotation2d.fromRotations(m_gyro.getPitch());
    }

    /** Not latency-compensated. */
    @Override
    public Rotation2d getRollNWU() {
        return m_roll.get();
    }

    private Rotation2d roll() {
        return Rotation2d.fromRotations(m_gyro.getRoll());
    }

    @Override
    public Rotation3d getRotation3d() {
        return m_gyro.getRotation3d();
    }
}