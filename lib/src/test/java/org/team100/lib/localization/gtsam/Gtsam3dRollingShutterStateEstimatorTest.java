package org.team100.lib.localization.gtsam;

import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.localization.ImmutableSwerveHistory;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TestLoggerFactory;
import org.team100.lib.logging.primitive.TestPrimitiveLogger;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamics;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamicsFactory;
import org.team100.lib.subsystems.swerve.module.state.SwerveModulePositions;
import org.team100.lib.testing.TestUtil;
import org.team100.lib.uncertainty.IsotropicNoiseSE2;
import org.team100.lib.uncertainty.NoisyStateSE2;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

public class Gtsam3dRollingShutterStateEstimatorTest {

    private static final boolean DEBUG = false;

    private static final LoggerFactory log = new TestLoggerFactory(new TestPrimitiveLogger());

    private static final SwerveKinodynamics kinodynamics = SwerveKinodynamicsFactory.forRealisticTest();

    @BeforeAll
    static void tunable() {
        // Stop the TunableRegistry complaining about a missing backend.
        TunableRegistry.registerBackend("", new MockTunableBackend());
    }

    private Rotation3d rot;
    private SwerveModulePositions positions;
    private List<Correspondence> vision;

    class Source implements CornerSource {

        @Override
        public List<Correspondence> read() {
            return vision;
        }

        @Override
        public void truncate() {
        }

    }

    @Test
    void test0() {
        rot = Rotation3d.ZERO;
        positions = SwerveModulePositions.ZERO;
        vision = List.of();
        Gtsam3dRollingShutterStateEstimator estimator = new Gtsam3dRollingShutterStateEstimator(
                log,
                0,
                new Transform3d(),
                () -> rot,
                () -> positions,
                new Source(),
                kinodynamics.getKinematics());
        // this update does nothing since the estimator already contains a value for 0.
        ImmutableSwerveHistory h = estimator.update(0.00);
        NoisyStateSE2 state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());
        if (DEBUG)
            estimator.dump();
    }

}
