package org.team100.lib.localization.fused;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Camera;
import org.team100.lib.localization.TestBlips;
import org.team100.lib.localization.map.AprilTagFieldLayoutWithCorrectOrientation;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TestLoggerFactory;
import org.team100.lib.logging.primitive.TestPrimitiveLogger;
import org.team100.lib.testing.Timeless;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructArrayTopic;
import org.wpilib.simulation.DriverStationSim;

class BlipReaderTest implements Timeless {
    private static final double DELTA = 0.01;
    private static final LoggerFactory logger = new TestLoggerFactory(new TestPrimitiveLogger());

    @Test
    void testEndToEnd() throws IOException, InterruptedException {
        AprilTagFieldLayoutWithCorrectOrientation layout = new AprilTagFieldLayoutWithCorrectOrientation(
                "2025-reefscape.json");

        BlipReader reader = new BlipReader(
                logger, layout, MatchState::getAlliance);

        // client instance
        NetworkTableInstance inst = NetworkTableInstance.create();
        inst.setServer("localhost");
        inst.startClient("tag_finder24");

        // wait for the NT thread
        Thread.sleep(100);
        assertTrue(inst.isConnected());

        StructArrayTopic<Blip> topic = inst.getStructArrayTopic(
                "vision/origin/blips", Blip.struct);
        StructArrayPublisher<Blip> pub = topic.publish(PubSubOption.KEEP_DUPLICATES);
        // blip id=1
        pub.set(new Blip[] { TestBlips.BLIP_1_AHEAD });

        // wait for NT rate-limiting
        Thread.sleep(200);
        inst.flush();

        // localizer needs alliance
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
        List<VisionMeasurement> measurements = reader.read();
        assertTrue(measurements.isEmpty());

        // blip id=1
        // which is at (16.697, 0.655, 1.486), (0, 0, -0.94) in our coordinates
        // with zero camera offset the tag z is the tag elevation
        pub.set(new Blip[] { TestBlips.BLIP_1_AHEAD });

        // wait for NT rate-limiting
        Thread.sleep(200);
        inst.flush();

        measurements = reader.read();
        assertEquals(1, measurements.size());

        Pose2d pose = measurements.get(0).noisyMeasurement().pose();

        assertEquals(16.105, pose.getX(), DELTA);
        assertEquals(1.470, pose.getY(), DELTA);
        assertEquals(-0.94, pose.getRotation().getRadians(), DELTA);
    }

    @Test
    void testEstimateRobotPose() throws IOException {
        AprilTagFieldLayoutWithCorrectOrientation layout = new AprilTagFieldLayoutWithCorrectOrientation(
                "2025-reefscape.json");

        BlipTranslator m_translator = new BlipTranslator(
                logger, layout, () -> Optional.of(Alliance.RED));

        Pose3d tagPose = layout.getTagPose(Alliance.RED, 7).get();
        assertEquals(3.658, tagPose.getX(), DELTA);
        assertEquals(4.026, tagPose.getY(), DELTA);
        assertEquals(0.308, tagPose.getZ(), DELTA);
        assertEquals(0, tagPose.getRotation().getX(), DELTA);
        assertEquals(0, tagPose.getRotation().getY(), DELTA);
        assertEquals(0, tagPose.getRotation().getZ(), DELTA);

        Blip[] blips = new Blip[] { TestBlips.BLIP_7_AHEAD };

        Camera camera = Camera.UNKNOWN;
        List<VisionMeasurement> measurement = new ArrayList<>();

        measurement.addAll(m_translator.convert(camera, blips));
        assertEquals(1, measurement.size());
        VisionMeasurement m = measurement.get(0);

        Pose2d result = m.noisyMeasurement().pose();
        assertEquals(2.651, result.getX(), DELTA); // target is one meter in front
        assertEquals(4.026, result.getY(), DELTA); // same y as target
        assertEquals(0, result.getRotation().getRadians(), DELTA); // facing along x
    }

    @Test
    void testRotationInterpolation() {
        // just to be sure of what it's doing
        Rotation2d a = Rotation2d.fromDegrees(10);
        Rotation2d b = Rotation2d.fromDegrees(340);
        Rotation2d c = a.interpolate(b, 0.5);
        assertEquals(-5, c.getDegrees(), DELTA);
    }

    @Test
    void testCase1() throws IOException {
        AprilTagFieldLayoutWithCorrectOrientation layout = new AprilTagFieldLayoutWithCorrectOrientation(
                "2025-reefscape.json");

        BlipTranslator m_translator = new BlipTranslator(logger, layout,
                () -> Optional.of(Alliance.RED));

        Blip tag4 = TestBlips.BLIP_3_AHEAD;
        Blip tag3 = TestBlips.BLIP_4_AHEAD;

        final Blip[] tags = new Blip[] { tag3, tag4 };

        Camera camera = Camera.GAME_PIECE;
        List<VisionMeasurement> measurement = new ArrayList<>();
        measurement.addAll(m_translator.convert(camera, tags));
        measurement.addAll(m_translator.convert(camera, tags));
        // every input is ignored
        assertEquals(4, measurement.size());
    }

    @Test
    void testCase3() throws IOException {
        AprilTagFieldLayoutWithCorrectOrientation layout = new AprilTagFieldLayoutWithCorrectOrientation(
                "2025-reefscape.json");
        Pose3d tag4pose = layout.getTagPose(Alliance.RED, 4).get();
        assertEquals(8.272, tag4pose.getX(), DELTA);
        assertEquals(1.914, tag4pose.getY(), DELTA);
        assertEquals(1.868, tag4pose.getZ(), DELTA);

        BlipTranslator m_translator = new BlipTranslator(
                logger, layout, () -> Optional.of(Alliance.RED));

        Blip[] tags = new Blip[] { TestBlips.BLIP_4_AHEAD };

        Camera camera = Camera.UNKNOWN;
        List<VisionMeasurement> measurement = new ArrayList<>();
        measurement.addAll(m_translator.convert(camera, tags));
        assertEquals(1, measurement.size());
        VisionMeasurement m = measurement.get(0);
        assertEquals(7.400, m.noisyMeasurement().pose().getX(), DELTA);
        assertEquals(1.914, m.noisyMeasurement().pose().getY(), DELTA);
        assertEquals(0, m.noisyMeasurement().pose().getRotation().getRadians(), DELTA);
    }

}