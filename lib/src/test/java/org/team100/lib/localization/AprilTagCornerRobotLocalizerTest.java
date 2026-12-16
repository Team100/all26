package org.team100.lib.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Camera;
import org.team100.lib.localization.fused.BlipTranslator;
import org.team100.lib.localization.fused.VisionMeasurement;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TestLoggerFactory;
import org.team100.lib.logging.primitive.TestPrimitiveLogger;
import org.team100.lib.uncertainty.NoisyPose2d;
import org.wpilib.math.geometry.Pose2d;

public class AprilTagCornerRobotLocalizerTest {
    private static final double DELTA = 0.01;
    private static final LoggerFactory logger = new TestLoggerFactory(new TestPrimitiveLogger());

    @Test
    void test0() throws IOException {
        FieldTagMap layout = new FieldTagMap("2025-reefscape.json");
        BlipTranslator translator = new BlipTranslator(logger, layout);
        List<VisionMeasurement> measurement = translator.convert(
                Camera.SIM0, new Blip[] { TestBlips.BLIP_4_AHEAD });
        assertEquals(1, measurement.size());
        VisionMeasurement visionMeasurement = measurement.get(0);
        assertEquals(0.0, visionMeasurement.timestamp(), 0.001);
        NoisyPose2d noisyMeasurement = visionMeasurement.noisyMeasurement();
        Pose2d pose = noisyMeasurement.pose();
        assertEquals(10.142, pose.getX(), DELTA);
        assertEquals(6.138, pose.getY(), DELTA);
    }
}
