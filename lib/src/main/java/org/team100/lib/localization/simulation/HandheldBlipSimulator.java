package org.team100.lib.localization.simulation;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.coherence.Cache;
import org.team100.lib.coherence.Takt;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.localization.network.Fix;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StructArrayPublisher;

/**
 * Simulate hand-holding tag 8 in front of SIM0, while moving it around a bit.
 * This is something we routinely do in the pit, to test the localizer.
 * 
 * The planar localizer cannot do it (!) because the camera view doesn't
 * correspond to any "possible" view from the floor, so it just kinda freaks
 * out.
 * 
 * The 3d localizer can do it, because it has more degrees of freedom: its 3d
 * solution puts the robot in mid-air, but then the solution is projeted onto
 * the floor.
 */
public class HandheldBlipSimulator {
    private static final double MEAN_DELAY = 0.085;
    private static final double STDEV_DELAY = 0.02;

    private final NetworkTableInstance m_inst;
    private final Random m_rand;
    private final CornersFromPose m_corners;
    private final StructArrayPublisher<Blip> m_pub;

    public HandheldBlipSimulator() {
        m_inst = NetworkTableInstance.create();
        m_inst.setServer("localhost");
        m_inst.startClient("HandheldBlipSimulator");
        m_rand = new Random();
        m_corners = new CornersFromPose(() -> m_rand.nextGaussian(0, 1e-3));
        String name = "vision/" + Camera.SIM0.getSerial() + "/blips";
        m_pub = m_inst.getStructArrayTopic(
                name, Blip.struct).publish(PubSubOption.KEEP_DUPLICATES);

        // update repeatedly
        Cache.ofSideEffect(this::run);
    }

    public void run() {
        if (!Experiments.INSTANCE.enabled(Experiment.SimulateHandheldTag)) {
            // Don't simulate real tags if we're using the hand-held simulator.
            return;
        }
        List<Blip> blips = new ArrayList<>();
        Blip blip = tagToBlip();
        if (blip != null)
            blips.add(blip);
        m_pub.set(blips.toArray(Blip[]::new));
        m_inst.flush();
    }

    private Blip tagToBlip() {
        double actualDelay = MEAN_DELAY + m_rand.nextGaussian() * STDEV_DELAY;
        double timestampS = Takt.get() - actualDelay;
        long timeUs = (long) (timestampS * 1000000.0);
        Pose3d robotPose = new Pose3d();
        Transform3d robotToCamera = Offset.get(Camera.SIM0).offset();
        Pose3d cameraPose3d = robotPose.plus(robotToCamera);
        // Close to the camera, moving around
        double x = 0 + 0.1 * Math.sin(3 * Takt.get());
        double y = 0 + 0.1 * Math.sin(2 * Takt.get());
        double z = 0.5 + 0.1 * Math.sin(Takt.get());
        double roll = 0.1 * Math.sin(Takt.get() / 2);
        double pitch = 0.1 * Math.sin(Takt.get() / 3);
        double yaw = 0.1 * Math.sin(Takt.get() / 5);
        // Facing the camera.
        Rotation3d rotation = new Rotation3d(roll, pitch, yaw).rotateBy(Offset.TAG);
        FieldTag100 tag = new FieldTag100(8,
                cameraPose3d
                        .plus(new Transform3d(x, y, z, rotation)));
        double[] corners = m_corners.corners(cameraPose3d, tag);
        if (corners == null) {
            // At least one corner is outside the camera FOV.
            return null;
        }
        float[] c = tofloat(corners);
        return new Blip(
                tag.getID(),
                new Fix(timeUs, c[0], c[1], 1e-6f, 0, 0, 1e-6f),
                new Fix(timeUs, c[2], c[3], 1e-6f, 0, 0, 1e-6f),
                new Fix(timeUs, c[4], c[5], 1e-6f, 0, 0, 1e-6f),
                new Fix(timeUs, c[6], c[7], 1e-6f, 0, 0, 1e-6f));
    }

    float[] tofloat(double[] d) {
        float[] f = new float[d.length];
        for (int i = 0; i < d.length; ++i) {
            f[i] = (float) d[i];
        }
        return f;
    }
}
