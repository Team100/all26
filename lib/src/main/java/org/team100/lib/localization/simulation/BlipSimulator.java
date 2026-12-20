package org.team100.lib.localization.simulation;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.coherence.Cache;
import org.team100.lib.coherence.Takt;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.localization.network.Fix;
import org.team100.lib.state.StateSE2;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StructArrayPublisher;

/**
 * Publishes Blips on Network Tables, just like real cameras.
 * 
 * This uses a separate client NT instance, so there will be weird delays due to
 * NT rate-limiting -- these are realistic and so should be handled correctly.
 * 
 * Self-updates through cache.
 * 
 * TODO: add "error" here, but not using gaussian noise.
 */
public class BlipSimulator {
    private static final boolean DEBUG = false;
    // these are the extents of the normalized image coordinates
    // i.e. in WPILib coordinates this would be Y/X and Z/X.
    // our real cameras can see horizontally to about
    // 0.8 on each side. we didn't measure the vertical
    // extent, but it's probably something like 0.6.
    //
    // see
    // https://docs.google.com/spreadsheets/d/1x2_58wyVb5e9HJW8WgakgYcOXgPaJe0yTIHew206M-M
    private static final double HFOV = 0.8;
    private static final double VFOV = 0.6;
    // past about 80 degrees, you can't see the tag.
    private static final double OBLIQUE_LIMIT_RAD = 1.4;
    // past about six meters, the tag appears too small to see.
    private static final double MAX_RANGE_M = 6;
    // camera frame is from 85 ms ago, more or less
    private static final double MEAN_DELAY = 0.085;
    private static final double STDEV_DELAY = 0.02;

    private final Supplier<Iterable<FieldTag100>> m_tags;
    /** Estimate for the given timestamp in seconds */
    private final DoubleFunction<StateSE2> m_history;

    private final Map<Camera, StructArrayPublisher<Blip>> m_publishers;
    /** client instance, not the default */
    private final NetworkTableInstance m_inst;
    private final Random m_rand;
    private final CornersFromPose m_corners;

    /**
     * @param cameras all the cameras that exist
     * @param tags    source of iterables of tags that exist. The expectation is
     *                that some of the list may change between updates, e.g. for
     *                moveable targets.
     * @param history pose history by timestamp (sec)
     */
    public BlipSimulator(
            Iterable<Camera> cameras,
            Supplier<Iterable<FieldTag100>> tags,
            DoubleFunction<StateSE2> history) {
        m_tags = tags;
        m_history = history;
        m_publishers = new HashMap<>();
        // Use a separate instance so that the timestamps are written realistically.
        m_inst = NetworkTableInstance.create();
        // This is a client just like the camera is a client.
        m_inst.setServer("localhost");
        m_inst.startClient("BlipSimulator");
        m_rand = new Random();
        // std dev of pixel noise is around 1/f
        m_corners = new CornersFromPose(() -> m_rand.nextGaussian(0, 1e-3));
        for (Camera camera : cameras) {
            // see tag_detector.py
            // name is "vision/{IDENTITY}/blips"
            String name = "vision/" + camera.getSerial() + "/blips";
            m_publishers.put(
                    camera,
                    m_inst.getStructArrayTopic(
                            name, Blip.struct).publish(PubSubOption.KEEP_DUPLICATES));
        }
        // update repeatedly
        Cache.ofSideEffect(this::run);
    }

    public static BlipSimulator get(
            Supplier<Iterable<FieldTag100>> layout, DoubleFunction<StateSE2> history) {
        return new BlipSimulator(
                List.of(Camera.SIM0, Camera.SIM1, Camera.SIM2, Camera.SIM3),
                layout,
                history);
    }

    public void run() {
        if (RobotBase.isReal() && !Experiments.INSTANCE.enabled(Experiment.SimulateCameras)) {
            // Real robot, but without simulated cameras.
            return;
        }
        if (Experiments.INSTANCE.enabled(Experiment.SimulateHandheldTag)) {
            // Don't simulate real tags if we're using the hand-held simulator.
            return;
        }

        // Loop through all cameras.
        for (Map.Entry<Camera, StructArrayPublisher<Blip>> entry : m_publishers.entrySet()) {
            Camera camera = entry.getKey();
            StructArrayPublisher<Blip> publisher = entry.getValue();

            // Each camera gets a slightly different timestamp.
            double timestampS = getTimestampS();

            // Global camera pose for that timestamp.
            Pose3d cameraPose = cameraPose(camera, timestampS);

            // The set of all tags that exist, and maybe can be seen.
            Iterable<FieldTag100> tags = m_tags.get();

            // A blip for each visible tag.
            List<Blip> blips = getBlips(timestampS, camera, cameraPose, tags);

            // Publish everything this camera sees.
            publisher.set(blips.toArray(Blip[]::new));

        }
        // Publish immediately
        m_inst.flush();
    }

    private Pose3d cameraPose(Camera camera, double timestampS) {
        // The robot pose from a little while ago.
        Pose2d pose = m_history.apply(timestampS).pose();
        Pose3d worldToRobot = new Pose3d(pose);

        // z-bore camera pose relative to robot
        Transform3d robotToCamera = Offset.get(camera).offset();

        // Apply camera offset to robot pose to get global camera pose.
        return worldToRobot.plus(robotToCamera);
    }

    /**
     * A timestamp from a little while ago, with noise. The delay and noise are
     * about the same as what a real camera does.
     */
    private double getTimestampS() {
        double actualDelay = MEAN_DELAY + m_rand.nextGaussian() * STDEV_DELAY;
        return Takt.get() - actualDelay;
    }

    /** For each tag, maybe make a blip */
    private List<Blip> getBlips(
            double timestampS,
            Camera camera,
            Pose3d worldToCamera,
            Iterable<FieldTag100> tags) {
        // Use exactly the history lookup timestamp in the blip payload.
        long timeUs = (long) (timestampS * 1000000.0);
        List<Blip> blips = new ArrayList<>();
        // Loop through all tags.
        for (FieldTag100 tag : tags) {
            // Blip exists if the tag is visible.
            Blip blip = tagToBlip(timeUs, camera, worldToCamera, tag);
            if (blip == null)
                continue;
            blips.add(blip);
        }
        return blips;
    }

    /** Return a blip for this tag, if it is visible. */
    private Blip tagToBlip(
            long timeUs,
            Camera camera,
            Pose3d cameraPose3d,
            FieldTag100 tag) {
        // transform from z-bore-in-world to x-out-of-page-in-world.
        Transform3d cameraToTag = tagInCamera(cameraPose3d, tag);
        if (!visible(cameraToTag)) {
            // Failed the tag-pose checks.
            return null;
        }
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

    /**
     * Return the transform from the z-bore world-relative camera pose to the
     * x-out-of-the-page world-relative tag pose.
     * 
     * So, e.g. the translation of a tag on bore will have only a z component,
     * and a tag in the "usual" orientation in front of the camera will have a
     * rotation equal to Offset.TAG, which is three rotations, to transform the
     * camera x (towards the right in the camera frame) to the tag x (towards the
     * camera in the camera frame).
     *
     * @param camera derived from ground-truth pose estimator, this is the
     *               true pose of the camera, with +z bore.
     * @param tag
     */
    static Transform3d tagInCamera(Pose3d cameraPose3d, FieldTag100 tag) {
        // +x out of the page, relative to world
        Pose3d tagPose = tag.getPose();
        // z-bore camera to +x-out-of-page tag.
        return new Transform3d(cameraPose3d, tagPose);
    }

    /**
     * If the target is behind the camera, it is never visible.
     */
    static boolean inFront(Transform3d tagInCamera) {
        Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
        double z = tagTranslationInCamera.getZ();
        if (z < 0) {
            if (DEBUG) {
                System.out.printf("   behind (%6.2f) ", z);
            }
            return false;
        }
        if (DEBUG) {
            System.out.printf(" in front (%6.2f) ", z);
        }
        return true;
    }

    /**
     * The tag needs to be facing the camera, at least a little.
     * 
     * We compute the angle between the tag normal vector and the translation
     * vector to find the apparent angle.
     */
    static boolean facing(Transform3d tagInCamera) {
        Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
        Rotation3d tagRotationInCamera = tagInCamera.getRotation();
        Translation3d normal = new Translation3d(-1, 0, 0);
        // this points "into the page" of the tag
        Translation3d rotatedNormal = normal.rotateBy(tagRotationInCamera);
        Vector<N3> rotatedNormalVector = rotatedNormal.toVector();
        Vector<N3> tagTranslationVector = tagTranslationInCamera.toVector();
        Rotation3d apparentAngle = new Rotation3d(tagTranslationVector, rotatedNormalVector);
        double angle = apparentAngle.getAngle();

        if (Math.abs(angle) > OBLIQUE_LIMIT_RAD) {
            if (DEBUG) {
                System.out.printf(" facing away (%6.2f)", angle);
            }
            return false;
        }
        if (DEBUG) {
            System.out.printf("    angle ok (%6.2f)", angle);
        }
        return true;
    }

    /**
     * The "field of view" is expressed as an angle, but we don't really use an
     * angle, we use the pinhole projection.
     * opencv notation for these normalized coordinates is
     * x'' and y'' so these are x-prime-prime.
     * x is the horizontal dimension, pointing right
     * y is the vertical dimension, pointing down
     * the origin is on the camera bore.
     */
    static boolean inFOV(Transform3d tagInCamera) {
        Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
        double xpp = -1.0 * tagTranslationInCamera.getX() / tagTranslationInCamera.getZ();
        double ypp = -1.0 * tagTranslationInCamera.getY() / tagTranslationInCamera.getZ();
        if (Math.abs(xpp) < HFOV && Math.abs(ypp) < VFOV) {
            if (DEBUG) {
                System.out.printf("  FOV IN xpp %6.2f ypp %6.2f ", xpp, ypp);
            }
            return true;
        }
        if (DEBUG) {
            System.out.printf(" FOV OUT xpp %6.2f ypp %6.2f ", xpp, ypp);
        }
        return false;

    }

    static boolean closeEnough(Transform3d tagInCamera) {
        Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
        double norm = tagTranslationInCamera.getNorm();
        return (norm <= MAX_RANGE_M);
    }

    static boolean visible(Transform3d tagInCamera) {
        if (!closeEnough(tagInCamera)) {
            return false;
        }
        if (!inFront(tagInCamera)) {
            return false;
        }
        if (!facing(tagInCamera)) {
            return false;
        }
        if (!inFOV(tagInCamera)) {
            return false;
        }
        return true;
    }

}
