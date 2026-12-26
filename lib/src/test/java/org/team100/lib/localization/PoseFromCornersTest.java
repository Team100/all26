package org.team100.lib.localization;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Offset;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.Transform3d;

public class PoseFromCornersTest {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        PoseFromCorners estimator = new PoseFromCorners();
        // tag squarely in front of the camera
        double[] corners = {
                -0.08255, 0.08255,
                0.08255, 0.08255,
                0.08255, -0.08255,
                -0.08255, -0.08255 };
        Transform3d cameraToTag = estimator.pose(1, corners);
        if (DEBUG)
            System.out.println(cameraToTag.getRotation().toMatrix());
        // pose is in the center, on the bore, and rotated.
        TestUtil.verify(new Transform3d(0, 0, 1, Offset.TAG), cameraToTag);
    }

    @Test
    void test1() {
        PoseFromCorners estimator = new PoseFromCorners();
        Blip blip = TestBlips.BLIP_1_AHEAD;
        Transform3d cameraToTag = estimator.pose(blip);
        if (DEBUG)
            System.out.println(cameraToTag.getRotation().toMatrix());
        // pose is in the center, on the bore, and rotated.
        TestUtil.verify(new Transform3d(0, 0, 1, Offset.TAG), cameraToTag);
    }

}
