package org.team100.lib.localization;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Camera;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public class PoseFromCornersTest {
    @Test
    void test0() {
        PoseFromCorners estimator = new PoseFromCorners();
        Camera camera = Camera.UNKNOWN;
        double[] corners = {
                -0.08255, 0.08255,
                0.08255, 0.08255,
                0.08255, -0.08255,
                -0.08255, -0.08255 };
        Transform3d zfwd = estimator.pose(camera, corners);
        TestUtil.verify(new Transform3d(0, 0, 1, Rotation3d.ZERO), zfwd);
    }

}
