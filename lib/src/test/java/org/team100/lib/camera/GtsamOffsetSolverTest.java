package org.team100.lib.camera;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Arrays;
import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.localization.TestBlips;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.testing.TestUtil;
import org.team100.lib.uncertainty.NoisyTransform3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

public class GtsamOffsetSolverTest {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        GtsamOffsetSolver solver = new GtsamOffsetSolver(FieldTag100.FIELD_TAG_SIZE_M);
        List<Blip> blips = List.of(TestBlips.BLIP_1_AHEAD);
        GtsamOffsetSolver.Result rr = solver.solve(blips);
        assertEquals(4, rr.n());
        assertEquals(7e-9, rr.rmse(), 1e-9);
        assertEquals(7e-9, rr.mae(), 1e-9);
        assertEquals(7e-9, rr.p95(), 1e-9);
        NoisyTransform3d estimate = rr.result();
        Transform3d t = estimate.transform();
        Translation3d tt = t.getTranslation();
        Rotation3d r = t.getRotation();
        Quaternion q = r.getQuaternion();
        if (DEBUG) {
            System.out.printf("T(%6.3f %6.3f %6.3f) R(%6.3f %6.3f %6.3f)\n",
                    t.getX(), t.getY(), t.getZ(),
                    r.getX(), r.getY(), r.getZ());
            System.out.println(Arrays.toString(estimate.sigma()));
            System.out.printf("Q(%6.3f %6.3f %6.3f %6.3f)",
                    q.getW(), q.getX(), q.getY(), q.getZ());
        }

        // the blip above is for 1m away, on bore.
        TestUtil.verify(new Translation3d(0, 0, 1.0000000), tt);
        
        // tag is in the YZ plane, camera is in the XY plane,
        // for the camera to look at it, roll 90 CCW, then yaw 90 right.
        // to move the tag so the camera can see it, invert the rotation,
        // e.g. pitch 90 up, yaw 90 left
        TestUtil.verify(new Rotation3d(0, -Math.PI / 2, Math.PI / 2), r);
    }

}
