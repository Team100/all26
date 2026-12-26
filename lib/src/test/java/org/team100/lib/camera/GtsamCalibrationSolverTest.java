package org.team100.lib.camera;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.localization.TestBlips;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.network.CameraReader;

public class GtsamCalibrationSolverTest {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        // the solver doesn't actually succeed with this little data; this is just to
        // see that it doesn't crash.
        GtsamCalibrationSolver solver = new GtsamCalibrationSolver();
        NoisyCalibration prior = new NoisyCalibration(
                new Calibration(1000, 1000, 0, 500, 500, 0, 0, 0, 0),
                new double[] { 100, 100, 0.1, 10, 10, 0.1, 0.1, 0.1, 0.1 });
        Camera camera = Camera.SIM0;

        // one camera frame
        Blip blip1 = TestBlips.BLIP_1_OBLIQUE;
        Blip[] blips = new Blip[] {
                blip1, blip1, blip1, blip1, blip1, blip1, blip1, blip1, blip1, blip1 };
        CameraReader.Record<Blip> record1 = new CameraReader.Record<>(camera, blips);

        // another camera frame
        Blip blip2 = TestBlips.BLIP_1_OBLIQUE_2;
        Blip[] blips2 = new Blip[] {
                blip2, blip2, blip2, blip2, blip2, blip2, blip2, blip2, blip2, blip2 };
        CameraReader.Record<Blip> record2 = new CameraReader.Record<>(camera, blips2);

        List<CameraReader.Record<Blip>> records = List.of(record1, record2);
        GtsamCalibrationSolver.Result result = solver.solve(prior, records);
        NoisyCalibration cal = result.result();
        assertEquals(80, result.n());
        double rmse = result.rmse();
        double mae = result.mae();
        double p95 = result.p95();
        if (DEBUG) {
            System.out.println(cal);
            System.out.println(rmse);
            System.out.println(mae);
            System.out.println(p95);
        }
    }

}
