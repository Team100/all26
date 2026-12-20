package org.team100.lib.localization;

import org.team100.lib.localization.network.Blip;
import org.team100.lib.localization.network.Fix;

public class TestBlips {

    /** id 1, one meter ahead */
    public static final Blip BLIP_1_AHEAD = new Blip(
            1,
            new Fix(0, -0.08255f, 0.08255f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.08255f, 0.08255f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.08255f, -0.08255f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, -0.08255f, -0.08255f, 1e-6f, 0, 0, 1e-6f));

    public static final Blip BLIP_1_OBLIQUE = new Blip(
            1,
            new Fix(0, -0.1f, 0.1f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.06f, 0.06f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.06f, -0.06f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, -0.1f, -0.1f, 1e-6f, 0, 0, 1e-6f));

    public static final Blip BLIP_1_OBLIQUE_2 = new Blip(
            1,
            new Fix(0, -0.1f, 0.1f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.1f, 0.1f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.06f, -0.06f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, -0.06f, -0.06f, 1e-6f, 0, 0, 1e-6f));

    /** id 3, one meter ahead */
    public static final Blip BLIP_3_AHEAD = new Blip(
            3,
            new Fix(0, -0.082f, 0.082f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.082f, 0.082f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.082f, -0.082f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, -0.082f, -0.082f, 1e-6f, 0, 0, 1e-6f));
    /** id 4, one meter ahead */
    public static final Blip BLIP_4_AHEAD = new Blip(
            4,
            new Fix(0, -0.082f, 0.082f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.082f, 0.082f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.082f, -0.082f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, -0.082f, -0.082f, 1e-6f, 0, 0, 1e-6f));
    /** id 7, one meter ahead */
    public static final Blip BLIP_7_AHEAD = new Blip(
            7,
            new Fix(0, -0.082f, 0.082f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.082f, 0.082f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, 0.082f, -0.082f, 1e-6f, 0, 0, 1e-6f),
            new Fix(0, -0.082f, -0.082f, 1e-6f, 0, 0, 1e-6f));

}
