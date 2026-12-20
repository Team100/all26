package org.team100.lib.targeting.network;

import org.team100.lib.geometry.s2.Unit3d;
import org.team100.lib.network.Synced;

public class Target implements Synced {
    private final long timestamp;
    private final Unit3d bearing;
    private final float range;

    /**
     * @param timestamp microseconds
     * @param bearing   bearing to target as a normalized translation
     * @param range     range to target, normalized to unit focal length.
     */
    public Target(long timestamp, Unit3d bearing, float range) {
        this.timestamp = timestamp;
        this.bearing = bearing;
        this.range = range;
    }

    @Override
    public long getTimestamp() {
        return timestamp;
    }

    /**
     * This used to be based on "x-bore" coordinates, but now it uses "z-bore",
     * like the apriltags coordinates, so that we can use the same offset.
     * so a positive y in x-bore would be a negative x in z-bore.
     * A bearing straight ahead would be (0, 0, 1).
     */
    public Unit3d bearing() {
        return bearing;
    }

    public float range() {
        return range;
    }

    public static final TargetStruct struct = new TargetStruct();

}
