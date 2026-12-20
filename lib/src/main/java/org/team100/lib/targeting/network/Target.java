package org.team100.lib.targeting.network;

import org.team100.lib.geometry.s2.Unit3d;
import org.team100.lib.network.Synced;

public class Target implements Synced {
    /**
     * Server time in microseconds.
     * 
     * The timestamp of a Target is synchronized using Sync, so it is assumed to be
     * exactly in sync with the real server time; there are no additional offsets.
     */
    private final long m_timestamp;
    /** Unit vector pointing in the directino of the target. */
    private final Unit3d m_bearing;
    /** Range to target in focal length units. */
    private final float m_range;

    /**
     * @param timestamp microseconds
     * @param bearing   bearing to target as a normalized translation
     * @param range     range to target, normalized to unit focal length.
     */
    public Target(long timestamp, Unit3d bearing, float range) {
        m_timestamp = timestamp;
        m_bearing = bearing;
        m_range = range;
    }

    @Override
    public long getTimestamp() {
        return m_timestamp;
    }

    /**
     * This used to be based on "x-bore" coordinates, but now it uses "z-bore",
     * like the apriltags coordinates, so that we can use the same offset.
     * so a positive y in x-bore would be a negative x in z-bore.
     * A bearing straight ahead would be (0, 0, 1).
     */
    public Unit3d bearing() {
        return m_bearing;
    }

    public float range() {
        return m_range;
    }

    public static final TargetStruct struct = new TargetStruct();

}
