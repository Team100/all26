package org.team100.lib.targeting.network;

import org.team100.lib.geometry.s2.Unit3d;
import org.team100.lib.network.Synced;

public class Target implements Synced {
    private final long m_timestamp;
    private final Unit3d m_bearing;
    private final float m_size;

    /**
     * @param timestamp microseconds including rolling-shutter effect
     * @param bearing   bearing as a unit vector
     * @param size      approximate subtended angle
     */
    public Target(long timestamp, Unit3d bearing, float size) {
        m_timestamp = timestamp;
        m_bearing = bearing;
        m_size = size;
    }

    @Override
    public long getTimestamp() {
        return m_timestamp;
    }

    /**
     * Bearing expressed as a unit vector pointing in the direction of the target.
     * 
     * This used to be based on "x-bore" coordinates, but now it uses "z-bore",
     * like the apriltags coordinates, so that we can use the same offset.
     * so a positive y in x-bore would be a negative x in z-bore.
     * A bearing straight ahead would be (0, 0, 1).
     */
    public Unit3d bearing() {
        return m_bearing;
    }

    /**
     * Apparent size of the target.
     * 
     * It is the size in pixels divided by the focal length.
     * 
     * For small angles this is roughly the subtended angle.
     */
    public float size() {
        return m_size;
    }

    /**
     * True range, given target size.
     */
    public double rangeMeters(double targetSizeMeters) {
        return targetSizeMeters / m_size;
    }

    public static final TargetStruct struct = new TargetStruct();

}
