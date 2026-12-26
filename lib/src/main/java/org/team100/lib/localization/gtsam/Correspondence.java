package org.team100.lib.localization.gtsam;

import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.network.Fix;
import org.wpilib.math.geometry.Transform3d;

/**
 * For a single tag, describes the correspondence between the four tag corners
 * as 3d world-relative landmarks and four 2d camera-pixel measurements, with
 * some camera parameters.
 */
public class Correspondence {
    private final FieldTag100 m_tag;
    private final Fix[] m_measurements;
    private final Transform3d m_offset;

    /**
     * @param tag          includes landmarks in world coordinates
     * @param measurements fixes for this tag
     * @param offset       from robot (x-fwd) to camera (z-bore x-right)
     */
    public Correspondence(
            FieldTag100 tag,
            Fix[] measurements,
            Transform3d offset) {
        if (measurements.length != 4)
            throw new IllegalArgumentException();
        m_tag = tag;
        m_measurements = measurements;
        m_offset = offset;
    }

    /**
     * Arithmetic mean of all four timestamps, in seconds.
     * 
     * This is appropriate for motionless measurements, or with a global-shutter
     * camera, or where accuracy required is low.
     */
    public double meanTimestampSec() {
        return (double) (m_measurements[0].getTimestamp() +
                m_measurements[0].getTimestamp() +
                m_measurements[0].getTimestamp() +
                m_measurements[0].getTimestamp()) / 4e6;
    }

    public FieldTag100 getTag() {
        return m_tag;
    }

    public Fix[] getMeasurements() {
        return m_measurements;
    }

    public Transform3d getOffset() {
        return m_offset;
    }
}
