package org.team100.lib.localization.network;

/**
 * Fixes corresponding to AprilTag corner pixels.
 */
public class Blip {
    /** Apriltag id number */
    private final int m_id;
    /** Lower-left */
    private final Fix m_fix0;
    /** Lower-right */
    private final Fix m_fix1;
    /** Upper-right */
    private final Fix m_fix2;
    /** Upper-left */
    private final Fix m_fix3;

    public Blip(int id, Fix fix0, Fix fix1, Fix fix2, Fix fix3) {
        m_id = id;
        m_fix0 = fix0;
        m_fix1 = fix1;
        m_fix2 = fix2;
        m_fix3 = fix3;
    }

    /** All fixes in order. */
    public Fix[] all() {
        return new Fix[] { m_fix0, m_fix1, m_fix2, m_fix3 };
    }

    /**
     * Pixel corners of the tag.
     * 
     * Lower left first,then counter-clockwise.
     */
    public float[] getCorners() {
        return new float[] {
                m_fix0.getX(), m_fix0.getY(),
                m_fix1.getX(), m_fix1.getY(),
                m_fix2.getX(), m_fix2.getY(),
                m_fix3.getX(), m_fix3.getY() };
    }

    /**
     * Arithmetic mean of all four timestamps, in microseconds.
     * 
     * This is appropriate for motionless measurements, or with a global-shutter
     * camera, or where accuracy required is low.
     */
    public long meanTimestamp() {
        return (m_fix0.getTimestamp() +
                m_fix1.getTimestamp() +
                m_fix2.getTimestamp() +
                m_fix3.getTimestamp()) / 4l;
    }

    public int getId() {
        return m_id;
    }

    public Fix getFix0() {
        return m_fix0;
    }

    public Fix getFix1() {
        return m_fix1;
    }

    public Fix getFix2() {
        return m_fix2;
    }

    public Fix getFix3() {
        return m_fix3;
    }

    @Override
    public String toString() {
        return "Blip [id=" + m_id
                + ", fix0=" + m_fix0
                + ", fix1=" + m_fix1
                + ", fix2=" + m_fix2
                + ", fix3=" + m_fix3
                + "]";
    }

    public static final BlipStruct struct = new BlipStruct();
}
