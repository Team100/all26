package org.team100.lib.localization.network;

/**
 * A Fix is a measurement of a landmark in a camera frame, using normalized,
 * undistorted coordinates.
 * 
 * The normalized coordinates have unit focal length and zero center, i.e.
 * 
 * x = (u-cx)/fx
 * y = (v-cy)/fy
 * 
 * The reason to use normalized, undistorted coordinates is so that the
 * receiver doesn't need to know the sender's intrinsics.
 * 
 * Covariances are also expressed in normalized terms.
 * 
 * Because different rows in the camera are exposed at different times, each Fix
 * has its own timestamp, synchronized with the server using the Sync protocol.
 * For global-shutter cameras, each frame's timestamps will all be the same.
 * 
 * Because the camera frame is "undistorted," the uncertainty of the measurement
 * varies, and so the full covariance matrix is included in each Fix.
 */
public class Fix {
    /**
     * Server time in microseconds.
     * 
     * The timestamp of a Fix is synchronized using Sync, so it is assumed to be
     * exactly in sync with the real server time; there are no additional offsets.
     */
    private final long m_timestamp;
    /** Undistorted normalized x (horizontal, positive-right) */
    private final float m_x;
    /** Undistorted normalized y (vertical, positive-down) */
    private final float m_y;
    /** Variance of x */
    private final float m_c11;
    /** Covariance between x and y */
    private final float m_c12;
    /** Covariance between x and y */
    private final float m_c21;
    /** Variance of y */
    private final float m_c22;

    public Fix(
            long timestamp,
            float x, float y,
            float c11, float c12,
            float c21, float c22) {
        m_timestamp = timestamp;
        m_x = x;
        m_y = y;
        m_c11 = c11;
        m_c12 = c12;
        m_c21 = c21;
        m_c22 = c22;
    }

    public float[] pf() {
        return new float[] { m_x, m_y };
    }

    public double[] pd() {
        return new double[] { m_x, m_y };
    }

    public float[][] covf() {
        return new float[][] {
                { m_c11, m_c12 },
                { m_c21, m_c22 } };
    }

    public double[][] covd() {
        return new double[][] {
                { m_c11, m_c12 },
                { m_c21, m_c22 } };
    }

    public long getTimestamp() {
        return m_timestamp;
    }

    public float getX() {
        return m_x;
    }

    public float getY() {
        return m_y;
    }

    public float getC11() {
        return m_c11;
    }

    public float getC12() {
        return m_c12;
    }

    public float getC21() {
        return m_c21;
    }

    public float getC22() {
        return m_c22;
    }

    @Override
    public String toString() {
        return "Fix [timestamp = " + m_timestamp //
                + ", x=" + m_x + ", y=" + m_y + "]";
    }

    public static final FixStruct struct = new FixStruct();
}
