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
 * 
 * Because the camera frame is "undistorted," the uncertainty of the measurement
 * varies, and so the full covariance matrix is included in each Fix.
 */
public class Fix {
    public final long timestamp;
    public final float x;
    public final float y;
    public final float c11;
    public final float c12;
    public final float c21;
    public final float c22;

    public Fix(
            long timestamp,
            float x, float y,
            float c11, float c12,
            float c21, float c22) {
        this.timestamp = timestamp;
        this.x = x;
        this.y = y;
        this.c11 = c11;
        this.c12 = c12;
        this.c21 = c21;
        this.c22 = c22;
    }

    @Override
    public String toString() {
        return "Fix [timestamp = " + timestamp //
                + ", x=" + x + ", y=" + y + "]";
    }

    public static final FixStruct struct = new FixStruct();
}
