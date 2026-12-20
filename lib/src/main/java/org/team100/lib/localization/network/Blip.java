package org.team100.lib.localization.network;

import org.wpilib.math.geometry.Translation2d;

/**
 * Fixes corresponding to AprilTag corner pixels.
 */
public class Blip {
    /**
     * Server time in microseconds.
     * 
     * The timestamp of a blip is synchronized using Sync, so it is assumed to be
     * exactly in sync with the real server time; there are no additional offsets.
     */
    public final long timestamp;
    /** Apriltag id number */
    public final int id;

    /** Lower-left */
    public final Fix fix0;
    /** Lower-right */
    public final Fix fix1;
    /** Upper-right */
    public final Fix fix2;
    /** Upper-left */
    public final Fix fix3;

    public Blip(long timestamp, int id,
            float x0, float y0,
            float c011, float c012, float c021, float c022,
            float x1, float y1,
            float c111, float c112, float c121, float c122,
            float x2, float y2,
            float c211, float c212, float c221, float c222,
            float x3, float y3,
            float c311, float c312, float c321, float c322) {
        this.timestamp = timestamp;
        this.id = id;
        this.fix0 = new Fix(timestamp, x0, y0, c011, c012, c021, c022);
        this.fix1 = new Fix(timestamp, x1, y1, c111, c112, c121, c122);
        this.fix2 = new Fix(timestamp, x2, y2, c211, c212, c221, c322);
        this.fix3 = new Fix(timestamp, x3, y3, c311, c312, c321, c322);
    }

    /** Translation of each corner, normalized, undistorted. */
    public Translation2d[] pixels() {
        return new Translation2d[] {
                new Translation2d(fix0.x, fix0.y),
                new Translation2d(fix1.x, fix1.y),
                new Translation2d(fix2.x, fix2.y),
                new Translation2d(fix3.x, fix3.y)
        };
    }

    /**
     * Pixel corners of the tag.
     * 
     * Lower left first,then counter-clockwise.
     */
    public float[] getCorners() {
        return new float[] {
                fix0.x, fix0.y,
                fix1.x, fix1.y,
                fix2.x, fix2.y,
                fix3.x, fix3.y };
    }

    @Override
    public String toString() {
        return "Blip [timestamp = " + timestamp //
                + ", id=" + id + "]";
    }

    public static final BlipStruct struct = new BlipStruct();
}
