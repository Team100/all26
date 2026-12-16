package org.team100.lib.localization.network;

import org.wpilib.math.geometry.Translation2d;

/**
 * Mirrors raspberry_pi Blip.
 * 
 * Includes corner pixels (x,y).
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

    /** Lower-left x. */
    public final float x0;
    /** Lower-left y. */
    public final float y0;
    // lower-left covariance
    public final float c011;
    public final float c012;
    public final float c021;
    public final float c022;

    /** Lower-right x. */
    public final float x1;
    /** Lower-right y. */
    public final float y1;
    // lower-right covariance
    public final float c111;
    public final float c112;
    public final float c121;
    public final float c122;

    /** Upper-right x. */
    public final float x2;
    /** Upper-right y. */
    public final float y2;
    // upper-right covariance
    public final float c211;
    public final float c212;
    public final float c221;
    public final float c222;

    /** Upper-left x. */
    public final float x3;
    /** Upper-left y. */
    public final float y3;
    // upper-left covariance
    public final float c311;
    public final float c312;
    public final float c321;
    public final float c322;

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
        this.x0 = x0;
        this.y0 = y0;
        this.c011 = c011;
        this.c012 = c012;
        this.c021 = c021;
        this.c022 = c022;
        this.x1 = x1;
        this.y1 = y1;
        this.c111 = c111;
        this.c112 = c112;
        this.c121 = c121;
        this.c122 = c122;
        this.x2 = x2;
        this.y2 = y2;
        this.c211 = c211;
        this.c212 = c212;
        this.c221 = c221;
        this.c222 = c222;
        this.x3 = x3;
        this.y3 = y3;
        this.c311 = c311;
        this.c312 = c312;
        this.c321 = c321;
        this.c322 = c322;
    }

    /** Translation of each corner, normalized, undistorted. */
    public Translation2d[] pixels() {
        return new Translation2d[] {
                new Translation2d(x0, y0),
                new Translation2d(x1, y1),
                new Translation2d(x2, y2),
                new Translation2d(x3, y3)
        };
    }

    /**
     * Pixel corners of the tag.
     * 
     * Lower left first,then counter-clockwise.
     */
    public float[] getCorners() {
        return new float[] { x0, y0, x1, y1, x2, y2, x3, y3 };
    }

    @Override
    public String toString() {
        return "Blip [timestamp = " + timestamp //
                + ", id=" + id + "]";
    }

    public static final BlipStruct struct = new BlipStruct();
}
