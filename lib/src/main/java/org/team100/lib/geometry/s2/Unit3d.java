package org.team100.lib.geometry.s2;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.VecBuilder;

/**
 * Represents a direction in 3d space as a unit vector in R3.
 * 
 * This is a different idea than Rotation3d, which specifies an angular
 * *transformation* in 3d space. This concept is described by Unit3 in
 * GTSAM.
 * 
 * Possible parameterizations:
 * 
 * * theta (equatorial), phi (polar)
 * * elevation (above horizontal), azimuth (equatorial)
 * * direction cosines (3 parameters with L2 norm = 1)
 * 
 * First let's try direction cosines.
 * 
 * l = cos(alpha)
 * m = cos(beta)
 * n = cos(gamma)
 * 
 * This parameterizes the unit vector (which lies in S2) as a 3d translation.
 * 
 * @see https://en.wikipedia.org/wiki/Direction_cosine
 */
public class Unit3d {
    private final double m_x;
    private final double m_y;
    private final double m_z;

    public Unit3d(double x, double y, double z) {
        double h = Math.sqrt(x * x + y * y + z * z);
        if (h < 1e-9)
            throw new IllegalArgumentException();
        m_x = x / h;
        m_y = y / h;
        m_z = z / h;
    }

    public Unit3d(Translation3d t) {
        this(t.getX(), t.getY(), t.getZ());
    }

    public double getX() {
        return m_x;
    }

    public double getY() {
        return m_y;
    }

    public double getZ() {
        return m_z;
    }

    /** Rotation from the z axis, used for camera directions. */
    public Rotation3d rotationFromZ() {
        return new Rotation3d(VecBuilder.fill(0, 0, 1), VecBuilder.fill(m_x, m_y, m_z));
    }

    @Override
    public boolean equals(Object obj) {
        return obj instanceof Unit3d other
                && Math.abs(other.m_x - m_x) < 1E-9
                && Math.abs(other.m_y - m_y) < 1E-9
                && Math.abs(other.m_z - m_z) < 1E-9;
    }

    @Override
    public String toString() {
        return String.format("%f %f %f", m_x, m_y, m_z);
    }

    public static final Unit3dStruct struct = new Unit3dStruct();

}
