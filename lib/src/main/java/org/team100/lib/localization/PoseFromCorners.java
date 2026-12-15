package org.team100.lib.localization;

import java.io.IOException;

import org.opencv.calib3d.Calib3d;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.team100.lib.camera.Camera;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.vision.apriltag.AprilTagPoseEstimator;
import org.wpilib.vision.camera.OpenCvLoader;

/**
 * Use NORMALIZED, UNDISTORTED AprilTag corners to derive a pose estimate.
 * 
 * This is a half-step to GTSAM; it's not better than
 * doing the pose estimation on the Raspberry Pi.
 */
public class PoseFromCorners {
    private static final double TAG_SIZE_M = 0.1651;

    static {
        try {
            OpenCvLoader.forceLoad();
        } catch (IOException e) {
            throw new RuntimeException(e);
        }
    }
    private static final MatOfPoint2f CORNERS_FOR_HOMOGRAPHY = new MatOfPoint2f(
            new Point(-1, 1),
            new Point(1, 1),
            new Point(1, -1),
            new Point(-1, -1));

    private final AprilTagPoseEstimator m_estimator;

    public PoseFromCorners() {
        // Config for "calibrated camera" i.e. NORMALIZED UNDISTORTED coordinates.
        AprilTagPoseEstimator.Config conf = new AprilTagPoseEstimator.Config(
                TAG_SIZE_M, 1, 1, 0, 0);
        m_estimator = new AprilTagPoseEstimator(conf);
    }

    /**
     * Compute the pose based on the NORMALIZED UNDISTORTED corners.
     * 
     * This is the "z on the axis" camera coordinate pose.
     */
    public Transform3d pose(Camera camera, double[] corners) {
        double[] homography = getOpenCvHomographyArray(corners);
        return m_estimator.estimate(homography, corners);
    }

    private double[] getOpenCvHomographyArray(double[] corners) {
        MatOfPoint2f dstPoints = new MatOfPoint2f(
                new Point(corners[0], corners[1]),
                new Point(corners[2], corners[3]),
                new Point(corners[4], corners[5]),
                new Point(corners[6], corners[7]));
        Mat openCvHomographyMat = Calib3d.findHomography(
                CORNERS_FOR_HOMOGRAPHY, dstPoints);
        double[] openCvHomographyArray = new double[9];
        openCvHomographyMat.get(0, 0, openCvHomographyArray);
        return openCvHomographyArray;
    }
}
