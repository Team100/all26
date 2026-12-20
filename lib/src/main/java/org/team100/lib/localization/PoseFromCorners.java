package org.team100.lib.localization;

import java.io.IOException;

import org.opencv.calib3d.Calib3d;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.team100.lib.camera.Offset;
import org.team100.lib.localization.map.AllTags;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.util.ArrayUtil;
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
    static {
        try {
            OpenCvLoader.forceLoad();
        } catch (IOException e) {
            throw new RuntimeException(e);
        }
    }
    /** Corners in UV plane. */
    private static final MatOfPoint2f CORNERS_FOR_HOMOGRAPHY = new MatOfPoint2f(
            new Point(-1, 1),
            new Point(1, 1),
            new Point(1, -1),
            new Point(-1, -1));

    public PoseFromCorners() {
    }

    /**
     * Compute the tag pose in the camera frame,
     * based on the NORMALIZED UNDISTORTED corners.
     * 
     * The camera lens points along the camera frame +z axis, and the returned tag pose
     *  normal is "out of the page" along the tag-frame +x axis.
     */
    Transform3d pose(int id, double[] corners) {
        if (ArrayUtil.anyabsgt(corners, 3))
            throw new IllegalArgumentException("corners must be normalized");
        double[] homography = getOpenCvHomographyArray(corners);

        AprilTagPoseEstimator.Config conf = new AprilTagPoseEstimator.Config(
                AllTags.SIZE_FOR_ID(id), 1, 1, 0, 0);
        AprilTagPoseEstimator estimator = new AprilTagPoseEstimator(conf);

        // This method produces really bad results, like really bad.
        // Transform3d estimate = estimator.estimateHomography(homography);
        // Because WPILib haven't turned off DEBUG in the Apriltag lib, this estimator
        // prints to stderr a lot. but it makes better poses than the method above.
        Transform3d estimate = estimator.estimate(homography, corners);

        // the returned estimate is "z into the page" but we want "x out of the page".
        return estimate.plus(Offset.TAG_TRANSFORM);
    }

    /**
     * Camera-to-tag
     * 
     * This yields the tag pose in the camera frame, where the lens is pointing
     * along the +z axis, and the tag normal is "out of the page" along the +x axis.
     */
    public Transform3d pose(Blip blip) {
        int id = blip.getId();
        float[] corners = blip.getCorners();
        double[] dCorners = ArrayUtil.toDouble(corners);
        return pose(id, dCorners);
    }

    static double[] getOpenCvHomographyArray(double[] corners) {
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
