from datetime import datetime
from typing import override

import cv2
import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.projection.projection_base import ProjectionBase
from app.projection.projection_protocol import ProjectionFactory


class KannalaBrandt(ProjectionBase):
    """Kannala-Brandt four-parameter model implemented using OpenCV.

    see https://medium.com/@kennethjiang/calibrate-fisheye-lens-using-opencv-333b05afa0b0
    see https://medium.com/@kennethjiang/calibrate-fisheye-lens-using-opencv-part-2-13990f1b157f
    """

    def __init__(
        self,
        ns_per_row: int,
        K: MatLike,
        dist: MatLike,
        width: int,
        height: int,
        alpha: float,
    ) -> None:
        """
        ns_per_row: for rolling shutter
        K: intrinsic matrix
        dist: distortion coefficients
        width: sensor width in pixels
        height: sensor height in pixels
        alpha: fraction of image to keep.  0 = no black edges, 1 = all source px
        """
        print(f"[{datetime.now()}] *** Projection: KannalaBrandt")

        self._ns_per_row = ns_per_row
        self._K = K
        self._dist = dist
        R = np.eye(3)  # Only used for stereo, we don't do that.
        self._sensor_dim = (width, height)
        # print(f"sensor dim \n{self._sensor_dim}")
        # print(f"K\n{K}")

        # first use the src dimensions as the dst to measure the scale effect
        # the principal point arg is false because it seems to freak out otherwise
        new_K = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
            K, dist, self._sensor_dim, R, None, alpha, self._sensor_dim
        )
        # print(f"new K\n{new_K}")

        scale = K[0, 0] / new_K[0, 0]
        # print(f"scale: {scale}")

        # this size will preserve scale at the center
        bigger_dim = (int(width * scale), int(height * scale))
        # print(f"bigger dim\n{bigger_dim}")
        # this intrinsic matrix is for the larger size we use for undistort output
        self._big_K = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
            K, dist, self._sensor_dim, R, None, alpha, bigger_dim
        )
        # print(f"big K\n{self._big_K}")

        # we use fixed-point maps with lookups, because it's about 2x faster than floating-point.
        # you tell this function to use  CV_16SC2 for the first map, and then it puts
        # the interpolation lookup keys in the second map.
        # https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html#ga7dfb72c9cf9780a347fbe3d1c47e5d5a
        self._map1, self._map2 = cv2.fisheye.initUndistortRectifyMap(
            K, dist, R, self._big_K, bigger_dim, cv2.CV_16SC2
        )
        # print(f"map1 shape: {self._map1.shape}")
        # print(f"map2 shape: {self._map2.shape}")

        # it's more convenient to compute the scale using separate x and y floating-point maps
        # (u,v) is distorted, (u',v') is undistorted.
        # note these are inverse maps, (u,v) = f(u',v')
        map_x, map_y = cv2.fisheye.initUndistortRectifyMap(
            K, dist, R, self._big_K, bigger_dim, cv2.CV_32FC1
        )
        # print(f"mapx shape: {map_x.shape}")
        # print(f"mapy shape: {map_y.shape}")

        # note the peculiar order here, rows then columns.
        du_dvprime, du_duprime = np.gradient(map_x)
        dv_dvprime, dv_duprime = np.gradient(map_y)

        # Compute the Jacobian of the inverse, d(u,v)/d(u',v')
        H, W = map_x.shape
        # This is a 2x2 Jacobian for each point.
        J_inv = np.empty((H, W, 2, 2), dtype=np.float64)
        J_inv[..., 0, 0] = du_duprime
        J_inv[..., 0, 1] = du_dvprime
        J_inv[..., 1, 0] = dv_duprime
        J_inv[..., 1, 1] = dv_dvprime

        # print(f"Jinv shape: {J_inv.shape}")

        # invert to get the forward jacobian, d(u',v')/d(u,v)
        self._J = np.linalg.inv(J_inv)
        # print(f"J shape: {self._J.shape}")

    @override
    def undistort(self, img: MatLike) -> MatLike:
        if img.shape[1::-1] != self._sensor_dim:
            raise ValueError(
                f"img dim {img.shape[1::-1]} != sensor dim {self._sensor_dim}"
            )
        # return cv2.fisheye.undistortImage(img)
        return cv2.remap(
            img,
            self._map1,
            self._map2,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
        )

    @override
    def K(self) -> MatLike:
        """The intrinsic matrix for the undistorted image.
        This should have the same focal length as the original,
        but the center will be different."""
        return self._big_K

    @override
    def cov(self, cov: NDArray[np.float32], pairs: MatLike) -> NDArray[np.float32]:
        # pairs are undistorted, i.e. they lie in (u',v')
        # pairs shape is (N, 1, 2) in pixels, e.g. [[[u0',v0']],[[u1',v1']],...]
        uprime = pairs[:, 0, 0].astype(int)
        vprime = pairs[:, 0, 1].astype(int)
        # print(f"uprime\n{uprime}")
        # print(f"vprime\n{vprime}")

        # self._J shape is (H, W, 2, 2)
        # this yields the Jacobian per point, (N, 2, 2)
        J = self._J[vprime, uprime]
        # print(f"J\n{J}")

        covprime = np.einsum("...ij,...jk,...lk->...il", J, cov, J)
        return covprime

    @override
    def ns_per_row(self) -> int:
        return self._ns_per_row

    @override
    def distort(self, p: tuple[float, float]) -> tuple[float, float]:
        # p is normalized undistorted
        op = np.array([[[p[0], p[1], 1.0]]])
        # camera at the origin
        rvec = np.zeros((3, 1), dtype=np.float64)
        tvec = np.zeros((3, 1), dtype=np.float64)
        # use *original* K here.
        dpt, _ = cv2.fisheye.projectPoints(op, rvec, tvec, self._K, self._dist)
        # the result is [N,1,2] but N=1, take the last part
        return tuple(dpt[0, 0].tolist())

    @override
    def unproject(self, p: tuple[float, float]) -> tuple[float, float, float]:
        """For testing, very slow."""
        q = np.array([[[p[0], p[1]]]], dtype=np.float64)
        # (n,1,2)
        v = cv2.fisheye.undistortPoints(q, self._K, self._dist)
        return (v[0, 0, 0], v[0, 0, 1], 1)


class KannalaBrandtFactory(ProjectionFactory):
    def __init__(
        self,
        K: MatLike,
        dist: MatLike,
        alpha: float,
    ) -> None:
        self._K = K
        self._dist = dist
        self._alpha = alpha

    @override
    def get(
        self,
        ns_per_row: int,
        width: int,
        height: int,
    ) -> KannalaBrandt:
        return KannalaBrandt(
            ns_per_row,
            self._K,
            self._dist,
            width,
            height,
            self._alpha,
        )
