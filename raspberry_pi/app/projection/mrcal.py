import io
from datetime import datetime
from typing import override

import mrcal
import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.projection.projection_base import ProjectionBase
from app.projection.projection_protocol import ProjectionFactory
from app.util.files import read_txt_file

INCLUDE_MODEL_UNCERTAINTY = False
"""If false, the covariance transforms measurement error only.
If true, the covariance also includes an estimate of the error
in the transformation itself, which is very slow to compute.
This should not be used until it is made faster."""


class Mrcal(ProjectionBase):
    """mrcal model loaded from file."""

    def __init__(self, ns_per_row: int, filename: str) -> None:
        print(f"[{datetime.now()}] *** Projection: Mrcal")

        self._ns_per_row = ns_per_row
        self._model = mrcal.cameramodel(io.StringIO(read_txt_file(filename)))
        # print(f"imager size {self._model.imagersize()}")
        kscale = mrcal.scale_focal__best_pinhole_fit(self._model, "corners")  # type: ignore
        # print(f"scale: {kscale}")
        scale = 1.0 / kscale  # type: ignore
        intrinsics = self._model.intrinsics()[1]  # type: ignore
        fx = intrinsics[0]  # type: ignore
        fy = intrinsics[1]  # type: ignore
        cx = intrinsics[2]  # type: ignore
        cy = intrinsics[3]  # type: ignore
        # new K has same f, but bigger c
        self._big_K = np.array(
            [
                [fx, 0, cx * scale],
                [0, fy, cy * scale],
                [0, 0, 1],
            ]
        )
        self._pinhole = mrcal.pinhole_model_for_reprojection(  # type: ignore
            self._model,
            scale_focal=1.0,
            scale_image=scale,  # type: ignore
        )
        self._transform_map = mrcal.image_transformation_map(self._model, self._pinhole)  # type: ignore
        # print(f"transform map shape {self._transform_map.shape}")

        d_dy, d_dx = np.gradient(self._transform_map, axis=(0, 1))  # type: ignore
        # print(f"d_dx shape: {d_dx.shape}")
        # print(f"d_dy shape: {d_dy.shape}")

        J_inv = np.empty(self._transform_map.shape[:2] + (2, 2), dtype=np.float64)  # type: ignore
        J_inv[..., 0, 0] = d_dx[..., 0]  # dx_from / dx_to
        J_inv[..., 0, 1] = d_dy[..., 0]  # dx_from / dy_to
        J_inv[..., 1, 0] = d_dx[..., 1]  # dy_from / dx_to
        J_inv[..., 1, 1] = d_dy[..., 1]  # dy_from / dy_to
        # print(f"Jinv shape: {J_inv.shape}")

        # 4. Invert J_map to get J_prop = d(q_to) / d(q_from)
        # (Mask out invalid/NaN regions of mapxy first to avoid LinAlgError)
        valid = np.all(np.isfinite(J_inv), axis=(-2, -1))
        self._J = np.full_like(J_inv, np.nan)

        # invert to get the forward jacobian, d(u',v')/d(u,v)
        self._J[valid] = np.linalg.inv(J_inv[valid])

        self._J = np.linalg.inv(J_inv)  # type: ignore
        # print(f"J shape: {self._J.shape}")

    @override
    def undistort(self, img: MatLike) -> MatLike:
        return mrcal.transform_image(img, self._transform_map)  # type: ignore

    @override
    def K(self) -> MatLike:
        return self._big_K

    @override
    def cov(self, cov: NDArray[np.float32], pairs: MatLike) -> NDArray[np.float32]:
        # this function models only detection noise, not projection error.
        # TODO: add projection_uncertainty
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

        if not INCLUDE_MODEL_UNCERTAINTY:
            return covprime

        # WARNING WARNING WARNING
        #
        # this is VERRRRRRY slow, don't use it until it's faster.
        #
        # WARNING WARNING WARNING

        lensmodel, intrinsics = self._model.intrinsics()  # type: ignore
        q = pairs.reshape(-1, 2).astype(float)
        # print(f"q: {q}")
        # very slow
        v = mrcal.unproject(q, lensmodel, intrinsics, normalize=True)  # type: ignore
        # WARNING: this random guess at distance is both wrong and important.
        p_cam = v * 2.0  # type: ignore
        pu = mrcal.projection_uncertainty(p_cam, self._model)  # type: ignore
        # print(f"pu\n{pu}")
        # print(f"covprime\n{covprime}")
        total_uncertainty = pu + covprime  # type: ignore
        # print(f"total uncertainty\n{total_uncertainty}")
        return total_uncertainty  # type: ignore

    @override
    def ns_per_row(self) -> int:
        return self._ns_per_row

    @override
    def distort(self, p: tuple[float, float]) -> tuple[float, float]:
        # p is normalized undistorted
        op = np.array([[[p[0], p[1], 1.0]]])
        lensmodel, intrinsics = self._model.intrinsics()  # type: ignore
        dpt = mrcal.project(op, lensmodel, intrinsics)  # type: ignore
        # the result is [N,1,2] but N=1, take the last part
        return tuple(dpt[0, 0].tolist())  # type: ignore

    @override
    def unproject(self, p: tuple[float, float]) -> tuple[float, float, float]:
        """For testing, very slow."""
        q = np.array([[p[0], p[1]]], dtype=np.float64)
        lensmodel, intrinsics = self._model.intrinsics()  # type: ignore
        v = mrcal.unproject(q, lensmodel, intrinsics)  # type: ignore
        return tuple(v[0])  # type:ignore


class MrcalFactory(ProjectionFactory):
    def __init__(self, filename: str) -> None:
        self._filename = filename

    @override
    def get(
        self,
        ns_per_row: int,
        width: int,
        height: int,
    ) -> Mrcal:
        proj = Mrcal(ns_per_row, self._filename)
        (model_width, model_height) = proj._model.imagersize()  # type: ignore
        if model_width != width:
            raise ValueError(f"width {model_width} != width {width}")
        if model_height != height:
            raise ValueError(f"model height {model_height} != height {height}")
        return proj
