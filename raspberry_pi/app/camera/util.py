from pathlib import Path

import cv2
import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray


def load(
    filename: str,
    size: tuple[int, int] | None = None,  # (width, height)
    k1: float = 0.0,
) -> MatLike:
    p = Path(__file__).parent / filename
    pathstr: str = str(p)
    # force the file to be read as three-channel BGR
    file = cv2.imread(pathstr, cv2.IMREAD_COLOR)
    if file is None:
        raise ValueError("no file: " + pathstr)
    # img is 3 channel BGR
    img: MatLike = file
    if size is not None:
        img = cv2.resize(img, size)
    height: int = img.shape[0]
    width: int = img.shape[1]
    return _redistort(img, height, width, k1)


def _redistort(img: MatLike, height: int, width: int, k1: float) -> MatLike:  # type: ignore
    """Use "remap" to invert the undistortion function.

    undistortPoints() takes distorted points as input and yields true points.

    So we make a matrix of points, each of which is its own location.

    When we give undistortPoints() each location, it treats it as if it were from the
    distorted image, and so yields a location corresponding to the true image.
    This is, therefore, a "forward" map.

    remap() takes each point in the *destination* matrix, and applies the map to find
    the point in the *source* matrix that should be used. This is an "inverse" map.

    So using the "undistort" map with "remap" will invert it, becoming "distort."

    Instead, we could apply the analytic distortion model to the input image, but
    that would require interpolation in the destination (to fill the holes),
    and that seems harder.
    """

    # Each value is its location.

    grid: NDArray[np.float32] = np.indices((height, width), dtype=np.float32)  # type: ignore
    grid_y: NDArray[np.float32] = grid[0]
    grid_x: NDArray[np.float32] = grid[1]

    # Flatten row-major.
    x_flat: NDArray[np.float32] = grid_x.ravel()
    y_flat: NDArray[np.float32] = grid_y.ravel()

    # Statck to make a 2d array where each row is a pair, like MatofPoint2f.
    points: MatLike = np.stack([x_flat, y_flat], axis=-1).reshape(-1, 1, 2)

    fx = width
    fy = height
    cx = width / 2
    cy = height / 2
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
    D = np.array([k1, 0.0, 0.0, 0.0])

    # Make the undistortion map.
    distort_map: MatLike = cv2.undistortPoints(points, K, D, P=K)
    distort_map = distort_map.reshape(height, width, 2)

    # Separate the x and y because that's what remap wants.
    map_x = distort_map[:, :, 0]
    map_y = distort_map[:, :, 1]

    # Apply the map.
    return cv2.remap(img, map_x, map_y, interpolation=cv2.INTER_LINEAR)
