"""ArUco detection: image -> (u, v, apparent_px) for one expected marker id.

OpenCV 4.6 API (detectMarkers); no external detector package, no rectification
node - the simulated camera has zero distortion, measured, so there is nothing to
rectify. Apparent size is the mean of the four side lengths, which is what the
range estimate uses.
"""
import cv2
import numpy as np

_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
_PARAMS = cv2.aruco.DetectorParameters_create()
# Sub-pixel corner refinement: the adaptive threshold grows the black square by
# about a pixel per edge, which at 32 px apparent size is a 3 % range error.
_PARAMS.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX


def detect(gray, marker_id, cx, cy):
    corners, ids, _ = cv2.aruco.detectMarkers(gray, _DICT, parameters=_PARAMS)
    if ids is None:
        return None
    for c, i in zip(corners, ids.flatten()):
        if int(i) != marker_id:
            continue
        pts = c.reshape(4, 2)
        centre = pts.mean(axis=0)
        sides = np.linalg.norm(np.roll(pts, -1, axis=0) - pts, axis=1)
        return float(centre[0] - cx), float(centre[1] - cy), float(sides.mean())
    return None


def make_marker(path, marker_id, cells_px=100):
    """8x8-cell sheet: 4x4 code + 1-cell black border + 1-cell white quiet zone."""
    m = cv2.aruco.drawMarker(_DICT, marker_id, 6 * cells_px)
    sheet = cv2.copyMakeBorder(m, cells_px, cells_px, cells_px, cells_px,
                               cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(path, sheet)
    return sheet
