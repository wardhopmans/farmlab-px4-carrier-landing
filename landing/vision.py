"""ArUco detection: image -> {id: (u, v, apparent_px, up_u, up_v)} for every marker in view.

Runs on OpenCV 4.6 (PC-B) and on the 4.7+ ArucoDetector API, whichever the Pi ships;
no external detector package and no rectification - the simulated camera has zero
distortion, measured. Apparent size is the mean of the four side lengths, which is
what the range estimate uses. (up_u, up_v) is the marker's own orientation in the
image: the vector from its bottom edge to its top edge in pixels, which carries the
carrier's heading because the marker is taped with its top edge pointing forward.
Sub-pixel corner refinement: the adaptive threshold grows the black square by about
a pixel per edge, 3 % at 32 px.
"""
import cv2
import numpy as np

_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, 'ArucoDetector'):                       # OpenCV >= 4.7
    _PARAMS = cv2.aruco.DetectorParameters()
    _PARAMS.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    _detect = cv2.aruco.ArucoDetector(_DICT, _PARAMS).detectMarkers
    _draw = cv2.aruco.generateImageMarker
else:                                                         # OpenCV 4.6
    _PARAMS = cv2.aruco.DetectorParameters_create()
    _PARAMS.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    _detect = lambda gray: cv2.aruco.detectMarkers(gray, _DICT, parameters=_PARAMS)
    _draw = cv2.aruco.drawMarker


def detect_all(gray, cx, cy):
    corners, ids, _ = _detect(gray)
    out = {}
    if ids is None:
        return out
    for c, i in zip(corners, ids.flatten()):
        pts = c.reshape(4, 2)                                 # clockwise from the marker's top-left corner
        centre = pts.mean(axis=0)
        sides = np.linalg.norm(np.roll(pts, -1, axis=0) - pts, axis=1)
        up = (pts[0] + pts[1]) / 2 - (pts[3] + pts[2]) / 2     # bottom-edge midpoint -> top-edge midpoint
        out[int(i)] = (float(centre[0] - cx), float(centre[1] - cy), float(sides.mean()), float(up[0]), float(up[1]))
    return out


def make_marker(path, marker_id, cells_px=48):
    """8x8-cell sheet: 4x4 code + 1-cell black border + 1-cell white quiet zone."""
    m = _draw(_DICT, marker_id, 6 * cells_px)
    sheet = cv2.copyMakeBorder(m, cells_px, cells_px, cells_px, cells_px,
                               cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(path, sheet)
    return sheet


def rotate(det, deg):
    """Detections as a camera mounted at 0 deg would see them: image "up" = the vehicle's nose.
    deg is the mount rotation, clockwise seen from above (config camera.rotation_deg)."""
    if not det or deg % 360 == 0:
        return det
    c, s_ = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    out = {}
    for i, (u, v, px, du, dv) in det.items():
        out[i] = (float(c * u - s_ * v), float(s_ * u + c * v), px, float(c * du - s_ * dv), float(s_ * du + c * dv))
    return out
