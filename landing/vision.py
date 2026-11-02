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
import os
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


_HALF = os.environ.get('DETECT_HALF', '0') == '1'   # search a half-size frame, refine corners at full size:
_SUBPIX = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.03)   # about three times cheaper per frame;
                                                    # a marker needs ~36 px instead of ~18 to be found at all


def _detect_half(gray):
    """Find markers on a pyrDown'd frame, then put the corners back on the full one."""
    corners, ids, _ = _detect(cv2.pyrDown(gray))
    if ids is None:
        return corners, ids
    full = []
    side = lambda q: np.linalg.norm(np.roll(q.reshape(4, 2), -1, axis=0) - q.reshape(4, 2), axis=1).mean()
    for c, i in zip(corners, ids.flatten()):
        c2 = (c * 2.0).astype(np.float32)                   # 4 corners in full-frame coordinates
        if side(c2) < 60:
            # Near its floor the half-size search puts the quad a cell or two too wide on some
            # frames, and refinement cannot recover from a start that far out (measured on the
            # vehicle, 2026-11-02). A small marker is re-detected at full resolution in a window
            # round it: a tenth of a millisecond, and the quad the full-frame search would give.
            cx, cy = (int(v) for v in c2.reshape(4, 2).mean(axis=0)); r = int(max(40, 1.5 * side(c2)))
            x0, y0 = max(0, cx - r), max(0, cy - r)
            wc, wi, _ = _detect(gray[y0:cy + r, x0:cx + r])
            if wi is not None and i in wi.flatten():
                full.append(wc[list(wi.flatten()).index(i)] + np.array([x0, y0], np.float32)); continue
        r = cv2.cornerSubPix(gray, c2.copy().reshape(-1, 1, 2), (5, 5), (-1, -1), _SUBPIX).reshape(1, 4, 2)
        full.append(r if abs(side(r) - side(c2)) <= 0.1 * side(c2) else c2.reshape(1, 4, 2))
    return full, ids


def detect_all(gray, cx, cy):
    corners, ids = _detect_half(gray) if _HALF else _detect(gray)[:2]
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
