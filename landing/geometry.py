"""Pixel -> metric offset to the marker, in PX4's local NED frame.

Everything here is NED (x north, y east, z down) with an FRD body, which is what
PX4 reports and accepts. The previous stack mixed ENU labels onto NED vectors and
carried the mismatch as a documented latent bug; working in one frame removes it.

Range comes from the marker's APPARENT SIZE, not from altitude:

    depth = fx * marker_size / apparent_px

so there is no altitude datum to get wrong. A flat marker's pixel size gives its depth
along the optical axis, the same for every marker on the deck plane wherever it sits in
the image; the marker centre is the ray through its pixel scaled to that depth, rotated
into NED by the vehicle attitude. Scaling the ray to the depth as if it were a slant
range put off-axis markers short by the cosine of their angle, 7 % on a 33 cm lever arm.

CAMERA FRAME, DERIVED FROM THE SDF - VERIFY ON THE FIRST FLIGHT.
mono_cam is included at pitch +1.5707 with roll and yaw zero. Gazebo's camera
sensor looks along its own +x with +y left and +z up, and the image has +u right
(= sensor -y) and +v down (= sensor -z). After the +90 deg pitch the optical axis
points along body DOWN, sensor +y stays body LEFT, sensor +z becomes body FORWARD.
Hence in FRD:   +u -> body +y (right),   +v -> body -x (backward),   axis -> +z.
run.py's `check` phase compares this against ground truth before the loop engages
and refuses to continue on a sign disagreement, because a swapped axis is exactly
the class of error the old stack absorbed into a fitted matrix and never found.
"""
import numpy as np


def quat_to_R(q):
    """3x3 rotation taking FRD body vectors to NED world, from a (w, x, y, z) quaternion."""
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - w*z),     2*(x*z + w*y)],
        [    2*(x*y + w*z), 1 - 2*(x*x + z*z),     2*(y*z - w*x)],
        [    2*(x*z - w*y),     2*(y*z + w*x), 1 - 2*(x*x + y*y)]])


def yaw_of(q):
    w, x, y, z = q
    return float(np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))


def ray_body(u, v, fx):
    """Unit FRD direction through pixel offset (u, v) from the principal point."""
    d = np.array([-v / fx, u / fx, 1.0])
    return d / np.linalg.norm(d)


def marker_offset_ned(u, v, apparent_px, q, fx, marker_size, cam_xyz):
    """Vector from the vehicle BODY ORIGIN to the marker centre, NED metres.

    Returns (north, east, down). The horizontal part is the error the loop nulls;
    `down` is the camera-independent height above the marker, useful as a check.
    """
    R = quat_to_R(q)
    depth = fx * marker_size / apparent_px            # a flat marker's pixel size gives its depth along the optical
    d = ray_body(u, v, fx)                            # axis, not its slant range: an off-axis marker placed at the
    p_cam = R @ (d / d[2] * depth)                    # slant range sat short by cos(angle), 7 % on a 33 cm lever arm
    cam_rel_body = R @ np.asarray(cam_xyz, float)     # camera position, body FRD
    return cam_rel_body + p_cam


def carrier_to_ned(along, left, yaw):
    """A carrier-frame offset (along the heading, to its LEFT) as a NED vector.

    NED is x north, y east, z DOWN: the left-hand normal of a heading psi is
    (sin psi, -cos psi), not the (-sin psi, cos psi) of an ENU frame. Getting this
    wrong mirrors every marker's lever arm - a constant offset on a straight carrier
    and a rotating one in a turn, which is how the frame check caught it.
    """
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([along * c + left * s, along * s - left * c])


def to_carrier_frame(p_ned, carrier_pos_ned, carrier_yaw):
    """NED point -> (along, left) in the carrier's frame."""
    d = np.asarray(p_ned[:2]) - np.asarray(carrier_pos_ned[:2])
    c, s = np.cos(-carrier_yaw), np.sin(-carrier_yaw)
    along = c*d[0] - s*d[1]
    east_rot = s*d[0] + c*d[1]
    return float(along), float(-east_rot)              # NED yaw is clockwise; left = -rotated east


def marker_heading_ned(u, v, up_u, up_v, q, fx):
    """Heading (NED yaw) of a deck marker's top edge, from its pixel up-vector through the attitude.

    Both edge midpoints lie on the deck plane, so each ray is scaled to the same depth
    below the camera and the horizontal difference is the marker's direction on the deck,
    exact for any tilt. The marker is taped with its top edge pointing along the carrier,
    so this IS the carrier's heading - measured by the camera, nothing received.
    """
    R = quat_to_R(q)
    top = R @ ray_body(u + up_u / 2, v + up_v / 2, fx)
    bot = R @ ray_body(u - up_u / 2, v - up_v / 2, fx)
    d = top / top[2] - bot / bot[2]                    # same depth (down = 1): a direction on the deck
    return float(np.arctan2(d[1], d[0]))


def rpy_of(q):
    """(roll, pitch, yaw) of a (w, x, y, z) quaternion."""
    w, x, y, z = q
    return (float(np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))),
            float(np.arcsin(max(-1.0, min(1.0, 2*(w*y - z*x))))),
            float(np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))))


def quat_of(roll, pitch, yaw):
    """(w, x, y, z) quaternion of roll, pitch, yaw (ZYX)."""
    cr, sr, cp, sp, cy, sy = np.cos(roll/2), np.sin(roll/2), np.cos(pitch/2), np.sin(pitch/2), np.cos(yaw/2), np.sin(yaw/2)
    return (float(cr*cp*cy + sr*sp*sy), float(sr*cp*cy - cr*sp*sy),
            float(cr*sp*cy + sr*cp*sy), float(cr*cp*sy - sr*sp*cy))


def pose_in_marker_frame(e_ned, psi_marker, yaw_vehicle):
    """The vehicle's position and yaw in the MARKER frame: origin at the aim point, x along the
    marker's top edge, z down. From the offset e (vehicle -> aim point, NED) and the marker's
    heading psi, both measured with the same attitude. This is what the autopilot's estimator
    is fed as external vision, so the markers become the positioning system indoors.
    """
    c, s = np.cos(psi_marker), np.sin(psi_marker)
    x = -e_ned[0] * c - e_ned[1] * s
    y = e_ned[0] * s - e_ned[1] * c
    yaw = (yaw_vehicle - psi_marker + np.pi) % (2 * np.pi) - np.pi
    return float(x), float(y), float(-e_ned[2]), float(yaw)
