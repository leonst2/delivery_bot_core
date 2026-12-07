"""Marker conversions for the debug visualization (delivery_bot_core#6). Pure functions, no rclpy.

Every function returns a visualization_msgs/MarkerArray whose first marker is DELETEALL, so an array always replaces
the previous one completely (a track that disappeared doesn't linger). Marker ids are derived from the input
(track ids, fixed slots), never from counters, so the same input gives the same output.
"""

import math

from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

# Same values as delivery_bot_collision::FootprintParams and delivery_bot_geometry::PrimitiveParams::wheelbase;
# test_markers.py checks them against the installed C++ headers.
FOOTPRINT_DEFAULTS = {'x_min': -0.085, 'x_max': 0.575, 'y_min': -0.27, 'y_max': 0.27, 'padding': 0.05}
WHEELBASE_DEFAULT = 0.49  # m

ARC_LENGTH = 1.5  # m, length of the drawn drive-command arc
ARC_POINTS = 31
ELLIPSE_POINTS = 33
ELLIPSE_SIGMA = 2.0
TEXT_HEIGHT = 0.9  # m above base_link for status text
COLLISION_LIFETIME = 3.0  # s

# Grid-step state colours (r, g, b), by state constant of delivery_bot_interfaces/GridStepState.
STATE_COLOURS = {
    0: (0.7, 0.7, 0.7),  # IDLE
    1: (1.0, 0.8, 0.0),  # HALT
    2: (0.3, 0.7, 1.0),  # PERCEIVE
    3: (0.3, 0.7, 1.0),  # UPDATE_MAP
    4: (0.6, 0.4, 1.0),  # PLAN
    5: (1.0, 0.5, 0.0),  # YIELD
    6: (0.2, 0.9, 0.3),  # MOVE_ONE_STEP
    7: (0.2, 0.9, 0.3),  # DONE
    8: (1.0, 0.2, 0.2),  # FAILED
}
UNKNOWN_STATE_COLOUR = (1.0, 1.0, 1.0)


def colour(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def point(x, y, z=0.0):
    return Point(x=float(x), y=float(y), z=float(z))


def yaw_quaternion(yaw):
    return Quaternion(z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def latest(header, frame_id=None):
    """A copy of `header` with stamp 0: RViz then uses the newest transform instead of the one at the stamp.

    For status markers whose stamp is old by design (a latched grid-step state, a collision event): looked up at their
    stamp they fall out of the TF buffer and RViz reports an error instead of drawing them.
    """
    return type(header)(stamp=Time(), frame_id=header.frame_id if frame_id is None else frame_id)


def _delete_all(header):
    marker = Marker(header=header, action=Marker.DELETEALL)
    return marker


def _marker(header, ns, marker_id, marker_type, rgba, scale=(1.0, 1.0, 1.0)):
    marker = Marker(header=header, ns=ns, id=int(marker_id), type=marker_type, action=Marker.ADD)
    marker.pose = Pose(orientation=Quaternion(w=1.0))
    marker.scale = Vector3(x=float(scale[0]), y=float(scale[1]), z=float(scale[2]))
    marker.color = colour(*rgba)
    # RViz transforms a marker once, when it arrives, unless it is frame-locked. Locked, the latched footprint and
    # status text follow base_link, and a marker that arrived before its transform existed is drawn once it does.
    marker.frame_locked = True
    return marker


def _array(header, markers):
    return MarkerArray(markers=[_delete_all(header), *markers])


def covariance_ellipse(cxx, cxy, cyy, sigma=ELLIPSE_SIGMA, points=ELLIPSE_POINTS):
    """Closed outline (list of (x, y) offsets) of the sigma ellipse of a 2x2 covariance. Empty if not positive."""
    trace = cxx + cyy
    det = cxx * cyy - cxy * cxy
    if not (math.isfinite(trace) and math.isfinite(det)) or trace <= 0.0 or det < 0.0:
        return []
    root = math.sqrt(max(trace * trace / 4.0 - det, 0.0))
    major = trace / 2.0 + root
    minor = max(trace / 2.0 - root, 0.0)
    angle = 0.5 * math.atan2(2.0 * cxy, cxx - cyy)
    a, b = sigma * math.sqrt(major), sigma * math.sqrt(minor)
    c, s = math.cos(angle), math.sin(angle)
    outline = []
    for i in range(points):
        t = 2.0 * math.pi * i / (points - 1)
        x, y = a * math.cos(t), b * math.sin(t)
        outline.append((c * x - s * y, s * x + c * y))
    return outline


def tracked_obstacles(msg, ns='tracks', rgba=(1.0, 0.45, 0.1), outline_only=False):
    """TrackedObstacleArray -> cylinders, velocity arrows, predictions, 2-sigma ellipses and labels.

    outline_only draws only a thin ring per object (used for the ground truth, so it doesn't hide the tracks).
    """
    header = msg.header
    markers = []
    for obstacle in msg.obstacles:
        base = int(obstacle.id) * 8
        p = obstacle.position
        radius = max(float(obstacle.radius), 0.05)
        if outline_only:
            ring = _marker(header, ns, base, Marker.LINE_STRIP, (*rgba, 0.9), (0.03, 0.0, 0.0))
            ring.points = [point(p.x + radius * math.cos(2 * math.pi * i / 32),
                                 p.y + radius * math.sin(2 * math.pi * i / 32), 0.05) for i in range(33)]
            markers.append(ring)
            continue

        body = _marker(header, ns, base, Marker.CYLINDER, (*rgba, 0.6), (2 * radius, 2 * radius, 1.2))
        body.pose.position = point(p.x, p.y, 0.6)
        markers.append(body)

        v = obstacle.velocity
        speed = math.hypot(v.x, v.y)
        if speed > 1e-3:
            arrow = _marker(header, ns, base + 1, Marker.ARROW, (1.0, 1.0, 0.0), (0.06, 0.12, 0.15))
            arrow.points = [point(p.x, p.y, 1.3), point(p.x + v.x, p.y + v.y, 1.3)]
            markers.append(arrow)

        q = obstacle.predicted_position
        if obstacle.prediction_horizon > 0.0:
            line = _marker(header, ns, base + 2, Marker.LINE_LIST, (*rgba, 0.8), (0.03, 0.0, 0.0))
            line.points = [point(p.x, p.y, 0.05), point(q.x, q.y, 0.05)]
            markers.append(line)
            ghost = _marker(header, ns, base + 3, Marker.CYLINDER, (*rgba, 0.2), (2 * radius, 2 * radius, 1.2))
            ghost.pose.position = point(q.x, q.y, 0.6)
            markers.append(ghost)

        cov = obstacle.position_covariance
        outline = covariance_ellipse(cov[0], cov[1], cov[3])
        if outline:
            ellipse = _marker(header, ns, base + 4, Marker.LINE_STRIP, (*rgba, 1.0), (0.02, 0.0, 0.0))
            ellipse.points = [point(p.x + dx, p.y + dy, 0.03) for dx, dy in outline]
            markers.append(ellipse)

        label = _marker(header, ns, base + 5, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0), (0.0, 0.0, 0.25))
        label.pose.position = point(p.x, p.y, 1.6)
        label.text = f'#{obstacle.id} {speed:.1f} m/s {obstacle.age:.0f} s'
        markers.append(label)
    return _array(header, markers)


def grid_step(msg, base_frame='base_link'):
    """GridStepState -> status text above the robot and the goal arrow."""
    rgba = STATE_COLOURS.get(int(msg.state), UNKNOWN_STATE_COLOUR)
    text_header = latest(msg.header, base_frame)
    text = _marker(text_header, 'grid_step', 0, Marker.TEXT_VIEW_FACING, rgba, (0.0, 0.0, 0.16))
    text.pose.position = point(0.25, 0.0, TEXT_HEIGHT)
    name = msg.state_name or f'state {msg.state}'
    text.text = f'{name} | step {msg.step_index} | replans {msg.replans} | yields {msg.yields}'
    if msg.detail:
        text.text += f'\n{msg.detail}'
    markers = [text]
    goal = msg.goal
    if goal.header.frame_id:
        arrow = _marker(latest(goal.header), 'grid_step', 1, Marker.ARROW, rgba, (0.8, 0.12, 0.12))
        arrow.pose = goal.pose
        markers.append(arrow)
    return _array(text_header, markers)


def footprint(header, x_min, x_max, y_min, y_max, padding):
    """The footprint rectangle and its padded outline in base_link (z slightly above the ground)."""
    def outline(grow):
        corners = [(x_min - grow, y_min - grow), (x_max + grow, y_min - grow),
                   (x_max + grow, y_max + grow), (x_min - grow, y_max + grow)]
        return [point(x, y, 0.02) for x, y in [*corners, corners[0]]]

    body = _marker(header, 'footprint', 0, Marker.LINE_STRIP, (0.2, 0.8, 1.0), (0.025, 0.0, 0.0))
    body.points = outline(0.0)
    padded = _marker(header, 'footprint', 1, Marker.LINE_STRIP, (0.2, 0.8, 1.0, 0.5), (0.012, 0.0, 0.0))
    padded.points = outline(padding)
    return _array(header, [body, padded])


def drive_arc(steering_angle, wheelbase, length=ARC_LENGTH, points=ARC_POINTS, reverse=False):
    """Points (x, y) of the bicycle-model arc from the rear-axle centre for a steering angle (+ left)."""
    curvature = math.tan(steering_angle) / wheelbase
    sign = -1.0 if reverse else 1.0
    out = []
    for i in range(points):
        s = sign * length * i / (points - 1)
        if abs(curvature) < 1e-9:
            out.append((s, 0.0))
        else:
            out.append((math.sin(curvature * s) / curvature, (1.0 - math.cos(curvature * s)) / curvature))
    return out


def drive_command(msg, wheelbase, base_frame='base_link'):
    """AckermannCommand -> the commanded arc ahead (or behind when reversing) and the speed as text."""
    header = type(msg.header)(stamp=msg.header.stamp, frame_id=msg.header.frame_id or base_frame)
    reverse = msg.speed < 0.0
    rgba = (1.0, 0.3, 0.8) if reverse else (0.3, 1.0, 0.8)
    arc = _marker(header, 'drive_cmd', 0, Marker.LINE_STRIP, rgba, (0.03, 0.0, 0.0))
    arc.points = [point(x, y, 0.04) for x, y in drive_arc(msg.steering_angle, wheelbase, reverse=reverse)]
    text = _marker(header, 'drive_cmd', 1, Marker.TEXT_VIEW_FACING, rgba, (0.0, 0.0, 0.15))
    text.pose.position = point(0.25, 0.0, TEXT_HEIGHT - 0.25)
    text.text = f'{msg.speed:+.2f} m/s | {math.degrees(msg.steering_angle):+.1f} deg'
    return _array(header, [arc, text])


def imu(msg, base_frame='base_link'):
    """Imu -> specific-force arrow (0.1 m per m/s^2) and angular-velocity arrow (0.5 m per rad/s) at base_link."""
    header = type(msg.header)(stamp=msg.header.stamp, frame_id=msg.header.frame_id or base_frame)
    origin = (0.25, 0.0, 0.6)
    a, w = msg.linear_acceleration, msg.angular_velocity
    force = _marker(header, 'imu', 0, Marker.ARROW, (1.0, 0.6, 0.1), (0.02, 0.04, 0.05))
    force.points = [point(*origin), point(origin[0] + 0.1 * a.x, origin[1] + 0.1 * a.y, origin[2] + 0.1 * a.z)]
    rate = _marker(header, 'imu', 1, Marker.ARROW, (0.6, 0.3, 1.0), (0.02, 0.04, 0.05))
    rate.points = [point(*origin), point(origin[0] + 0.5 * w.x, origin[1] + 0.5 * w.y, origin[2] + 0.5 * w.z)]
    return _array(header, [force, rate])


def collision(msg, base_frame='base_link'):
    """CollisionEvent -> red text above the robot for COLLISION_LIFETIME seconds (the event has no position)."""
    header = latest(msg.header, base_frame)
    text = _marker(header, 'collision', 0, Marker.TEXT_VIEW_FACING, (1.0, 0.15, 0.15), (0.0, 0.0, 0.25))
    text.pose.position = point(0.25, 0.0, TEXT_HEIGHT + 0.3)
    text.text = f'hit {msg.other_object or "?"} with {msg.robot_link or "?"} ({msg.impulse:.1f} N s)'
    text.lifetime = Duration(sec=int(COLLISION_LIFETIME))
    return _array(header, [text])


def pose_covariance(msg, yaw_line=1.0):
    """PoseWithCovarianceStamped -> the 2-sigma x/y ellipse and the 2-sigma yaw spread as two lines.

    Only the planar part of the 6x6 covariance (x, y, yaw): localization marks z, roll and pitch as unknown with a huge
    variance, which RViz's own covariance display draws as an ellipsoid hundreds of metres across.
    """
    header = msg.header
    pose = msg.pose.pose
    cov = msg.pose.covariance
    p = pose.position
    q = pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    markers = []
    outline = covariance_ellipse(cov[0], cov[1], cov[7])
    if outline:
        ellipse = _marker(header, 'pose_covariance', 0, Marker.LINE_STRIP, (1.0, 0.1, 1.0), (0.03, 0.0, 0.0))
        ellipse.points = [point(p.x + dx, p.y + dy, 0.05) for dx, dy in outline]
        markers.append(ellipse)
    yaw_var = cov[35]
    if math.isfinite(yaw_var) and yaw_var > 0.0:
        spread = min(ELLIPSE_SIGMA * math.sqrt(yaw_var), math.pi)
        wedge = _marker(header, 'pose_covariance', 1, Marker.LINE_LIST, (1.0, 1.0, 0.5), (0.02, 0.0, 0.0))
        for side in (-1.0, 1.0):
            angle = yaw + side * spread
            wedge.points += [point(p.x, p.y, 0.05),
                             point(p.x + yaw_line * math.cos(angle), p.y + yaw_line * math.sin(angle), 0.05)]
        markers.append(wedge)
    return _array(header, markers)
