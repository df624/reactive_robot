"""
Pure-Python behaviour logic with no ROS dependencies.
All functions are stateless except for the PID object passed into wall-follow.
"""

import math
from reactive_robot.pid import PID


CIRCLE_FIT_RMS_MAX = 0.12
CIRCLE_FIT_MIN_FRACTION = 1.0 / 3.0
CIRCLE_INTERIOR_MARGIN = 0.10
OPENING_SMOOTH_WIDTH_RAD = math.radians(11.0)
OPENING_SHOULDER_FRACTION = 0.55
CIRCLE_GAP_MARGIN_RAD = math.radians(10.0)

MAX_LINEAR_VEL = 0.35
MAX_ANGULAR_VEL = 1.20

DESIRED_WALL_DIST = 0.45
WALL_DETECT_RANGE = 1.50
FRONT_CLEAR_DIST = 0.45
WALL_KP = 1.2
WALL_KI = 0.05
WALL_KD = 0.15

APPROACH_DETECT_RANGE = 6.0
APPROACH_LINEAR_VEL = 0.25
APPROACH_HEADING_KP = 0.9

CENTRE_LINEAR_KP = 0.55
CENTRE_HEADING_KP = 0.90
CENTRE_TOLERANCE = 0.02
CENTRE_SLOW_RADIUS = 0.45
ORIENT_TOL_RAD = 0.12

_CIRCLE_FIT_CACHE_KEY = '_circle_fit'
_OPENING_INFO_CACHE_KEY = '_opening_info'


def parse_scan(ranges, angle_min, angle_increment, range_min, range_max):
    """Build a regions dict from the current laser scan only."""
    count = len(ranges)

    def safe(value):
        return value if math.isfinite(value) and range_min < value < range_max else range_max

    safe_ranges = [safe(value) for value in ranges]

    def index_for_angle(angle_deg):
        angle_rad = math.radians(angle_deg)
        return round((angle_rad - angle_min) / angle_increment) % count

    def arc_values(start_deg, end_deg):
        start_index = index_for_angle(start_deg)
        end_index = index_for_angle(end_deg)
        if start_index <= end_index:
            return safe_ranges[start_index:end_index + 1]
        return safe_ranges[start_index:] + safe_ranges[:end_index + 1]

    def arc_min(start_deg, end_deg):
        values = arc_values(start_deg, end_deg)
        return min(values) if values else range_max

    def arc_mean(start_deg, end_deg):
        values = arc_values(start_deg, end_deg)
        return sum(values) / len(values) if values else range_max

    all_valid = [value for value in safe_ranges if value < range_max * 0.99]
    scan_mean = sum(all_valid) / len(all_valid) if all_valid else range_max
    scan_var = (
        sum((value - scan_mean) ** 2 for value in all_valid) / len(all_valid)
        if len(all_valid) > 1 else 0.0
    )

    return {
        'front_min': arc_min(-25, 25),
        'front_right_min': arc_min(-65, -10),
        'front_left_min': arc_min(10, 65),
        'right_min': arc_min(-90, -25),
        'left_min': arc_min(25, 90),
        'back_min': arc_min(150, -150),
        'front_mean': arc_mean(-45, 45),
        'back_mean': arc_mean(135, -135),
        'left_mean': arc_mean(45, 135),
        'right_mean': arc_mean(-135, -45),
        'all': safe_ranges,
        'scan_mean': scan_mean,
        'scan_var': scan_var,
        '_angle_min': angle_min,
        '_angle_increment': angle_increment,
        '_range_max': range_max,
    }


def opening_info(regions):
    """Return the strongest opening direction from the current scan."""
    if _OPENING_INFO_CACHE_KEY in regions:
        info = regions[_OPENING_INFO_CACHE_KEY]
        return info['angle'], info['range']

    safe_ranges = regions['all']
    angle_min = regions['_angle_min']
    angle_increment = regions['_angle_increment']
    sample_count = len(safe_ranges)

    half_window = max(1, round((OPENING_SMOOTH_WIDTH_RAD / 2.0) / abs(angle_increment)))
    smoothed = []
    for index in range(sample_count):
        values = [
            safe_ranges[(index + offset) % sample_count]
            for offset in range(-half_window, half_window + 1)
        ]
        smoothed.append(sum(values) / len(values))

    best_index = max(range(sample_count), key=lambda index: smoothed[index])
    best_value = smoothed[best_index]
    median_value = sorted(smoothed)[sample_count // 2]
    opening_strength = max(0.0, best_value - median_value)
    shoulder_value = median_value + OPENING_SHOULDER_FRACTION * opening_strength

    left_len = 0
    while left_len < sample_count - 1:
        candidate = (best_index - left_len - 1) % sample_count
        if smoothed[candidate] < shoulder_value:
            break
        left_len += 1

    right_len = 0
    while right_len < sample_count - 1 - left_len:
        candidate = (best_index + right_len + 1) % sample_count
        if smoothed[candidate] < shoulder_value:
            break
        right_len += 1

    best_start = (best_index - left_len) % sample_count
    best_len = left_len + 1 + right_len
    detected = opening_strength > 0.0 and best_len > 1

    center_index = (best_start + (best_len - 1) / 2.0) % sample_count
    indices = [int((best_start + offset) % sample_count) for offset in range(best_len)]
    best_value = sum(safe_ranges[index] for index in indices) / len(indices)
    gap_angle = angle_min + center_index * angle_increment
    gap_angle = math.atan2(math.sin(gap_angle), math.cos(gap_angle))
    regions[_OPENING_INFO_CACHE_KEY] = {
        'angle': gap_angle,
        'range': best_value,
        'start_index': best_start,
        'length': best_len,
        'detected': detected,
    }
    return gap_angle, best_value


def _index_in_circular_run(index: int, start: int, length: int, total: int) -> bool:
    """Return True when index falls within a wrapped run on a circular scan."""
    if length <= 0:
        return False
    if length >= total:
        return True

    end = (start + length - 1) % total
    if start <= end:
        return start <= index <= end
    return index >= start or index <= end


def _quantile(sorted_values, fraction):
    """Return a linearly interpolated quantile from a sorted list."""
    if not sorted_values:
        return 0.0
    if len(sorted_values) == 1:
        return sorted_values[0]

    position = min(len(sorted_values) - 1, max(0.0, fraction * (len(sorted_values) - 1)))
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return sorted_values[lower]

    weight = position - lower
    return sorted_values[lower] * (1.0 - weight) + sorted_values[upper] * weight


def _robust_point_max_range(distances, range_max):
    """
    Build a scan-relative upper fence for circle-fit points.

    This rejects far-scene outliers based on the current non-gap scan
    distribution instead of assuming a fixed environment scale.
    """
    if not distances:
        return range_max * 0.99

    sorted_distances = sorted(distances)
    q1 = _quantile(sorted_distances, 0.25)
    q3 = _quantile(sorted_distances, 0.75)
    iqr = max(0.0, q3 - q1)
    return min(range_max * 0.99, q3 + 1.5 * iqr + 1e-6)


def _solve_3x3(matrix, vector):
    """Solve a 3x3 linear system with Gaussian elimination."""
    aug = [row[:] + [rhs] for row, rhs in zip(matrix, vector)]

    for col in range(3):
        pivot = max(range(col, 3), key=lambda row: abs(aug[row][col]))
        if abs(aug[pivot][col]) < 1e-9:
            return None
        aug[col], aug[pivot] = aug[pivot], aug[col]

        scale = aug[col][col]
        for j in range(col, 4):
            aug[col][j] /= scale

        for row in range(3):
            if row == col:
                continue
            factor = aug[row][col]
            if abs(factor) < 1e-12:
                continue
            for j in range(col, 4):
                aug[row][j] -= factor * aug[col][j]

    return [aug[row][3] for row in range(3)]


def fitted_circle(regions):
    """
    Fit the circular bowl from the current scan only.

    Returns None when the visible geometry does not look like the bowl.
    """
    if _CIRCLE_FIT_CACHE_KEY in regions:
        return regions[_CIRCLE_FIT_CACHE_KEY]

    safe_ranges = regions['all']
    angle_min = regions['_angle_min']
    angle_increment = regions['_angle_increment']
    sample_count = len(safe_ranges)
    min_fit_points = max(24, math.ceil(sample_count * CIRCLE_FIT_MIN_FRACTION))

    gap_angle, gap_value = opening_info(regions)
    gap_info = regions[_OPENING_INFO_CACHE_KEY]
    if not gap_info['detected']:
        regions[_CIRCLE_FIT_CACHE_KEY] = None
        return None

    exclude_gap = True
    excluded_start = 0
    excluded_len = 0
    if exclude_gap:
        margin_samples = max(1, round(CIRCLE_GAP_MARGIN_RAD / abs(angle_increment)))
        excluded_start = (gap_info['start_index'] - margin_samples) % sample_count
        excluded_len = min(sample_count, gap_info['length'] + 2 * margin_samples)

    candidate_distances = [
        distance
        for index, distance in enumerate(safe_ranges)
        if 0.15 < distance < regions['_range_max'] * 0.99
        and not (
            exclude_gap
            and _index_in_circular_run(index, excluded_start, excluded_len, sample_count)
        )
    ]
    point_max_range = _robust_point_max_range(candidate_distances, regions['_range_max'])

    points = []
    for index, distance in enumerate(safe_ranges):
        if not (0.15 < distance <= point_max_range):
            continue

        if exclude_gap and _index_in_circular_run(index, excluded_start, excluded_len, sample_count):
            continue

        angle = angle_min + index * angle_increment
        angle = math.atan2(math.sin(angle), math.cos(angle))

        x = distance * math.cos(angle)
        y = distance * math.sin(angle)
        points.append((x, y))

    if len(points) < min_fit_points:
        regions[_CIRCLE_FIT_CACHE_KEY] = None
        return None

    sx = sy = sxx = syy = sxy = 0.0
    sxrr = syrr = srr = 0.0
    for x, y in points:
        rr = x * x + y * y
        sx += x
        sy += y
        sxx += x * x
        syy += y * y
        sxy += x * y
        sxrr += x * rr
        syrr += y * rr
        srr += rr

    solution = _solve_3x3(
        [
            [sxx, sxy, sx],
            [sxy, syy, sy],
            [sx, sy, float(len(points))],
        ],
        [-sxrr, -syrr, -srr],
    )
    if solution is None:
        regions[_CIRCLE_FIT_CACHE_KEY] = None
        return None

    a, b, c = solution
    cx = -a / 2.0
    cy = -b / 2.0
    radius_sq = cx * cx + cy * cy - c
    if radius_sq <= 0.0:
        regions[_CIRCLE_FIT_CACHE_KEY] = None
        return None

    radius = math.sqrt(radius_sq)
    residuals = [math.hypot(x - cx, y - cy) - radius for x, y in points]
    rms = math.sqrt(sum(value * value for value in residuals) / len(residuals))

    # Reject tiny local arcs that happen to fit a circle but are too small to
    # be the bowl-like goal region.
    if radius <= DESIRED_WALL_DIST * 2.0:
        regions[_CIRCLE_FIT_CACHE_KEY] = None
        return None
    if radius <= CIRCLE_INTERIOR_MARGIN:
        regions[_CIRCLE_FIT_CACHE_KEY] = None
        return None

    # A valid bowl fit should place the robot meaningfully inside the circle,
    # not almost on the circumference or outside it.
    if math.hypot(cx, cy) >= radius - CIRCLE_INTERIOR_MARGIN:
        regions[_CIRCLE_FIT_CACHE_KEY] = None
        return None
    if rms > CIRCLE_FIT_RMS_MAX:
        regions[_CIRCLE_FIT_CACHE_KEY] = None
        return None

    fit = {
        'cx': cx,
        'cy': cy,
        'radius': radius,
        'rms': rms,
        'points': len(points),
        'gap_angle': gap_angle,
        'gap_range': gap_value,
    }
    regions[_CIRCLE_FIT_CACHE_KEY] = fit
    return fit


def inside_circle(regions) -> bool:
    """Detect the bowl by fitting a circle to the current scan."""
    return fitted_circle(regions) is not None


def is_centred(regions) -> bool:
    fit = fitted_circle(regions)
    if fit is None:
        return False
    return math.hypot(fit['cx'], fit['cy']) < CENTRE_TOLERANCE


def gap_heading_error(regions) -> float:
    """Angle from current heading to the doorway direction."""
    gap_angle, _ = opening_info(regions)
    return gap_angle


def is_oriented(regions) -> bool:
    return abs(gap_heading_error(regions)) < ORIENT_TOL_RAD


def nearest_obstacle_heading(regions):
    """Angle and distance to the nearest currently visible obstacle."""
    safe_ranges = regions['all']
    angle_min = regions['_angle_min']
    angle_increment = regions['_angle_increment']
    range_max = regions['_range_max']

    best_index = None
    best_value = range_max
    for index, value in enumerate(safe_ranges):
        # Skip walls already within wall-follow range — those are the wall the
        # robot just left, not the next target. Only approach distant walls.
        if value < best_value and WALL_DETECT_RANGE < value < APPROACH_DETECT_RANGE:
            best_value = value
            best_index = index

    if best_index is None:
        return None

    angle = angle_min + best_index * angle_increment
    angle = math.atan2(math.sin(angle), math.cos(angle))
    return angle, best_value


def layer_stop(regions, in_circle: bool):
    if not in_circle:
        return None
    if not is_centred(regions):
        return None
    if not is_oriented(regions):
        return None
    return (0.0, 0.0, 'STOP')


def layer_orient(regions, in_circle: bool):
    if not in_circle:
        return None
    if not is_centred(regions):
        return None
    error = gap_heading_error(regions)
    if abs(error) < ORIENT_TOL_RAD:
        return None
    angular = math.copysign(min(MAX_ANGULAR_VEL, 0.4 + 0.5 * abs(error)), error)
    return (0.0, angular, 'ORIENT')


def layer_seek_centre(regions, in_circle: bool):
    if not in_circle:
        return None
    fit = fitted_circle(regions)
    if fit is None:
        return None

    cx = fit['cx']
    cy = fit['cy']
    dist = math.hypot(cx, cy)
    if dist < CENTRE_TOLERANCE:
        return None

    heading_error = math.atan2(cy, cx)
    angular_limit = MAX_ANGULAR_VEL * 0.6
    linear_limit = MAX_LINEAR_VEL * 0.35
    if dist < CENTRE_SLOW_RADIUS:
        # Slow down the final approach so the robot settles closer to the
        # fitted bowl centre instead of stopping while still visibly offset.
        settle_scale = max(0.15, dist / CENTRE_SLOW_RADIUS)
        angular_limit *= settle_scale
        linear_limit *= settle_scale

    angular = max(
        -angular_limit,
        min(angular_limit, CENTRE_HEADING_KP * heading_error),
    )

    if abs(heading_error) > 1.0:
        linear = 0.0
    else:
        linear = max(
            -linear_limit,
            min(linear_limit, CENTRE_LINEAR_KP * cx),
        )

    return (linear, angular, 'SEEK_CENTRE')


def layer_wall_follow(regions, in_circle: bool, wall_pid: PID, dt: float):
    if in_circle:
        wall_pid.reset()
        return None
    right_dist = regions['right_min']
    front_dist = regions['front_min']
    front_right = regions['front_right_min']
    if front_dist < FRONT_CLEAR_DIST:
        return (0.0, MAX_ANGULAR_VEL * 0.8, 'WALL_FOLLOW:TURN_LEFT')
    if right_dist > WALL_DETECT_RANGE:
        if front_right < WALL_DETECT_RANGE * 1.6:
            return (
                MAX_LINEAR_VEL * 0.55,
                -MAX_ANGULAR_VEL * 0.25,
                'WALL_FOLLOW:SEARCH_RIGHT',
            )
        return None
    error = right_dist - DESIRED_WALL_DIST
    angular = -wall_pid.compute(error, dt)
    linear = MAX_LINEAR_VEL * min(1.0, front_dist / (FRONT_CLEAR_DIST * 2.0))
    return (linear, angular, 'WALL_FOLLOW')


def layer_approach_wall(regions, in_circle: bool):
    if in_circle:
        return None
    if regions['right_min'] <= WALL_DETECT_RANGE:
        return None

    target = nearest_obstacle_heading(regions)
    if target is None:
        return None

    heading_error, distance = target

    if distance < FRONT_CLEAR_DIST and abs(heading_error) > 0.2:
        angular = math.copysign(MAX_ANGULAR_VEL * 0.6, heading_error)
        return (0.0, angular, 'APPROACH_WALL:TURN')

    angular = max(
        -MAX_ANGULAR_VEL * 0.8,
        min(MAX_ANGULAR_VEL * 0.8, APPROACH_HEADING_KP * heading_error),
    )

    linear_scale = max(0.2, 1.0 - min(abs(heading_error), math.pi) / math.pi)
    linear = APPROACH_LINEAR_VEL * linear_scale
    return (linear, angular, 'APPROACH_WALL')


def layer_wander(regions, dt: float):
    del dt
    if regions['front_min'] < FRONT_CLEAR_DIST:
        return (0.0, MAX_ANGULAR_VEL * 0.6, 'WANDER:TURN')
    # Use a gentle deterministic arc so the fallback behaviour actively sweeps
    # the open space instead of relying on a perfectly straight line to find a wall.
    arc_sign = 1.0 if regions['left_mean'] >= regions['right_mean'] else -1.0
    return (MAX_LINEAR_VEL * 0.7, arc_sign * 0.15, 'WANDER:ARC')
