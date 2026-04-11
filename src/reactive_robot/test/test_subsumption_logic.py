"""Tests for pure behaviour logic in behaviors.py."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import reactive_robot.behaviors as B
from reactive_robot.pid import PID

TEST_BOWL_RADIUS = 1.35


def make_regions(front_mean=5.0, back_mean=5.0, left_mean=5.0, right_mean=5.0,
                 front_min=5.0, front_right_min=5.0, front_left_min=5.0,
                 right_min=5.0, left_min=5.0, back_min=5.0,
                 scan_mean=5.0, scan_var=3.0, n=360, all_ranges=None):
    range_max = 12.0
    safe_ranges = all_ranges if all_ranges is not None else [scan_mean] * n
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / n
    return {
        'front_mean': front_mean,
        'back_mean': back_mean,
        'left_mean': left_mean,
        'right_mean': right_mean,
        'front_min': front_min,
        'front_right_min': front_right_min,
        'front_left_min': front_left_min,
        'right_min': right_min,
        'left_min': left_min,
        'back_min': back_min,
        'scan_mean': scan_mean,
        'scan_var': scan_var,
        'all': safe_ranges,
        '_angle_min': angle_min,
        '_angle_increment': angle_inc,
        '_range_max': range_max,
    }


def make_open_circle_ranges(center_x=0.0, center_y=0.0, radius=None,
                            gap_angle=0.0, gap_width_deg=60.0, n=360,
                            far=6.0, gap_fill_range=None):
    if radius is None:
        radius = TEST_BOWL_RADIUS

    gap_width = math.radians(gap_width_deg)
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / n
    ranges = []

    for idx in range(n):
        theta = angle_min + idx * angle_inc
        dx = math.cos(theta)
        dy = math.sin(theta)
        dot = center_x * dx + center_y * dy
        disc = dot * dot - (center_x * center_x + center_y * center_y - radius * radius)
        if disc <= 0.0:
            ranges.append(far)
            continue

        t = dot + math.sqrt(disc)
        if t <= 0.0:
            ranges.append(far)
            continue

        px = t * dx
        py = t * dy
        wall_angle = math.atan2(py - center_y, px - center_x)
        wall_err = math.atan2(math.sin(wall_angle - gap_angle), math.cos(wall_angle - gap_angle))
        if abs(wall_err) < gap_width / 2.0:
            ranges.append(far if gap_fill_range is None else gap_fill_range)
        else:
            ranges.append(t)

    return ranges


def test_pid_proportional():
    pid = PID(kp=2.0, ki=0.0, kd=0.0)
    assert abs(pid.compute(1.5, 0.1) - 3.0) < 1e-9


def test_parse_scan_uniform():
    n = 360
    ranges = [3.0] * n
    result = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert abs(result['scan_mean'] - 3.0) < 0.01
    assert result['scan_var'] < 0.01


def test_parse_scan_right_wall():
    n = 360
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / n
    ranges = [10.0] * n
    right_idx = round((-math.pi / 2.0 - angle_min) / angle_inc) % n
    for idx in range(right_idx - 15, right_idx + 15):
        ranges[idx % n] = 0.30
    result = B.parse_scan(ranges, angle_min, angle_inc, 0.12, 12.0)
    assert result['right_min'] < 0.5
    assert result['front_min'] > 5.0


def test_not_inside_circle_closed_ring_without_opening():
    n = 360
    ranges = make_open_circle_ranges(gap_angle=0.0, gap_width_deg=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert not B.inside_circle(regions)


def test_inside_circle_open_bowl_detected():
    n = 360
    ranges = make_open_circle_ranges(gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert B.inside_circle(regions)


def test_inside_circle_open_bowl_detected_across_scan_resolutions():
    for n in (180, 720):
        ranges = make_open_circle_ranges(gap_angle=0.0, n=n)
        regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
        assert B.inside_circle(regions)


def test_gap_detected_without_absolute_open_distance_threshold():
    for n in (180, 360, 720):
        ranges = make_open_circle_ranges(gap_angle=0.0, far=1.95, n=n)
        regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
        angle, _ = B.opening_info(regions)
        assert regions[B._OPENING_INFO_CACHE_KEY]['detected']
        assert abs(angle) < 0.12


def test_inside_circle_detected_beyond_old_fixed_point_range():
    n = 360
    ranges = make_open_circle_ranges(radius=3.8, gap_angle=0.0, far=9.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    fit = B.fitted_circle(regions)
    assert fit is not None
    assert abs(fit['radius'] - 3.8) < 0.05


def test_inside_circle_ignores_obstacle_visible_through_gap():
    n = 360
    ranges = make_open_circle_ranges(
        gap_angle=0.0,
        gap_width_deg=100.0,
        gap_fill_range=2.6,
        n=n,
    )
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    fit = B.fitted_circle(regions)
    assert fit is not None
    assert math.hypot(fit['cx'], fit['cy']) < 0.02


def test_not_inside_circle_corridor():
    regions = make_regions(front_mean=8.0, back_mean=8.0,
                           left_mean=8.0, right_mean=0.35,
                           scan_mean=7.0, scan_var=20.0)
    assert not B.inside_circle(regions)


def test_not_inside_circle_when_only_barely_inside_fitted_circle():
    n = 360
    ranges = make_open_circle_ranges(center_x=1.30, center_y=0.0, gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert not B.inside_circle(regions)


def test_not_inside_circle_for_tiny_local_arc():
    n = 360
    ranges = make_open_circle_ranges(radius=0.74, gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert not B.inside_circle(regions)


def test_centred_when_symmetric():
    n = 360
    ranges = make_open_circle_ranges(gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert B.is_centred(regions)


def test_not_centred_y_imbalance():
    n = 360
    ranges = make_open_circle_ranges(center_x=0.25, center_y=0.35, gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert not B.is_centred(regions)


def test_not_centred_small_visible_offset():
    n = 360
    ranges = make_open_circle_ranges(center_x=0.05, center_y=0.0, gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert not B.is_centred(regions)


def test_gap_heading_error_detects_front_gap():
    n = 360
    ranges = make_open_circle_ranges(gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert abs(B.gap_heading_error(regions)) < 0.1


def test_gap_heading_error_detects_right_gap():
    n = 360
    ranges = make_open_circle_ranges(gap_angle=-math.pi / 2.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    error = B.gap_heading_error(regions)
    assert -math.pi / 2.0 - 0.15 < error < -math.pi / 2.0 + 0.15


def test_orient_turns_toward_gap():
    n = 360
    ranges = make_open_circle_ranges(gap_angle=math.radians(90.0), n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    linear, angular, name = B.layer_orient(regions, True)
    assert linear == 0.0
    assert angular > 0.0
    assert name == 'ORIENT'


def test_wander_moves_forward():
    regions = make_regions(front_min=5.0)
    linear, angular, name = B.layer_wander(regions, dt=0.05)
    assert linear > 0.0
    assert angular > 0.0
    assert name == 'WANDER:ARC'


def test_wander_turns_on_obstacle():
    regions = make_regions(front_min=0.2)
    linear, angular, name = B.layer_wander(regions, dt=0.05)
    assert linear == 0.0
    assert angular > 0.0
    assert name == 'WANDER:TURN'


def test_wander_curves_toward_more_open_right_side():
    regions = make_regions(front_min=5.0, left_mean=2.0, right_mean=6.0)
    linear, angular, name = B.layer_wander(regions, dt=0.05)
    assert linear > 0.0
    assert angular < 0.0
    assert name == 'WANDER:ARC'


def test_wall_follow_none_when_no_right_wall():
    pid = PID(kp=B.WALL_KP, ki=B.WALL_KI, kd=B.WALL_KD)
    regions = make_regions(right_min=5.0, front_min=5.0)
    assert B.layer_wall_follow(regions, False, pid, 0.05) is None


def test_wall_follow_turns_left_on_front_obstacle():
    pid = PID(kp=B.WALL_KP, ki=B.WALL_KI, kd=B.WALL_KD)
    regions = make_regions(right_min=0.35, front_min=0.2)
    linear, angular, name = B.layer_wall_follow(regions, False, pid, 0.05)
    assert linear == 0.0
    assert angular > 0.0
    assert name == 'WALL_FOLLOW:TURN_LEFT'


def test_wall_follow_resets_pid_inside_circle():
    pid = PID(kp=B.WALL_KP, ki=B.WALL_KI, kd=B.WALL_KD)
    pid.compute(1.0, 0.1)
    regions = make_regions(right_min=0.35, front_min=3.0)
    assert B.layer_wall_follow(regions, True, pid, 0.05) is None
    assert pid.compute(0.0, 0.1) == 0.0


def test_wall_follow_searches_right_on_convex_corner():
    pid = PID(kp=B.WALL_KP, ki=B.WALL_KI, kd=B.WALL_KD)
    regions = make_regions(
        right_min=2.4,
        front_min=1.2,
        front_right_min=1.1,
    )
    linear, angular, name = B.layer_wall_follow(regions, False, pid, 0.05)
    assert linear > 0.0
    assert angular < 0.0
    assert name == 'WALL_FOLLOW:SEARCH_RIGHT'


def test_approach_wall_none_when_no_obstacle_visible():
    regions = make_regions(scan_mean=10.0, scan_var=0.0, all_ranges=[10.0] * 360)
    assert B.layer_approach_wall(regions, False) is None


def test_approach_wall_turns_toward_visible_left_obstacle():
    ranges = [10.0] * 360
    for idx in range(250, 261):
        ranges[idx] = 2.2
    regions = make_regions(
        right_min=5.0,
        front_min=5.0,
        scan_mean=8.0,
        scan_var=3.0,
        all_ranges=ranges,
    )
    linear, angular, name = B.layer_approach_wall(regions, False)
    assert linear >= 0.0
    assert angular > 0.0
    assert name.startswith('APPROACH_WALL')


def test_approach_wall_handles_front_obstacle():
    ranges = [10.0] * 360
    for idx in range(175, 186):
        ranges[idx] = 2.0
    regions = make_regions(
        right_min=5.0,
        front_min=2.0,
        scan_mean=8.0,
        scan_var=3.0,
        all_ranges=ranges,
    )
    linear, angular, name = B.layer_approach_wall(regions, False)
    assert linear >= 0.0
    assert abs(angular) < B.MAX_ANGULAR_VEL
    assert name == 'APPROACH_WALL'


def test_seek_centre_forward_when_more_room_ahead():
    n = 360
    ranges = make_open_circle_ranges(center_x=0.35, center_y=0.05, gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    linear, angular, name = B.layer_seek_centre(regions, True)
    assert linear > 0.0
    assert name == 'SEEK_CENTRE'
    assert abs(angular) < 0.3


def test_seek_centre_turns_when_offset_sideways():
    n = 360
    ranges = make_open_circle_ranges(center_x=0.15, center_y=0.40, gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    linear, angular, name = B.layer_seek_centre(regions, True)
    assert linear >= 0.0
    assert angular > 0.0
    assert name == 'SEEK_CENTRE'


def test_seek_centre_slows_down_near_middle():
    n = 360
    far_ranges = make_open_circle_ranges(center_x=0.22, center_y=0.0, gap_angle=0.0, n=n)
    near_ranges = make_open_circle_ranges(center_x=0.09, center_y=0.0, gap_angle=0.0, n=n)
    far_regions = B.parse_scan(far_ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    near_regions = B.parse_scan(near_ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)

    far_linear, _, _ = B.layer_seek_centre(far_regions, True)
    near_linear, _, _ = B.layer_seek_centre(near_regions, True)

    assert abs(near_linear) < abs(far_linear)


def test_stop_fires_when_centred_and_oriented():
    n = 360
    ranges = make_open_circle_ranges(gap_angle=0.0, n=n)
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert B.layer_stop(regions, B.inside_circle(regions)) == (0.0, 0.0, 'STOP')


def test_stop_fires_for_small_realistic_goal_offset():
    n = 360
    ranges = make_open_circle_ranges(
        center_x=0.015,
        center_y=0.01,
        gap_angle=0.09,
        n=n,
    )
    regions = B.parse_scan(ranges, -math.pi, 2.0 * math.pi / n, 0.12, 12.0)
    assert B.layer_stop(regions, B.inside_circle(regions)) == (0.0, 0.0, 'STOP')


if __name__ == '__main__':
    tests = [
        test_pid_proportional,
        test_parse_scan_uniform,
        test_parse_scan_right_wall,
        test_not_inside_circle_closed_ring_without_opening,
        test_inside_circle_open_bowl_detected,
        test_inside_circle_open_bowl_detected_across_scan_resolutions,
        test_gap_detected_without_absolute_open_distance_threshold,
        test_inside_circle_detected_beyond_old_fixed_point_range,
        test_inside_circle_ignores_obstacle_visible_through_gap,
        test_not_inside_circle_corridor,
        test_not_inside_circle_when_only_barely_inside_fitted_circle,
        test_not_inside_circle_for_tiny_local_arc,
        test_centred_when_symmetric,
        test_not_centred_y_imbalance,
        test_not_centred_small_visible_offset,
        test_gap_heading_error_detects_front_gap,
        test_gap_heading_error_detects_right_gap,
        test_orient_turns_toward_gap,
        test_wander_moves_forward,
        test_wander_turns_on_obstacle,
        test_wander_curves_toward_more_open_right_side,
        test_wall_follow_none_when_no_right_wall,
        test_wall_follow_turns_left_on_front_obstacle,
        test_wall_follow_resets_pid_inside_circle,
        test_wall_follow_searches_right_on_convex_corner,
        test_approach_wall_none_when_no_obstacle_visible,
        test_approach_wall_turns_toward_visible_left_obstacle,
        test_approach_wall_handles_front_obstacle,
        test_seek_centre_forward_when_more_room_ahead,
        test_seek_centre_turns_when_offset_sideways,
        test_seek_centre_slows_down_near_middle,
        test_stop_fires_when_centred_and_oriented,
        test_stop_fires_for_small_realistic_goal_offset,
    ]
    passed = 0
    for test in tests:
        try:
            test()
            print(f'  PASS  {test.__name__}')
            passed += 1
        except AssertionError as exc:
            print(f'  FAIL  {test.__name__}: {exc}')
        except Exception as exc:
            import traceback
            print(f'  ERROR {test.__name__}: {exc}')
            traceback.print_exc()
    print(f'\n{passed}/{len(tests)} tests passed')
    sys.exit(0 if passed == len(tests) else 1)
