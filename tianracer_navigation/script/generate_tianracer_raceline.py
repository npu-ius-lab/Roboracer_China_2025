#!/usr/bin/env python3

import argparse
import csv
import math
import os
import sys

import cv2
import numpy as np
import yaml
from scipy.signal import savgol_filter
from scipy.interpolate import splprep, splev

if "bool" not in np.__dict__:
    np.bool = bool

from skimage.morphology import skeletonize


DEFAULT_MAP_YAML = (
    "/home/ros/ROS/F1tenth_2025/src/Roboracer_China_2025-master/"
    "tianracer_gazebo/maps/tianracer_racetrack.yaml"
)
DEFAULT_OUTPUT = (
    "/home/ros/ROS/F1tenth_2025/src/Roboracer_China_2025-master/"
    "tianracer_navigation/racelines/tianracer_racetrack_raceline.csv"
)
DEFAULT_CENTERLINE = (
    "/home/ros/ROS/F1tenth_2025/src/Roboracer_China_2025-master/"
    "tianracer_navigation/racelines/tianracer_racetrack_centerline.csv"
)
DEFAULT_TRACKING_LINE = (
    "/home/ros/ROS/F1tenth_2025/src/Roboracer_China_2025-master/"
    "tianracer_navigation/racelines/tianracer_racetrack_tracking_line.csv"
)
RACE_STACK_GB_SRC = "/home/ros/ROS/F1tenth_2025/src/race_stack/planner/gb_optimizer/src"
RACE_STACK_GB_CONFIG = "/home/ros/ROS/F1tenth_2025/src/race_stack/stack_master/config/gb_optimizer"


TIANRACER_PARAMS_TEMPLATE = """# Auto-generated for TianRacer Gazebo raceline optimization.
# Geometry and actuator limits are matched to tianracer_control.launch / tianracer.xacro.
[GENERAL_OPTIONS]
ggv_file="ggv.csv"
ax_max_machines_file="ax_max_machines.csv"
stepsize_opts={{"stepsize_prep": 0.05,
               "stepsize_reg": 0.2,
               "stepsize_interp_after_opt": 0.1}}
reg_smooth_opts={{"k_reg": 3,
                 "s_reg": 1}}
curv_calc_opts = {{"d_preview_curv": 2.0,
                  "d_review_curv": 2.0,
                  "d_preview_head": 1.0,
                  "d_review_head": 1.0}}
veh_params = {{"v_max":{v_max:.6f},
              "length": {length:.6f},
              "width": {width:.6f},
              "mass": {mass:.6f},
              "dragcoeff": 0.0136,
              "curvlim": {curvlim:.6f},
              "g": 9.81}}
vel_calc_opts = {{"dyn_model_exp": 1.0,
                 "vel_profile_conv_filt_window": null}}

[OPTIMIZATION_OPTIONS]
optim_opts_shortest_path={{"width_opt": {width_opt:.6f}}}
optim_opts_mincurv={{"width_opt": {width_opt:.6f},
                    "iqp_iters_min": 5,
                    "iqp_curverror_allowed": 0.1}}
optim_opts_mintime={{"width_opt": {width_opt:.6f},
                    "penalty_delta": 1.0,
                    "penalty_F": 0.1,
                    "mue": 0.8,
                    "n_gauss": 5,
                    "dn": 0.025,
                    "limit_energy": false,
                    "energy_limit": 2.0,
                    "safe_traj": false,
                    "ax_pos_safe": null,
                    "ax_neg_safe": null,
                    "ay_safe": null,
                    "w_tr_reopt": {width_opt:.6f},
                    "w_veh_reopt": {width:.6f},
                    "w_add_spl_regr": 0.0,
                    "step_non_reg": 0,
                    "eps_kappa": 1e-3}}
vehicle_params_mintime = {{"wheelbase_front": {wheelbase_front:.6f},
                          "wheelbase_rear": {wheelbase_rear:.6f},
                          "track_width_front": {track_width:.6f},
                          "track_width_rear": {track_width:.6f},
                          "cog_z": 0.074,
                          "I_z": 0.04712,
                          "liftcoeff_front": 0.0,
                          "liftcoeff_rear": 0.0,
                          "k_brake_front": 0.5,
                          "k_drive_front": 0.5,
                          "k_roll": 0.5,
                          "t_delta": {steering_tau:.6f},
                          "t_drive": {motor_tau:.6f},
                          "t_brake": {motor_tau:.6f},
                          "power_max": 180,
                          "f_drive_max": 45.0,
                          "f_brake_max": 45.0,
                          "delta_max": {max_steer:.6f}}}
tire_params_mintime = {{"c_roll": 0.010,
                       "f_z0": 16.2,
                       "B_front": 7.4,
                       "C_front": 1.2,
                       "eps_front": -0.1,
                       "E_front": 0.85,
                       "B_rear": 7.4,
                       "C_rear": 1.2,
                       "eps_rear": -0.1,
                       "E_rear": 0.85}}
pwr_params_mintime = {{"pwr_behavior": false,
                      "simple_loss": true,
                      "T_env": 20.0,
                      "T_mot_ini": 20.0,
                      "T_batt_ini": 20.0,
                      "T_inv_ini": 20.0,
                      "T_cool_mi_ini": 20.0,
                      "T_cool_b_ini": 20.0,
                      "r_wheel": {wheel_radius:.6f},
                      "R_i_simple": 0.001,
                      "V_OC_simple": 22.2,
                      "SOC_ini": 1.0,
                      "C_batt": 0.08,
                      "N_cells_serial": 6,
                      "N_cells_parallel": 1,
                      "temp_mot_max": 80,
                      "temp_batt_max": 60,
                      "temp_inv_max": 80,
                      "N_machines": 1,
                      "transmission": 1.0,
                      "MotorConstant": 0.04,
                      "C_therm_machine": 500,
                      "C_therm_inv": 500,
                      "C_therm_cell": 500,
                      "C_TempCopper": 0.004,
                      "m_therm_fluid_mi": 0.0,
                      "m_therm_fluid_b": 0.0,
                      "r_rotor_int": 0.005,
                      "r_rotor_ext": 0.012,
                      "r_stator_int": 0.012,
                      "r_stator_ext": 0.018}}
"""


def load_map(map_yaml):
    with open(map_yaml, "r") as f:
        meta = yaml.safe_load(f)

    image_path = meta["image"]
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(map_yaml), image_path)

    image = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError("failed to read map image: %s" % image_path)

    return image, float(meta["resolution"]), tuple(meta["origin"][:2]), meta


def largest_component(binary):
    count, labels, stats, _ = cv2.connectedComponentsWithStats(binary.astype(np.uint8), 8)
    if count <= 1:
        raise RuntimeError("no free-space component found in map")
    index = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return (labels == index).astype(np.uint8)


def smooth_closed_path(path):
    if len(path) < 30:
        return path.astype(float)

    if len(path) > 2000:
        window = int(len(path) / 200) * 10 + 1
    elif len(path) > 1000:
        window = 81
    elif len(path) > 500:
        window = 41
    else:
        window = 21

    window = min(window, len(path) - 1 if len(path) % 2 == 0 else len(path))
    if window % 2 == 0:
        window -= 1
    if window < 5:
        return path.astype(float)

    doubled = np.vstack([path[-window:], path, path[:window]])
    smooth = savgol_filter(doubled.astype(float), window, 3, axis=0)
    return smooth[window:-window]


def resample_closed_path(path, step_m):
    closed = np.vstack([path, path[0]])
    deltas = np.diff(closed, axis=0)
    seg = np.hypot(deltas[:, 0], deltas[:, 1])
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = s[-1]
    if total <= step_m:
        raise RuntimeError("centerline is too short")

    samples = np.arange(0.0, total, step_m)
    x = np.interp(samples, s, closed[:, 0])
    y = np.interp(samples, s, closed[:, 1])
    return np.column_stack([x, y])


def spline_smooth_closed_path(path, smoothing, step_m):
    if smoothing <= 0.0 or len(path) < 20:
        return path

    tck, _ = splprep([path[:, 0], path[:, 1]], s=smoothing, per=True, k=3)
    dense_u = np.linspace(0.0, 1.0, max(1000, len(path) * 4), endpoint=False)
    dense = np.column_stack(splev(dense_u, tck))
    dense_closed = np.vstack([dense, dense[0]])
    seg = np.hypot(np.diff(dense_closed[:, 0]), np.diff(dense_closed[:, 1]))
    length = float(np.sum(seg))
    samples = max(20, int(length / step_m))
    sample_u = np.linspace(0.0, 1.0, samples, endpoint=False)
    return np.column_stack(splev(sample_u, tck))


def smooth_corner_outliers(path, angle_threshold_rad=1.2, iterations=4):
    smoothed = np.array(path, dtype=float, copy=True)
    if len(smoothed) < 5:
        return smoothed

    for _ in range(iterations):
        prev_pts = np.roll(smoothed, 1, axis=0)
        next_pts = np.roll(smoothed, -1, axis=0)
        v1 = smoothed - prev_pts
        v2 = next_pts - smoothed
        n1 = np.linalg.norm(v1, axis=1)
        n2 = np.linalg.norm(v2, axis=1)
        dot = np.sum(v1 * v2, axis=1) / np.maximum(n1 * n2, 1e-9)
        angle = np.arccos(np.clip(dot, -1.0, 1.0))
        bad = angle > angle_threshold_rad
        if not np.any(bad):
            break
        candidate = 0.5 * (prev_pts + next_pts)
        smoothed[bad] = 0.35 * smoothed[bad] + 0.65 * candidate[bad]
    return smoothed


def headings_curvature(path):
    prev_pts = np.roll(path, 1, axis=0)
    next_pts = np.roll(path, -1, axis=0)
    d = next_pts - prev_pts
    psi = np.arctan2(d[:, 1], d[:, 0])

    dx = np.gradient(path[:, 0])
    dy = np.gradient(path[:, 1])
    ddx = np.gradient(dx)
    ddy = np.gradient(dy)
    denom = np.power(dx * dx + dy * dy, 1.5)
    kappa = np.divide(dx * ddy - dy * ddx, denom, out=np.zeros_like(dx), where=denom > 1e-9)
    return psi, kappa


def remove_near_duplicate_points(path, min_spacing=0.02, xy_slice=slice(0, 2)):
    if len(path) == 0:
        return path

    kept = [path[0]]
    for point in path[1:]:
        if np.linalg.norm(point[xy_slice] - kept[-1][xy_slice]) >= min_spacing:
            kept.append(point)

    cleaned = np.asarray(kept, dtype=float)
    if len(cleaned) > 1 and np.linalg.norm(cleaned[0, xy_slice] - cleaned[-1, xy_slice]) < min_spacing:
        cleaned = cleaned[:-1]
    return cleaned


def closed_arc_length(path):
    closed = np.vstack([path, path[0]])
    seg = np.hypot(np.diff(closed[:, 0]), np.diff(closed[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(seg[:-1])])
    return s, seg


def compute_speed_profile(kappa, max_speed, min_speed, lateral_accel_limit):
    abs_kappa = np.maximum(np.abs(kappa), 1e-4)
    speed = np.sqrt(np.maximum(lateral_accel_limit, 0.1) / abs_kappa)
    speed = np.clip(speed, min_speed, max_speed)

    # Smooth abrupt speed changes from pixel-level curvature noise.
    if len(speed) >= 21:
        speed = savgol_filter(speed, 21, 3, mode="wrap")
        speed = np.clip(speed, min_speed, max_speed)
    return speed


def enforce_closed_loop_speed_limits(speed_limit, seg, max_accel, max_decel, min_speed):
    speed = np.maximum(np.asarray(speed_limit, dtype=float).copy(), min_speed)
    ds = np.maximum(np.asarray(seg, dtype=float), 1e-3)
    n = len(speed)
    if n == 0:
        return speed

    # Maximize pointwise speed while respecting cyclic acceleration and braking limits.
    for _ in range(max(8, n * 4)):
        changed = False

        if max_accel > 0.0:
            for i in range(n):
                j = (i + 1) % n
                vmax = math.sqrt(max(speed[i] ** 2 + 2.0 * max_accel * ds[i], 0.0))
                if speed[j] > vmax + 1e-6:
                    speed[j] = vmax
                    changed = True

        if max_decel > 0.0:
            for i in range(n - 1, -1, -1):
                j = (i + 1) % n
                vmax = math.sqrt(max(speed[j] ** 2 + 2.0 * max_decel * ds[i], 0.0))
                if speed[i] > vmax + 1e-6:
                    speed[i] = vmax
                    changed = True

        if not changed:
            break
    return speed


def speed_lap_stats(path, speed):
    _, seg = closed_arc_length(path)
    ds = np.maximum(seg, 1e-6)
    next_speed = np.roll(speed, -1)
    avg_speed = np.maximum(0.5 * (speed + next_speed), 1e-3)
    segment_time = ds / avg_speed
    lap_time = float(np.sum(segment_time))
    length = float(np.sum(ds))
    return {
        "length": length,
        "lap_time": lap_time,
        "mean_speed": length / lap_time if lap_time > 1e-9 else 0.0,
        "min_speed": float(np.min(speed)),
        "p10_speed": float(np.percentile(speed, 10.0)),
        "median_speed": float(np.median(speed)),
        "p90_speed": float(np.percentile(speed, 90.0)),
        "max_speed": float(np.max(speed)),
    }


def speed_lap_report(traj):
    stats = speed_lap_stats(traj[:, 1:3], traj[:, 5])
    return (
        "lap %.2fm, theoretical %.2fs, mean %.2fm/s; "
        "speed min/p10/median/p90/max %.2f/%.2f/%.2f/%.2f/%.2fm/s"
        % (
            stats["length"],
            stats["lap_time"],
            stats["mean_speed"],
            stats["min_speed"],
            stats["p10_speed"],
            stats["median_speed"],
            stats["p90_speed"],
            stats["max_speed"],
        )
    )


def set_trajectory_speed_limits(traj, speed_limit, min_speed, max_accel, max_decel):
    _, seg = closed_arc_length(traj[:, 1:3])
    speed = enforce_closed_loop_speed_limits(speed_limit, seg, max_accel, max_decel, min_speed)

    ax = np.zeros_like(speed)
    for i in range(len(speed) - 1):
        ax[i] = (speed[i + 1] ** 2 - speed[i] ** 2) / (2.0 * max(seg[i], 1e-3))
    ax[-1] = (speed[0] ** 2 - speed[-1] ** 2) / (2.0 * max(seg[-1], 1e-3))

    traj[:, 5] = speed
    traj[:, 6] = ax
    return traj


def recompute_profile(trajectory, max_speed, min_speed, lateral_accel_limit, max_accel, max_decel, smooth_curvature=True):
    traj = remove_near_duplicate_points(np.array(trajectory, dtype=float, copy=True), xy_slice=slice(1, 3))
    if len(traj) < 10:
        raise RuntimeError("trajectory has too few unique points after cleanup")

    new_s, seg = closed_arc_length(traj[:, 1:3])
    psi, kappa = headings_curvature(traj[:, 1:3])
    if smooth_curvature and len(kappa) >= 21:
        window = min(21, len(kappa) - 1 if len(kappa) % 2 == 0 else len(kappa))
        if window % 2 == 0:
            window -= 1
        if window >= 5:
            kappa = savgol_filter(kappa, window, 3, mode="wrap")

    speed_limit = compute_speed_profile(kappa, max_speed, min_speed, lateral_accel_limit)
    traj[:, 0] = new_s
    traj[:, 3] = psi
    traj[:, 4] = kappa
    return set_trajectory_speed_limits(traj, speed_limit, min_speed, max_accel, max_decel)


def trajectory_quality_report(traj, wheelbase, max_steer):
    curvlim = math.tan(max_steer) / wheelbase
    abs_kappa = np.abs(traj[:, 4])
    return (
        "curvature abs max %.3frad/m, p99 %.3frad/m, limit %.3frad/m; "
        "speed %.2f..%.2fm/s"
        % (
            float(np.max(abs_kappa)),
            float(np.percentile(abs_kappa, 99.0)),
            curvlim,
            float(np.min(traj[:, 5])),
            float(np.max(traj[:, 5])),
        )
    )


def map_free_mask(map_image, meta, free_threshold=None, use_yaml_threshold=False):
    if use_yaml_threshold:
        free_thresh = float(meta.get("free_thresh", 0.196))
        negate = int(meta.get("negate", 0))
        if negate:
            threshold = (1.0 - free_thresh) * 255.0
            return (map_image < threshold).astype(np.uint8)
        threshold = free_thresh * 255.0
    elif free_threshold is not None:
        threshold = float(free_threshold)
    else:
        threshold = 250.0
    return (map_image > threshold).astype(np.uint8)


def extract_centerline(map_image, resolution, origin, meta, free_threshold, use_yaml_threshold, step_m, reverse, spline_smoothing):
    free = map_free_mask(map_image, meta, free_threshold, use_yaml_threshold)
    free = largest_component(free)
    free = cv2.morphologyEx(free * 255, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8), iterations=1)

    skeleton = skeletonize((free > 0), method="lee").astype(np.uint8) * 255
    contours, hierarchy = cv2.findContours(skeleton, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    if hierarchy is None or not contours:
        raise RuntimeError("failed to extract closed centerline skeleton")

    candidates = []
    for i, contour in enumerate(contours):
        closed_candidate = hierarchy[0][i][2] >= 0 or hierarchy[0][i][3] >= 0
        if not closed_candidate:
            continue
        pts = contour.reshape(-1, 2)
        length = cv2.arcLength(contour, True) * resolution
        candidates.append((length, pts))

    if not candidates:
        raise RuntimeError("no closed centerline candidate found")

    _, center_px = max(candidates, key=lambda item: item[0])
    center_px = smooth_closed_path(center_px)
    center_px = smooth_corner_outliers(center_px)

    center_m = np.zeros_like(center_px, dtype=float)
    center_m[:, 0] = center_px[:, 0] * resolution + origin[0]
    center_m[:, 1] = (map_image.shape[0] - center_px[:, 1]) * resolution + origin[1]
    center_m = resample_closed_path(center_m, step_m)
    center_m = smooth_corner_outliers(center_m, angle_threshold_rad=0.9, iterations=3)
    center_m = resample_closed_path(center_m, step_m)
    center_m = spline_smooth_closed_path(center_m, spline_smoothing, step_m)

    if reverse:
        center_m = np.flipud(center_m)

    return center_m, free


def centerline_widths(center_m, free, resolution, origin, min_width):
    dist = cv2.distanceTransform((free > 0).astype(np.uint8), cv2.DIST_L2, 5) * resolution
    xs = np.clip(np.round((center_m[:, 0] - origin[0]) / resolution).astype(int), 0, free.shape[1] - 1)
    ys = np.clip(np.round(free.shape[0] - (center_m[:, 1] - origin[1]) / resolution).astype(int), 0, free.shape[0] - 1)
    half_width = np.maximum(dist[ys, xs], min_width)
    return np.column_stack([center_m[:, 0], center_m[:, 1], half_width, half_width])


def world_to_pixel(x, y, resolution, origin, image_shape):
    px = int(round((x - origin[0]) / resolution))
    py = int(round(image_shape[0] - 1 - (y - origin[1]) / resolution))
    return px, py


def clearance_at_points(points, distance, resolution, origin):
    values = []
    height, width = distance.shape
    for x, y in points:
        px, py = world_to_pixel(x, y, resolution, origin, distance.shape)
        if 0 <= px < width and 0 <= py < height:
            values.append(float(distance[py, px]))
        else:
            values.append(-1.0)
    return np.asarray(values, dtype=float)


def improve_raceline_clearance(trajectory, free, resolution, origin, min_clearance, max_shift):
    if min_clearance <= 0.0 or len(trajectory) == 0:
        return trajectory

    distance = cv2.distanceTransform((free > 0).astype(np.uint8), cv2.DIST_L2, 5) * resolution
    grad_y, grad_x = np.gradient(distance)
    height, width = distance.shape

    repaired = np.array(trajectory, dtype=float, copy=True)
    original_xy = repaired[:, 1:3].copy()
    step = max(resolution, 0.01)

    for _ in range(8):
        changed = False
        for i in range(len(repaired)):
            x, y = repaired[i, 1], repaired[i, 2]
            px, py = world_to_pixel(x, y, resolution, origin, distance.shape)
            if px <= 0 or py <= 0 or px >= width - 1 or py >= height - 1:
                continue

            clearance = float(distance[py, px])
            if clearance >= min_clearance:
                continue

            # Image y grows downward, so the world-y component is the negative image-y gradient.
            direction = np.array([grad_x[py, px], -grad_y[py, px]], dtype=float)
            norm = float(np.linalg.norm(direction))
            if norm < 1e-9:
                continue
            direction /= norm

            remaining_shift = max_shift - float(np.linalg.norm(repaired[i, 1:3] - original_xy[i]))
            if remaining_shift <= 1e-6:
                continue

            move = min(step, min_clearance - clearance, remaining_shift)
            repaired[i, 1:3] += direction * move
            changed = True

        if not changed:
            break

    return repaired


def smooth_selected_points(points, mask, alpha=0.18, iterations=1):
    smoothed = np.array(points, dtype=float, copy=True)
    if len(smoothed) < 3 or not np.any(mask):
        return smoothed

    active = np.array(mask, dtype=bool, copy=True)
    for _ in range(iterations):
        average = (np.roll(smoothed, 1, axis=0) + smoothed + np.roll(smoothed, -1, axis=0)) / 3.0
        smoothed[active] = (1.0 - alpha) * smoothed[active] + alpha * average[active]
    return smoothed


def expand_mask(mask, radius):
    expanded = np.array(mask, dtype=bool, copy=True)
    for _ in range(max(0, int(radius))):
        expanded |= np.roll(expanded, 1) | np.roll(expanded, -1)
    return expanded


def generate_tracking_line_from_raceline(trajectory, free, resolution, origin, args):
    """Create a Gazebo-feasible line from the optimized line without replacing it."""
    if not args.tracking_line_enabled:
        return None
    
    distance = cv2.distanceTransform((free > 0).astype(np.uint8), cv2.DIST_L2, 5) * resolution
    grad_y, grad_x = np.gradient(distance)
    height, width = distance.shape

    xy = np.array(trajectory[:, 1:3], dtype=float, copy=True)
    original_xy = xy.copy()
    target_clearance = args.tracking_min_clearance
    max_shift = args.tracking_max_shift
    step = max(resolution * 0.5, 0.01)

    for _ in range(args.tracking_repair_iterations):
        clearances = clearance_at_points(xy, distance, resolution, origin)
        moved = np.zeros(len(xy), dtype=bool)

        for i, (x, y) in enumerate(xy):
            if clearances[i] >= target_clearance:
                continue

            px, py = world_to_pixel(x, y, resolution, origin, distance.shape)
            if px <= 0 or py <= 0 or px >= width - 1 or py >= height - 1:
                continue

            # Image y grows downward, so the world-y component is the negative image-y gradient.
            direction = np.array([grad_x[py, px], -grad_y[py, px]], dtype=float)
            norm = float(np.linalg.norm(direction))
            if norm < 1e-9:
                continue
            direction /= norm

            remaining_shift = max_shift - float(np.linalg.norm(xy[i] - original_xy[i]))
            if remaining_shift <= 1e-6:
                continue

            move = min(step, target_clearance - clearances[i], remaining_shift)
            xy[i] += direction * move
            moved[i] = True

        if not np.any(moved):
            break

        smooth_mask = expand_mask(moved, args.tracking_smooth_radius)
        xy = smooth_selected_points(
            xy,
            smooth_mask,
            alpha=args.tracking_smooth_alpha,
            iterations=args.tracking_smooth_iterations,
        )

    base = np.column_stack([np.zeros(len(xy)), xy, np.zeros((len(xy), 4))])
    tracking = recompute_profile(
        base,
        max_speed=args.tracking_max_speed,
        min_speed=args.tracking_min_speed,
        lateral_accel_limit=args.tracking_lateral_accel_limit,
        max_accel=args.tracking_max_accel,
        max_decel=args.tracking_max_decel,
    )

    tracking = recompute_profile(
        tracking,
        max_speed=args.tracking_max_speed,
        min_speed=args.tracking_min_speed,
        lateral_accel_limit=args.tracking_lateral_accel_limit,
        max_accel=args.tracking_max_accel,
        max_decel=args.tracking_max_decel,
        smooth_curvature=True,
    )

    clearances = clearance_at_points(tracking[:, 1:3], distance, resolution, origin)
    low = expand_mask(
        clearances < args.tracking_low_clearance_speed_distance,
        args.tracking_speed_slowdown_radius,
    )
    very_low = expand_mask(
        clearances < args.tracking_very_low_clearance_speed_distance,
        args.tracking_speed_slowdown_radius,
    )
    high_curvature = expand_mask(
        np.abs(tracking[:, 4]) > args.tracking_high_curvature_threshold,
        args.tracking_curvature_slowdown_radius,
    )
    very_high_curvature = expand_mask(
        np.abs(tracking[:, 4]) > args.tracking_very_high_curvature_threshold,
        args.tracking_curvature_slowdown_radius,
    )
    tracking[low, 5] = np.minimum(tracking[low, 5], args.tracking_low_clearance_speed)
    tracking[very_low, 5] = np.minimum(tracking[very_low, 5], args.tracking_very_low_clearance_speed)
    tracking[high_curvature, 5] = np.minimum(tracking[high_curvature, 5], args.tracking_high_curvature_speed)
    tracking[very_high_curvature, 5] = np.minimum(tracking[very_high_curvature, 5], args.tracking_very_high_curvature_speed)
    tracking = set_trajectory_speed_limits(
        tracking,
        np.clip(tracking[:, 5], args.tracking_min_speed, args.tracking_max_speed),
        args.tracking_min_speed,
        args.tracking_max_accel,
        args.tracking_max_decel,
    )

    if args.tracking_final_min_clearance > 0.0:
        tracking = improve_raceline_clearance(
            tracking,
            free,
            resolution,
            origin,
            args.tracking_final_min_clearance,
            args.tracking_final_max_shift,
        )
        tracking = recompute_profile(
            tracking,
            max_speed=args.tracking_max_speed,
            min_speed=args.tracking_min_speed,
            lateral_accel_limit=args.tracking_lateral_accel_limit,
            max_accel=args.tracking_max_accel,
            max_decel=args.tracking_max_decel,
            smooth_curvature=True,
        )
        clearances = clearance_at_points(tracking[:, 1:3], distance, resolution, origin)
        low = expand_mask(
            clearances < args.tracking_low_clearance_speed_distance,
            args.tracking_speed_slowdown_radius,
        )
        very_low = expand_mask(
            clearances < args.tracking_very_low_clearance_speed_distance,
            args.tracking_speed_slowdown_radius,
        )
        tracking[low, 5] = np.minimum(tracking[low, 5], args.tracking_low_clearance_speed)
        tracking[very_low, 5] = np.minimum(tracking[very_low, 5], args.tracking_very_low_clearance_speed)
        tracking = set_trajectory_speed_limits(
            tracking,
            np.clip(tracking[:, 5], args.tracking_min_speed, args.tracking_max_speed),
            args.tracking_min_speed,
            args.tracking_max_accel,
            args.tracking_max_decel,
        )
    return tracking


def clearance_quality_report(traj, free, resolution, origin):
    distance = cv2.distanceTransform((free > 0).astype(np.uint8), cv2.DIST_L2, 5) * resolution
    clearances = clearance_at_points(traj[:, 1:3], distance, resolution, origin)
    return "clearance min %.3fm, p01 %.3fm, median %.3fm" % (
        float(np.min(clearances)),
        float(np.percentile(clearances, 1.0)),
        float(np.median(clearances)),
    )


def write_centerline_csv(path, reftrack):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["# x_m", "y_m", "w_tr_right_m", "w_tr_left_m"])
        writer.writerows(reftrack)


def write_raceline_csv(path, traj):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["s_m", "x_m", "y_m", "psi_rad", "kappa_radpm", "vx_mps", "ax_mps2"])
        writer.writerows(traj)


def load_raceline_csv(path):
    rows = []
    with open(path, "r") as f:
        reader = csv.reader(f)
        for row in reader:
            if not row or row[0].startswith("#") or row[0] == "s_m":
                continue
            rows.append([float(v) for v in row[:7]])
    if len(rows) < 2:
        raise RuntimeError("raceline has too few points: %s" % path)
    return np.asarray(rows, dtype=float)


def fallback_trajectory(center_m, max_speed, min_speed, lateral_accel_limit, max_accel, max_decel):
    closed = np.vstack([center_m, center_m[0]])
    seg = np.hypot(np.diff(closed[:, 0]), np.diff(closed[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(seg[:-1])])
    psi, kappa = headings_curvature(center_m)
    speed = compute_speed_profile(kappa, max_speed, min_speed, lateral_accel_limit)
    ax = np.zeros_like(speed)
    traj = np.column_stack([s, center_m[:, 0], center_m[:, 1], psi, kappa, speed, ax])
    return recompute_profile(traj, max_speed, min_speed, lateral_accel_limit, max_accel, max_decel)


def write_tianracer_optimizer_files(input_path, args, track_name="racecar_f110"):
    os.makedirs(input_path, exist_ok=True)
    curvlim = math.tan(args.max_steer) / args.wheelbase
    vehicle_width = max(args.vehicle_width, args.track_width + 2.0 * args.wheel_radius)
    width_opt = max(vehicle_width + args.safety_margin, args.safety_width)
    content = TIANRACER_PARAMS_TEMPLATE.format(
        v_max=args.max_speed,
        length=args.vehicle_length,
        width=vehicle_width,
        mass=args.mass,
        curvlim=curvlim,
        width_opt=width_opt,
        wheelbase_front=args.wheelbase / 2.0,
        wheelbase_rear=args.wheelbase / 2.0,
        track_width=args.track_width,
        steering_tau=args.steering_tau,
        motor_tau=args.motor_tau,
        max_steer=args.max_steer,
        wheel_radius=args.wheel_radius,
    )
    with open(os.path.join(input_path, "racecar_f110.ini"), "w") as f:
        f.write(content)
    with open(os.path.join(input_path, "%s.ini" % track_name), "w") as f:
        f.write(content)

    veh_dst = os.path.join(input_path, "veh_dyn_info")
    os.makedirs(veh_dst, exist_ok=True)
    ggv = np.array(
        [
            [0.0, args.max_accel, args.lateral_accel_limit],
            [args.max_speed, args.max_accel, args.lateral_accel_limit],
            [args.max_speed * 1.5, max(args.max_accel * 0.6, 0.5), args.lateral_accel_limit],
        ]
    )
    ax = np.array(
        [
            [0.0, args.max_accel],
            [args.max_speed, args.max_accel],
            [args.max_speed * 1.5, max(args.max_accel * 0.6, 0.5)],
        ]
    )
    np.savetxt(os.path.join(veh_dst, "ggv.csv"), ggv, delimiter=",", header="v_mps,ax_max_mps2,ay_max_mps2", comments="# ")
    np.savetxt(os.path.join(veh_dst, "ax_max_machines.csv"), ax, delimiter=",", header="v_mps,ax_max_machines_mps2", comments="# ")


def finalize_trajectory(traj, free, resolution, origin, args):
    if args.clearance_repair > 0.0:
        traj = improve_raceline_clearance(
            traj,
            free,
            resolution,
            origin,
            args.clearance_repair,
            args.clearance_repair_max_shift,
        )
        smoothed_xy = spline_smooth_closed_path(
            traj[:, 1:3],
            args.clearance_repair_smoothing,
            args.step,
        )
        traj = np.column_stack([traj[: len(smoothed_xy), 0], smoothed_xy, traj[: len(smoothed_xy), 3:]])
        traj = improve_raceline_clearance(
            traj,
            free,
            resolution,
            origin,
            args.clearance_repair,
            args.clearance_repair_max_shift,
        )

    return recompute_profile(
        traj,
        max_speed=args.max_speed,
        min_speed=args.min_speed,
        lateral_accel_limit=args.lateral_accel_limit,
        max_accel=args.max_accel,
        max_decel=args.max_decel,
    )


def write_tracking_line(output, source_traj, free, resolution, origin, args):
    tracking = generate_tracking_line_from_raceline(source_traj, free, resolution, origin, args)
    if tracking is None:
        return None

    write_raceline_csv(output, tracking)
    return (
        len(tracking),
        trajectory_quality_report(tracking, args.wheelbase, args.max_steer)
        + "; "
        + clearance_quality_report(tracking, free, resolution, origin),
    )


def try_forzaeth_optimizer(reftrack, output, centerline_csv, free, resolution, origin, args):
    if not os.path.isdir(RACE_STACK_GB_SRC):
        raise RuntimeError("race_stack gb_optimizer is not available at %s" % RACE_STACK_GB_SRC)

    sys.path.insert(0, RACE_STACK_GB_SRC)
    import trajectory_planning_helpers.spline_approximation as spline_approximation
    from scipy import interpolate
    from scipy.spatial import distance

    def scipy_compatible_dist_to_p(t_glob, path, p):
        s = interpolate.splev(float(np.asarray(t_glob).reshape(-1)[0]), path)
        return distance.euclidean(np.asarray(p).reshape(-1), np.asarray(s, dtype=float).reshape(-1))

    spline_approximation.dist_to_p = scipy_compatible_dist_to_p

    from global_racetrajectory_optimization.trajectory_optimizer import trajectory_optimizer

    input_path = os.path.abspath(os.path.dirname(centerline_csv))
    write_centerline_csv(centerline_csv, reftrack)

    track_name = os.path.splitext(os.path.basename(centerline_csv))[0]
    write_tianracer_optimizer_files(input_path, args, track_name=track_name)

    old_cwd = os.getcwd()
    os.chdir(input_path)
    try:
        traj, _, _, lap_time = trajectory_optimizer(
            input_path=input_path,
            track_name=track_name,
            curv_opt_type=args.curv_opt_type,
            safety_width=args.safety_width,
            plot=False,
        )
    finally:
        os.chdir(old_cwd)

    traj = finalize_trajectory(traj, free, resolution, origin, args)
    write_raceline_csv(output, traj)
    return (
        lap_time,
        len(traj),
        traj,
        trajectory_quality_report(traj, args.wheelbase, args.max_steer)
        + "; "
        + clearance_quality_report(traj, free, resolution, origin),
    )


def main():
    parser = argparse.ArgumentParser(description="Generate TianRacer offline raceline from a ROS occupancy map.")
    parser.add_argument("--map-yaml", default=DEFAULT_MAP_YAML)
    parser.add_argument("--output", default=DEFAULT_OUTPUT)
    parser.add_argument("--centerline-output", default=DEFAULT_CENTERLINE)
    parser.add_argument("--tracking-output", default=DEFAULT_TRACKING_LINE)
    parser.add_argument("--free-threshold", type=int, default=250)
    parser.add_argument(
        "--use-yaml-free-threshold",
        action="store_true",
        help="Use the map YAML free_thresh value. Disabled by default because this map stores outside area as gray unknown.",
    )
    parser.add_argument("--step", type=float, default=0.10)
    parser.add_argument(
        "--centerline-spline-smoothing",
        type=float,
        default=20.0,
        help="Periodic spline smoothing for the extracted centerline before optimization. Set 0 to disable.",
    )
    parser.add_argument("--min-track-half-width", type=float, default=0.20)
    parser.add_argument("--safety-width", type=float, default=0.05)
    parser.add_argument("--safety-margin", type=float, default=0.02)
    parser.add_argument("--wheelbase", type=float, default=0.265)
    parser.add_argument("--track-width", type=float, default=0.18)
    parser.add_argument("--wheel-radius", type=float, default=0.032)
    parser.add_argument("--vehicle-width", type=float, default=0.20)
    parser.add_argument("--vehicle-length", type=float, default=0.28)
    parser.add_argument("--mass", type=float, default=13.25)
    parser.add_argument("--max-steer", type=float, default=0.42)
    parser.add_argument("--motor-tau", type=float, default=0.08)
    parser.add_argument("--steering-tau", type=float, default=0.03)
    parser.add_argument("--max-speed", type=float, default=3.0)
    parser.add_argument("--min-speed", type=float, default=0.4)
    parser.add_argument("--lateral-accel-limit", type=float, default=3.0)
    parser.add_argument("--max-accel", type=float, default=2.0)
    parser.add_argument("--max-decel", type=float, default=3.0)
    parser.add_argument(
        "--clearance-repair",
        type=float,
        default=0.0,
        help="Push optimized trajectory points away from occupancy-map boundaries before recomputing profile. Set 0 to disable.",
    )
    parser.add_argument("--clearance-repair-max-shift", type=float, default=0.28)
    parser.add_argument("--clearance-repair-smoothing", type=float, default=8.0)
    parser.add_argument("--reverse", action="store_true")
    parser.add_argument("--no-forzaeth", action="store_true")
    parser.add_argument("--curv-opt-type", default="mincurv", choices=["mincurv", "mincurv_iqp", "shortest_path"])
    parser.add_argument("--disable-tracking-line", dest="tracking_line_enabled", action="store_false")
    parser.set_defaults(tracking_line_enabled=True)
    parser.add_argument("--tracking-min-clearance", type=float, default=0.16)
    parser.add_argument("--tracking-max-shift", type=float, default=0.12)
    parser.add_argument("--tracking-repair-iterations", type=int, default=8)
    parser.add_argument(
        "--tracking-final-min-clearance",
        type=float,
        default=0.24,
        help="Final hard centerline-to-obstacle clearance for the Gazebo tracking line after smoothing.",
    )
    parser.add_argument("--tracking-final-max-shift", type=float, default=0.30)
    parser.add_argument("--tracking-smooth-radius", type=int, default=4)
    parser.add_argument("--tracking-smooth-alpha", type=float, default=0.18)
    parser.add_argument("--tracking-smooth-iterations", type=int, default=1)
    parser.add_argument("--tracking-max-speed", type=float, default=3.00)
    parser.add_argument("--tracking-min-speed", type=float, default=0.35)
    parser.add_argument("--tracking-lateral-accel-limit", type=float, default=11.0)
    parser.add_argument("--tracking-max-accel", type=float, default=4.5)
    parser.add_argument("--tracking-max-decel", type=float, default=7.0)
    parser.add_argument("--tracking-low-clearance-speed-distance", type=float, default=0.21)
    parser.add_argument("--tracking-low-clearance-speed", type=float, default=2.20)
    parser.add_argument("--tracking-very-low-clearance-speed-distance", type=float, default=0.16)
    parser.add_argument("--tracking-very-low-clearance-speed", type=float, default=1.85)
    parser.add_argument("--tracking-speed-slowdown-radius", type=int, default=4)
    parser.add_argument("--tracking-high-curvature-threshold", type=float, default=0.75)
    parser.add_argument("--tracking-high-curvature-speed", type=float, default=2.50)
    parser.add_argument("--tracking-very-high-curvature-threshold", type=float, default=1.15)
    parser.add_argument("--tracking-very-high-curvature-speed", type=float, default=2.25)
    parser.add_argument("--tracking-curvature-slowdown-radius", type=int, default=3)
    args = parser.parse_args()

    image, resolution, origin, map_meta = load_map(args.map_yaml)
    center_m, free = extract_centerline(
        image,
        resolution,
        origin,
        map_meta,
        args.free_threshold,
        args.use_yaml_free_threshold,
        args.step,
        args.reverse,
        args.centerline_spline_smoothing,
    )
    reftrack = centerline_widths(center_m, free, resolution, origin, args.min_track_half_width)
    write_centerline_csv(args.centerline_output, reftrack)

    if not args.no_forzaeth:
        try:
            lap_time, point_count, traj, quality = try_forzaeth_optimizer(
                reftrack, args.output, args.centerline_output, free, resolution, origin, args
            )
            print("ForzaETH/TUM optimizer wrote %s (%d points, estimated lap %.2fs)" % (args.output, point_count, lap_time))
            print("Postprocessed raceline quality: %s" % quality)
            print("Postprocessed raceline speed: %s" % speed_lap_report(traj))
            tracking_result = write_tracking_line(args.tracking_output, traj, free, resolution, origin, args)
            if tracking_result is not None:
                tracking_count, tracking_quality = tracking_result
                print("Gazebo tracking line wrote %s (%d points)" % (args.tracking_output, tracking_count))
                print("Gazebo tracking line quality: %s" % tracking_quality)
                tracking = load_raceline_csv(args.tracking_output)
                print("Gazebo tracking line speed: %s" % speed_lap_report(tracking))
            return
        except Exception as exc:
            print("ForzaETH/TUM optimization failed, writing fallback centerline raceline: %s" % exc)

    traj = fallback_trajectory(center_m, args.max_speed, args.min_speed, args.lateral_accel_limit, args.max_accel, args.max_decel)
    traj = finalize_trajectory(traj, free, resolution, origin, args)
    write_raceline_csv(args.output, traj)
    print("Fallback centerline raceline wrote %s (%d points)" % (args.output, len(traj)))
    print("Fallback raceline quality: %s; %s" % (
        trajectory_quality_report(traj, args.wheelbase, args.max_steer),
        clearance_quality_report(traj, free, resolution, origin),
    ))
    print("Fallback raceline speed: %s" % speed_lap_report(traj))
    tracking_result = write_tracking_line(args.tracking_output, traj, free, resolution, origin, args)
    if tracking_result is not None:
        tracking_count, tracking_quality = tracking_result
        print("Gazebo tracking line wrote %s (%d points)" % (args.tracking_output, tracking_count))
        print("Gazebo tracking line quality: %s" % tracking_quality)
        tracking = load_raceline_csv(args.tracking_output)
        print("Gazebo tracking line speed: %s" % speed_lap_report(tracking))


if __name__ == "__main__":
    main()
