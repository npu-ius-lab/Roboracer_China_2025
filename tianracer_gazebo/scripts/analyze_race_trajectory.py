#!/usr/bin/env python3

import argparse
import csv
import os

import cv2
import numpy as np
import yaml
from scipy import ndimage


def load_map(map_yaml):
    with open(map_yaml) as yaml_file:
        metadata = yaml.safe_load(yaml_file)
    image_path = metadata["image"]
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(map_yaml), image_path)
    image = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError("Unable to read map image: %s" % image_path)
    return metadata, image


def load_trajectory(csv_path):
    with open(csv_path, newline="") as csv_file:
        rows = list(csv.DictReader(csv_file))
    if len(rows) < 3:
        raise RuntimeError("Trajectory needs at least three samples.")
    return rows, np.array([[float(row["x"]), float(row["y"])] for row in rows])


def world_to_pixel(points, metadata, image_height):
    resolution = float(metadata["resolution"])
    origin_x, origin_y = metadata["origin"][:2]
    pixels = np.empty_like(points)
    pixels[:, 0] = (points[:, 0] - origin_x) / resolution
    pixels[:, 1] = image_height - 1 - (points[:, 1] - origin_y) / resolution
    return pixels


def pixel_to_world(pixels, metadata, image_height):
    resolution = float(metadata["resolution"])
    origin_x, origin_y = metadata["origin"][:2]
    points = np.empty_like(pixels)
    points[:, 0] = origin_x + pixels[:, 0] * resolution
    points[:, 1] = origin_y + (image_height - 1 - pixels[:, 1]) * resolution
    return points


def resample_closed(points, count=420):
    closed = np.vstack([points, points[0]])
    lengths = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    cumulative = np.concatenate([[0.0], np.cumsum(lengths)])
    targets = np.linspace(0.0, cumulative[-1], count, endpoint=False)
    output = np.empty((count, 2), dtype=np.float64)
    for axis in range(2):
        output[:, axis] = np.interp(targets, cumulative, closed[:, axis])
    return output


def optimize_reference(actual_pixels, image, resolution):
    free = image > 250
    clearance = ndimage.distance_transform_edt(free)
    gradient_y, gradient_x = np.gradient(clearance)
    reference = resample_closed(actual_pixels)
    seed = reference.copy()
    max_shift_pixels = 0.75 / resolution

    for _ in range(80):
        indices = np.rint(reference).astype(int)
        indices[:, 0] = np.clip(indices[:, 0], 0, image.shape[1] - 1)
        indices[:, 1] = np.clip(indices[:, 1], 0, image.shape[0] - 1)
        gradient = np.column_stack(
            [gradient_x[indices[:, 1], indices[:, 0]], gradient_y[indices[:, 1], indices[:, 0]]]
        )
        norms = np.linalg.norm(gradient, axis=1, keepdims=True)
        gradient = gradient / np.maximum(norms, 1.0)
        smooth = (np.roll(reference, 1, axis=0) + np.roll(reference, -1, axis=0)) / 2.0
        candidate = reference + 0.20 * gradient + 0.12 * (smooth - reference)
        shift = candidate - seed
        shift_norm = np.linalg.norm(shift, axis=1, keepdims=True)
        candidate = seed + shift * np.minimum(1.0, max_shift_pixels / np.maximum(shift_norm, 1e-6))
        candidate_indices = np.rint(candidate).astype(int)
        valid = (
            (candidate_indices[:, 0] >= 0)
            & (candidate_indices[:, 0] < image.shape[1])
            & (candidate_indices[:, 1] >= 0)
            & (candidate_indices[:, 1] < image.shape[0])
        )
        valid[valid] &= free[candidate_indices[valid, 1], candidate_indices[valid, 0]]
        reference[valid] = candidate[valid]
    return reference


def write_reference(path, world_points):
    with open(path, "w", newline="") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(["x", "y"])
        writer.writerows(world_points)


def draw_overlay(path, image, actual_pixels, reference_pixels, rows):
    canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    actual = np.rint(actual_pixels).astype(np.int32).reshape((-1, 1, 2))
    reference = np.rint(reference_pixels).astype(np.int32).reshape((-1, 1, 2))
    cv2.polylines(canvas, [reference], True, (0, 180, 0), 2, cv2.LINE_AA)
    cv2.polylines(canvas, [actual], False, (0, 0, 255), 2, cv2.LINE_AA)
    for index, row in enumerate(rows):
        if int(row.get("reversing", 0)):
            point = tuple(np.rint(actual_pixels[index]).astype(int))
            cv2.circle(canvas, point, 4, (0, 165, 255), -1, cv2.LINE_AA)
    cv2.putText(canvas, "green: map-optimized reference", (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 130, 0), 1, cv2.LINE_AA)
    cv2.putText(canvas, "red: reactive lap  orange: reverse", (12, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 220), 1, cv2.LINE_AA)
    cv2.imwrite(path, canvas)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", required=True)
    parser.add_argument("--trajectory", required=True)
    parser.add_argument("--lap-time", type=float, default=0.0)
    args = parser.parse_args()

    metadata, image = load_map(args.map)
    rows, actual_world = load_trajectory(args.trajectory)
    actual_pixels = world_to_pixel(actual_world, metadata, image.shape[0])
    reference_pixels = optimize_reference(actual_pixels, image, float(metadata["resolution"]))
    reference_world = pixel_to_world(reference_pixels, metadata, image.shape[0])

    base = os.path.splitext(args.trajectory)[0]
    reference_path = base + "_reference.csv"
    overlay_path = base + "_overlay.png"
    write_reference(reference_path, reference_world)
    draw_overlay(overlay_path, image, actual_pixels, reference_pixels, rows)
    reverse_samples = sum(int(row.get("reversing", 0)) for row in rows)
    print(
        "analysis trajectory=%s reference=%s overlay=%s samples=%d reverse_samples=%d lap_time=%.2f"
        % (args.trajectory, reference_path, overlay_path, len(rows), reverse_samples, args.lap_time)
    )


if __name__ == "__main__":
    main()
