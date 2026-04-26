import argparse
import os
import numpy as np
import open3d as o3d

from pc_utils import (
    detect_planes,
    select_floor_and_ceiling,
    print_planes,
    make_debug_planes_cloud,
    normalize_plane,
    signed_distance_to_plane,
    remove_if_exists,
)


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument("--output", required=True)

    parser.add_argument("--vertical-axis", type=int, default=1)
    parser.add_argument("--voxel-size", type=float, default=0.03)
    parser.add_argument("--max-planes", type=int, default=15)
    parser.add_argument("--distance-threshold", type=float, default=0.04)
    parser.add_argument("--min-plane-points", type=int, default=2500)

    parser.add_argument("--ceiling-cut-distance", type=float, default=0.15)
    parser.add_argument("--ceiling-height-band", type=float, default=0.35)

    return parser.parse_args()


def remove_ceiling_from_original(original_pcd, ceiling, args):
    points = np.asarray(original_pcd.points)
    heights = points[:, args.vertical_axis]

    ceiling_plane = normalize_plane(ceiling["model"])
    ceiling_abs_dist = np.abs(signed_distance_to_plane(points, ceiling_plane))

    ceiling_height = ceiling["height"]

    high_enough = heights > (ceiling_height - args.ceiling_height_band)
    near_plane = ceiling_abs_dist < args.ceiling_cut_distance

    ceiling_mask = high_enough & near_plane
    rest_mask = ~ceiling_mask

    ceiling_indices = np.where(ceiling_mask)[0]
    rest_indices = np.where(rest_mask)[0]

    ceiling_cloud = original_pcd.select_by_index(ceiling_indices.tolist())
    rest_cloud = original_pcd.select_by_index(rest_indices.tolist())

    print()
    print("Ceiling removal stats:")
    print("  Original points:", len(original_pcd.points))
    print("  Ceiling points:", len(ceiling_cloud.points))
    print("  Without ceiling:", len(rest_cloud.points))
    print("  Check sum:", len(ceiling_cloud.points) + len(rest_cloud.points))
    print("  Ceiling height:", ceiling_height)
    print("  Height cut: >", ceiling_height - args.ceiling_height_band)
    print("  Distance cut:", args.ceiling_cut_distance)

    return ceiling_cloud, rest_cloud


def main():
    args = parse_args()

    os.makedirs(args.output, exist_ok=True)

    base_name = os.path.splitext(os.path.basename(args.input))[0]

    output_ceiling = os.path.join(args.output, f"{base_name}_ceiling_only.ply")
    output_without_ceiling = os.path.join(args.output, f"{base_name}_without_ceiling.ply")
    output_debug = os.path.join(args.output, f"{base_name}_debug_ceiling_detection.ply")

    print("Loading:")
    print(" ", args.input)

    original_pcd = o3d.io.read_point_cloud(args.input)

    if original_pcd.is_empty():
        raise RuntimeError("Input point cloud is empty or path is wrong.")

    print("Original points:", len(original_pcd.points))

    planes, _ = detect_planes(
        original_pcd=original_pcd,
        vertical_axis_index=args.vertical_axis,
        detection_voxel_size=args.voxel_size,
        max_planes=args.max_planes,
        ransac_distance_threshold=args.distance_threshold,
        min_plane_points=args.min_plane_points,
    )

    floor, ceiling = select_floor_and_ceiling(planes)

    print_planes(planes, floor=floor, ceiling=ceiling)

    ceiling_cloud, rest_cloud = remove_ceiling_from_original(
        original_pcd,
        ceiling,
        args
    )

    debug_cloud = make_debug_planes_cloud(
        planes,
        floor=floor,
        ceiling=ceiling
    )

    for path in [output_ceiling, output_without_ceiling, output_debug]:
        remove_if_exists(path)

    o3d.io.write_point_cloud(output_ceiling, ceiling_cloud)
    o3d.io.write_point_cloud(output_without_ceiling, rest_cloud)
    o3d.io.write_point_cloud(output_debug, debug_cloud)

    print()
    print("Saved:")
    print(" ", output_ceiling)
    print(" ", output_without_ceiling)
    print(" ", output_debug)


if __name__ == "__main__":
    main()