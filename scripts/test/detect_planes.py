import argparse
import os
import open3d as o3d

from pc_utils import (
    detect_planes,
    select_floor_and_ceiling,
    print_planes,
    make_debug_planes_cloud,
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

    return parser.parse_args()


def main():
    args = parse_args()

    os.makedirs(args.output, exist_ok=True)

    base_name = os.path.splitext(os.path.basename(args.input))[0]

    output_debug = os.path.join(
        args.output,
        f"{base_name}_debug_detected_planes.ply"
    )

    print("Loading:")
    print(" ", args.input)

    original_pcd = o3d.io.read_point_cloud(args.input)

    if original_pcd.is_empty():
        raise RuntimeError("Input point cloud is empty or path is wrong.")

    print("Original points:", len(original_pcd.points))

    planes, remaining = detect_planes(
        original_pcd=original_pcd,
        vertical_axis_index=args.vertical_axis,
        detection_voxel_size=args.voxel_size,
        max_planes=args.max_planes,
        ransac_distance_threshold=args.distance_threshold,
        min_plane_points=args.min_plane_points,
    )

    floor = None
    ceiling = None

    try:
        floor, ceiling = select_floor_and_ceiling(planes)
    except RuntimeError:
        pass

    print_planes(planes, floor=floor, ceiling=ceiling)

    debug_cloud = make_debug_planes_cloud(
        planes,
        floor=floor,
        ceiling=ceiling
    )

    remove_if_exists(output_debug)
    o3d.io.write_point_cloud(output_debug, debug_cloud)

    print()
    print("Saved:")
    print(" ", output_debug)


if __name__ == "__main__":
    main()