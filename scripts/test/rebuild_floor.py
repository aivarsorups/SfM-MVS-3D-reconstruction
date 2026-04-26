import argparse
import os
import math
import numpy as np
import open3d as o3d

from scipy.spatial import Delaunay
from shapely.geometry import Point, Polygon, MultiPolygon
from shapely.ops import unary_union


# ============================================================
# BASIC HELPERS
# ============================================================

def normalize_plane(plane):
    plane = np.asarray(plane, dtype=float)
    n = plane[:3]
    d = plane[3]

    norm = np.linalg.norm(n)
    if norm == 0:
        raise ValueError("Zero plane normal")

    n = n / norm
    d = d / norm

    return np.array([n[0], n[1], n[2], d], dtype=float)


def vertical_axis(vertical_axis_index):
    axis = np.zeros(3)
    axis[vertical_axis_index] = 1.0
    return axis


def classify_plane(plane, vertical_axis_index):
    plane = normalize_plane(plane)
    n = plane[:3]

    alignment = abs(np.dot(n, vertical_axis(vertical_axis_index)))

    if alignment > 0.85:
        return "horizontal"
    elif alignment < 0.25:
        return "wall"

    return "other"


def cloud_mean_height(pcd, vertical_axis_index):
    pts = np.asarray(pcd.points)
    if len(pts) == 0:
        return 0.0
    return float(np.mean(pts[:, vertical_axis_index]))


def has_colors(pcd):
    return pcd.has_colors() and len(pcd.colors) == len(pcd.points)


def signed_distance_to_plane(points, plane):
    plane = normalize_plane(plane)
    n = plane[:3]
    d = plane[3]
    return points @ n + d


def project_points_to_plane(points, plane):
    plane = normalize_plane(plane)
    n = plane[:3]
    d = plane[3]

    signed_dist = points @ n + d
    return points - np.outer(signed_dist, n)


def compute_plane_basis(points, normal):
    center = np.mean(points, axis=0)
    centered = points - center
    centered_on_plane = centered - np.outer(centered @ normal, normal)

    cov = np.cov(centered_on_plane.T)
    eigvals, eigvecs = np.linalg.eigh(cov)

    u = eigvecs[:, np.argmax(eigvals)]
    u = u - np.dot(u, normal) * normal

    if np.linalg.norm(u) < 1e-8:
        temp = np.array([1.0, 0.0, 0.0])
        if abs(np.dot(temp, normal)) > 0.9:
            temp = np.array([0.0, 0.0, 1.0])
        u = temp - np.dot(temp, normal) * normal

    u = u / np.linalg.norm(u)

    v = np.cross(normal, u)
    v = v / np.linalg.norm(v)

    return center, u, v


def make_2d_cloud(xy):
    pts3 = np.zeros((len(xy), 3), dtype=float)
    pts3[:, 0] = xy[:, 0]
    pts3[:, 1] = xy[:, 1]

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(pts3)
    return pcd


def interpolate_color(old_colors, neighbor_indices, neighbor_distances):
    idx = np.asarray(neighbor_indices, dtype=int)
    d2 = np.asarray(neighbor_distances, dtype=float)

    if len(idx) == 0:
        return np.array([0.5, 0.5, 0.5])

    weights = 1.0 / (d2 + 1e-8)
    weights = weights / np.sum(weights)

    return np.sum(old_colors[idx] * weights[:, None], axis=0)


def remove_if_exists(path):
    if os.path.exists(path):
        os.remove(path)


# ============================================================
# ARGUMENTS
# ============================================================

def parse_args():
    parser = argparse.ArgumentParser()

    parser.add_argument("--input", required=True)
    parser.add_argument("--output", required=True)

    parser.add_argument("--vertical-axis", type=int, default=1)

    # Plane detection
    parser.add_argument("--voxel-size", type=float, default=0.03)
    parser.add_argument("--max-planes", type=int, default=15)
    parser.add_argument("--distance-threshold", type=float, default=0.04)
    parser.add_argument("--ransac-iterations", type=int, default=3000)
    parser.add_argument("--min-plane-points", type=int, default=2500)

    # Old floor extraction
    parser.add_argument("--floor-cut-distance", type=float, default=0.07)
    parser.add_argument("--floor-height-band", type=float, default=0.30)

    # Floor grid
    parser.add_argument("--grid-step", type=float, default=0.02)
    parser.add_argument("--color-neighbors", type=int, default=6)
    parser.add_argument("--max-grid-vertices", type=int, default=3_000_000)

    # Boundary from old floor
    parser.add_argument("--alpha", type=float, default=0.60)
    parser.add_argument("--boundary-buffer-multiplier", type=float, default=2.0)

    # Height fixing
    parser.add_argument("--floor-height-offset", type=float, default=0.0)
    parser.add_argument("--snap-floor-to-walls", action="store_true")
    parser.add_argument("--wall-bottom-band", type=float, default=0.50)
    parser.add_argument("--wall-bottom-percentile", type=float, default=2.0)

    return parser.parse_args()


# ============================================================
# PLANE DETECTION
# ============================================================

def detect_planes(original_pcd, args):
    print("Creating downsampled cloud for plane detection only...")

    detection_pcd = original_pcd.voxel_down_sample(args.voxel_size)

    detection_pcd, _ = detection_pcd.remove_statistical_outlier(
        nb_neighbors=30,
        std_ratio=2.0
    )

    print("Detection cloud points:", len(detection_pcd.points))

    remaining = detection_pcd
    planes = []

    for i in range(args.max_planes):
        if len(remaining.points) < args.min_plane_points:
            break

        plane_model, inliers = remaining.segment_plane(
            distance_threshold=args.distance_threshold,
            ransac_n=3,
            num_iterations=args.ransac_iterations
        )

        if len(inliers) < args.min_plane_points:
            break

        plane_model = normalize_plane(plane_model)

        plane_cloud = remaining.select_by_index(inliers)
        remaining = remaining.select_by_index(inliers, invert=True)

        ptype = classify_plane(plane_model, args.vertical_axis)
        height = cloud_mean_height(plane_cloud, args.vertical_axis)

        planes.append({
            "index": i,
            "model": plane_model,
            "cloud": plane_cloud,
            "type": ptype,
            "height": height,
            "num_points": len(inliers),
        })

    return planes


def select_floor_and_ceiling(planes):
    horizontal = [p for p in planes if p["type"] == "horizontal"]

    if len(horizontal) < 2:
        raise RuntimeError("Need at least two horizontal planes to detect floor and ceiling.")

    floor = min(horizontal, key=lambda p: p["height"])
    ceiling = max(horizontal, key=lambda p: p["height"])

    return floor, ceiling


def print_planes(planes, floor=None, ceiling=None):
    print()
    print("Detected planes:")

    for p in planes:
        label = ""

        if floor is not None and p is floor:
            label = " <-- SELECTED FLOOR"
        elif ceiling is not None and p is ceiling:
            label = " <-- SELECTED CEILING"

        print(
            f"Plane {p['index']}: "
            f"type={p['type']}, "
            f"height={p['height']:.3f}, "
            f"points={p['num_points']}, "
            f"model={p['model']}"
            f"{label}"
        )


# ============================================================
# FLOOR EXTRACTION
# ============================================================

def extract_old_floor(original_pcd, floor, args):
    points = np.asarray(original_pcd.points)
    heights = points[:, args.vertical_axis]

    floor_plane = normalize_plane(floor["model"])
    floor_abs_dist = np.abs(signed_distance_to_plane(points, floor_plane))

    floor_height = floor["height"]

    low_enough = heights < (floor_height + args.floor_height_band)
    near_plane = floor_abs_dist < args.floor_cut_distance

    floor_mask = low_enough & near_plane

    floor_indices = np.where(floor_mask)[0]
    old_floor_cloud = original_pcd.select_by_index(floor_indices.tolist())

    print()
    print("Old floor extracted:")
    print("  Old floor points:", len(old_floor_cloud.points))
    print("  Floor height:", floor_height)
    print("  Distance threshold:", args.floor_cut_distance)
    print("  Height threshold:", floor_height + args.floor_height_band)

    return old_floor_cloud


# ============================================================
# ALPHA SHAPE BOUNDARY
# ============================================================

def alpha_shape_2d(points_2d, alpha):
    points_2d = np.asarray(points_2d, dtype=float)

    if len(points_2d) < 4:
        return Polygon(points_2d).convex_hull

    tri = Delaunay(points_2d)
    triangles = points_2d[tri.simplices]

    polygons = []

    for triangle in triangles:
        pa, pb, pc = triangle

        a = np.linalg.norm(pb - pc)
        b = np.linalg.norm(pa - pc)
        c = np.linalg.norm(pa - pb)

        s = (a + b + c) / 2.0
        area_sq = s * (s - a) * (s - b) * (s - c)

        if area_sq <= 1e-12:
            continue

        area = math.sqrt(area_sq)
        circum_r = (a * b * c) / (4.0 * area)

        if circum_r < alpha:
            polygons.append(Polygon(triangle))

    if not polygons:
        return Polygon(points_2d).convex_hull

    shape = unary_union(polygons)

    if isinstance(shape, MultiPolygon):
        shape = max(shape.geoms, key=lambda p: p.area)

    return shape.buffer(0)


def downsample_2d_for_boundary(points_2d, cell_size):
    points_2d = np.asarray(points_2d, dtype=float)

    if len(points_2d) == 0:
        return points_2d

    keys = np.floor(points_2d / cell_size).astype(np.int64)

    _, unique_indices = np.unique(
        keys,
        axis=0,
        return_index=True
    )

    return points_2d[unique_indices]


# ============================================================
# FLOOR HEIGHT FIX
# ============================================================

def compute_floor_height_offset_from_walls(floor, planes, args):
    floor_height = floor["height"]

    wall_bottom_heights = []

    for p in planes:
        if p["type"] != "wall":
            continue

        wall_points = np.asarray(p["cloud"].points)

        if len(wall_points) == 0:
            continue

        heights = wall_points[:, args.vertical_axis]

        low_mask = heights < (floor_height + args.wall_bottom_band)
        low_heights = heights[low_mask]

        if len(low_heights) == 0:
            continue

        wall_bottom_heights.extend(low_heights.tolist())

    if not wall_bottom_heights:
        print()
        print("WARNING: no wall bottom points found. Using manual floor offset.")
        return args.floor_height_offset

    wall_bottom_heights = np.asarray(wall_bottom_heights)

    target_height = np.percentile(
        wall_bottom_heights,
        args.wall_bottom_percentile
    )

    offset = target_height - floor_height

    print()
    print("Floor height snapping:")
    print("  floor height:", floor_height)
    print("  wall bottom percentile:", args.wall_bottom_percentile)
    print("  wall bottom target height:", target_height)
    print("  computed offset:", offset)

    return float(offset)


# ============================================================
# BUILD FLOOR GRID / MESH
# ============================================================

def build_floor_grid_mesh(old_floor_cloud, floor, planes, args):
    old_points = np.asarray(old_floor_cloud.points)

    if len(old_points) == 0:
        raise RuntimeError("Old floor cloud is empty.")

    if has_colors(old_floor_cloud):
        old_colors = np.asarray(old_floor_cloud.colors)
    else:
        print("WARNING: old floor has no colors. Using gray.")
        old_colors = np.tile(np.array([[0.5, 0.5, 0.5]]), (len(old_points), 1))

    floor_plane = normalize_plane(floor["model"])
    floor_normal = floor_plane[:3]

    projected_old = project_points_to_plane(old_points, floor_plane)

    center, u, v = compute_plane_basis(projected_old, floor_normal)

    rel = projected_old - center
    old_x = rel @ u
    old_y = rel @ v
    old_xy = np.column_stack([old_x, old_y])

    old_xy_cloud = make_2d_cloud(old_xy)
    old_kdtree = o3d.geometry.KDTreeFlann(old_xy_cloud)

    # For boundary speed
    boundary_cell_size = max(args.grid_step * 3.0, 0.05)
    boundary_xy = downsample_2d_for_boundary(old_xy, boundary_cell_size)

    print()
    print("Building floor boundary:")
    print("  old floor points:", len(old_xy))
    print("  boundary points:", len(boundary_xy))
    print("  alpha:", args.alpha)
    print("  grid step:", args.grid_step)

    floor_polygon = alpha_shape_2d(boundary_xy, args.alpha)

    if floor_polygon.is_empty:
        raise RuntimeError("Floor polygon is empty. Increase --alpha.")

    # Fill holes in polygon
    if hasattr(floor_polygon, "exterior"):
        floor_polygon = Polygon(floor_polygon.exterior)

    boundary_buffer = args.grid_step * args.boundary_buffer_multiplier
    floor_polygon = floor_polygon.buffer(boundary_buffer).buffer(0)

    if floor_polygon.is_empty:
        raise RuntimeError("Floor polygon became empty after buffer.")

    minx, miny, maxx, maxy = floor_polygon.bounds

    xs = np.arange(minx, maxx + args.grid_step, args.grid_step)
    ys = np.arange(miny, maxy + args.grid_step, args.grid_step)

    nx = len(xs)
    ny = len(ys)

    candidate_count = nx * ny

    print()
    print("Floor grid:")
    print("  polygon area:", floor_polygon.area)
    print("  bounds:", floor_polygon.bounds)
    print("  grid:", nx, "x", ny)
    print("  candidate vertices:", candidate_count)

    if candidate_count > args.max_grid_vertices:
        raise RuntimeError(
            f"Too many candidate grid vertices: {candidate_count}. "
            f"Increase --grid-step or --max-grid-vertices."
        )

    if args.snap_floor_to_walls:
        floor_height_offset = compute_floor_height_offset_from_walls(
            floor,
            planes,
            args
        )
    else:
        floor_height_offset = args.floor_height_offset

    print()
    print("Applied floor height offset:", floor_height_offset)

    vertices = []
    colors = []
    index_map = -np.ones((nx, ny), dtype=int)

    accepted = 0
    rejected = 0

    for i, xx in enumerate(xs):
        for j, yy in enumerate(ys):
            p2 = Point(float(xx), float(yy))

            if not floor_polygon.covers(p2):
                rejected += 1
                continue

            query = np.array([xx, yy, 0.0], dtype=float)

            k, idx, dist = old_kdtree.search_knn_vector_3d(
                query,
                args.color_neighbors
            )

            if k == 0:
                rejected += 1
                continue

            p3 = center + xx * u + yy * v
            p3 = project_points_to_plane(p3.reshape(1, 3), floor_plane)[0]

            # ВАЖНО: поднимаем / опускаем пол по вертикальной оси
            p3[args.vertical_axis] += floor_height_offset

            color = interpolate_color(old_colors, idx, dist)

            index_map[i, j] = len(vertices)
            vertices.append(p3)
            colors.append(color)
            accepted += 1

    print()
    print("Grid points:")
    print("  accepted:", accepted)
    print("  rejected:", rejected)

    vertices = np.asarray(vertices, dtype=float)
    colors = np.asarray(colors, dtype=float)

    triangles = []

    for i in range(nx - 1):
        for j in range(ny - 1):
            a = index_map[i, j]
            b = index_map[i + 1, j]
            c = index_map[i + 1, j + 1]
            d = index_map[i, j + 1]

            if a >= 0 and b >= 0 and c >= 0 and d >= 0:
                triangles.append([a, b, c])
                triangles.append([a, c, d])
                continue

            ids = [a, b, c, d]
            valid_ids = [idx for idx in ids if idx >= 0]

            if len(valid_ids) == 3:
                triangles.append(valid_ids)

    triangles = np.asarray(triangles, dtype=np.int32)

    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(vertices)
    mesh.triangles = o3d.utility.Vector3iVector(triangles)
    mesh.vertex_colors = o3d.utility.Vector3dVector(colors)
    mesh.compute_vertex_normals()

    grid_points = o3d.geometry.PointCloud()
    grid_points.points = o3d.utility.Vector3dVector(vertices)
    grid_points.colors = o3d.utility.Vector3dVector(colors)

    print()
    print("Generated floor:")
    print("  grid points:", len(vertices))
    print("  mesh triangles:", len(triangles))

    return mesh, grid_points, floor_height_offset


# ============================================================
# MAIN
# ============================================================

def main():
    args = parse_args()

    os.makedirs(args.output, exist_ok=True)

    base_name = os.path.splitext(os.path.basename(args.input))[0]

    output_old_floor = os.path.join(args.output, f"{base_name}_old_floor_only.ply")
    output_grid_points = os.path.join(args.output, f"{base_name}_floor_grid_points.ply")
    output_mesh_ply = os.path.join(args.output, f"{base_name}_floor_grid_mesh.ply")
    output_mesh_obj = os.path.join(args.output, f"{base_name}_floor_grid_mesh.obj")

    print("Loading:")
    print(" ", args.input)

    original_pcd = o3d.io.read_point_cloud(args.input)

    if original_pcd.is_empty():
        raise RuntimeError("Input point cloud is empty or path is wrong.")

    print("Original points:", len(original_pcd.points))
    print("Has colors:", original_pcd.has_colors())

    planes = detect_planes(original_pcd, args)

    floor, ceiling = select_floor_and_ceiling(planes)
    print_planes(planes, floor=floor, ceiling=ceiling)

    old_floor = extract_old_floor(original_pcd, floor, args)

    floor_mesh, floor_grid_points, applied_offset = build_floor_grid_mesh(
        old_floor,
        floor,
        planes,
        args
    )

    for path in [
        output_old_floor,
        output_grid_points,
        output_mesh_ply,
        output_mesh_obj,
    ]:
        remove_if_exists(path)

    o3d.io.write_point_cloud(output_old_floor, old_floor)
    o3d.io.write_point_cloud(output_grid_points, floor_grid_points)

    o3d.io.write_triangle_mesh(
        output_mesh_ply,
        floor_mesh,
        write_vertex_colors=True
    )

    o3d.io.write_triangle_mesh(
        output_mesh_obj,
        floor_mesh,
        write_vertex_normals=True,
        write_vertex_colors=True,
        write_triangle_uvs=False
    )

    print()
    print("Saved:")
    print(" ", output_old_floor)
    print(" ", output_grid_points)
    print(" ", output_mesh_ply)
    print(" ", output_mesh_obj)

    print()
    print("Applied floor height offset:", applied_offset)
    print()
    print("Note:")
    print("  Use .ply for colors. OBJ viewers often ignore vertex colors.")


if __name__ == "__main__":
    main()