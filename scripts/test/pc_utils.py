import os
import copy
import numpy as np
import open3d as o3d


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


def detect_planes(
    original_pcd,
    vertical_axis_index=1,
    detection_voxel_size=0.03,
    max_planes=15,
    ransac_distance_threshold=0.04,
    ransac_n=3,
    ransac_iterations=3000,
    min_plane_points=2500,
):
    print("Creating downsampled cloud for plane detection only...")

    detection_pcd = original_pcd.voxel_down_sample(detection_voxel_size)

    detection_pcd, _ = detection_pcd.remove_statistical_outlier(
        nb_neighbors=30,
        std_ratio=2.0
    )

    print("Detection cloud points:", len(detection_pcd.points))

    remaining = detection_pcd
    planes = []

    for i in range(max_planes):
        if len(remaining.points) < min_plane_points:
            break

        plane_model, inliers = remaining.segment_plane(
            distance_threshold=ransac_distance_threshold,
            ransac_n=ransac_n,
            num_iterations=ransac_iterations
        )

        if len(inliers) < min_plane_points:
            break

        plane_model = normalize_plane(plane_model)

        plane_cloud = remaining.select_by_index(inliers)
        remaining = remaining.select_by_index(inliers, invert=True)

        ptype = classify_plane(plane_model, vertical_axis_index)
        height = cloud_mean_height(plane_cloud, vertical_axis_index)

        planes.append({
            "index": i,
            "model": plane_model,
            "cloud": plane_cloud,
            "type": ptype,
            "height": height,
            "num_points": len(inliers),
        })

    return planes, remaining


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


def make_debug_planes_cloud(planes, floor=None, ceiling=None):
    debug = o3d.geometry.PointCloud()

    for p in planes:
        c = copy.deepcopy(p["cloud"])

        if floor is not None and p is floor:
            c.paint_uniform_color([0.0, 0.8, 0.0])
        elif ceiling is not None and p is ceiling:
            c.paint_uniform_color([1.0, 0.4, 0.0])
        elif p["type"] == "wall":
            c.paint_uniform_color([0.1, 0.4, 1.0])
        elif p["type"] == "horizontal":
            c.paint_uniform_color([0.6, 0.2, 1.0])
        else:
            c.paint_uniform_color([0.6, 0.6, 0.6])

        debug += c

    return debug


def remove_if_exists(path):
    if os.path.exists(path):
        os.remove(path)