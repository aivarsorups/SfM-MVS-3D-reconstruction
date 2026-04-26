import open3d as o3d
import numpy as np
import os


# ============================================================
# PATHS
# ============================================================

INPUT_PATH = r"C:\SVN\Project\src\main\resources\mag_test_video\room_v1t.ply"

OUTPUT_DIR = r"C:\SVN\Project\output"
OUTPUT_WITHOUT_CEILING = os.path.join(OUTPUT_DIR, "room_v1_original_without_ceiling.ply")
OUTPUT_CEILING_ONLY = os.path.join(OUTPUT_DIR, "room_v1_original_ceiling_only.ply")
OUTPUT_DEBUG_DETECTION = os.path.join(OUTPUT_DIR, "debug_ceiling_detection_downsampled.ply")


# ============================================================
# SETTINGS
# ============================================================

# По твоим логам вертикальная ось — Y:
# floor normal ~= [0, 1, 0]
VERTICAL_AXIS_INDEX = 1  # 0=X, 1=Y, 2=Z

# Используется ТОЛЬКО для поиска потолка, не для финального сохранения
DETECTION_VOXEL_SIZE = 0.03

# Поиск плоскостей
MAX_PLANES = 15
RANSAC_DISTANCE_THRESHOLD = 0.04
RANSAC_N = 3
RANSAC_ITERATIONS = 3000
MIN_PLANE_POINTS = 2500

# Вырезание потолка из ОРИГИНАЛА
# Чем больше — тем больше потолка удалит.
CUT_DISTANCE_TO_PLANE = 0.15

# Удалять только точки в верхней зоне комнаты.
# 0.35 значит: удалить точки, которые не ниже чем на 35 см от найденной высоты потолка.
CEILING_HEIGHT_BAND = 0.35

# Если True, сохраняем оригинальные цвета точек.
# Если False, красим потолок оранжевым для проверки.
KEEP_ORIGINAL_COLORS = True


# ============================================================
# HELPERS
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


def vertical_axis():
    axis = np.zeros(3)
    axis[VERTICAL_AXIS_INDEX] = 1.0
    return axis


def classify_plane(plane):
    plane = normalize_plane(plane)
    n = plane[:3]

    alignment = abs(np.dot(n, vertical_axis()))

    if alignment > 0.85:
        return "horizontal"
    elif alignment < 0.25:
        return "wall"
    return "other"


def cloud_mean_height(pcd):
    pts = np.asarray(pcd.points)
    if len(pts) == 0:
        return 0.0
    return float(np.mean(pts[:, VERTICAL_AXIS_INDEX]))


def detect_ceiling_plane(original_pcd):
    """
    Ищет потолок на downsampled-копии,
    но НЕ возвращает downsampled облако как финальный результат.
    """
    print("Creating downsampled cloud for detection only...")
    detection_pcd = original_pcd.voxel_down_sample(DETECTION_VOXEL_SIZE)

    detection_pcd, _ = detection_pcd.remove_statistical_outlier(
        nb_neighbors=30,
        std_ratio=2.0
    )

    print("Detection cloud points:", len(detection_pcd.points))

    remaining = detection_pcd
    planes = []

    for i in range(MAX_PLANES):
        if len(remaining.points) < MIN_PLANE_POINTS:
            break

        plane_model, inliers = remaining.segment_plane(
            distance_threshold=RANSAC_DISTANCE_THRESHOLD,
            ransac_n=RANSAC_N,
            num_iterations=RANSAC_ITERATIONS
        )

        if len(inliers) < MIN_PLANE_POINTS:
            break

        plane_model = normalize_plane(plane_model)

        plane_cloud = remaining.select_by_index(inliers)
        remaining = remaining.select_by_index(inliers, invert=True)

        ptype = classify_plane(plane_model)
        height = cloud_mean_height(plane_cloud)

        planes.append({
            "index": i,
            "model": plane_model,
            "cloud": plane_cloud,
            "type": ptype,
            "height": height,
            "num_points": len(inliers),
        })

    # Среди горизонтальных берём самую верхнюю как потолок
    horizontal = [p for p in planes if p["type"] == "horizontal"]

    if not horizontal:
        raise RuntimeError("No horizontal planes detected. Cannot find ceiling.")

    ceiling = max(horizontal, key=lambda p: p["height"])

    print()
    print("Detected planes:")
    for p in planes:
        label = " <-- SELECTED CEILING" if p is ceiling else ""
        print(
            f"Plane {p['index']}: "
            f"type={p['type']}, "
            f"height={p['height']:.3f}, "
            f"points={p['num_points']}, "
            f"model={p['model']}"
            f"{label}"
        )

    # debug cloud только для проверки, не финальный результат
    debug = o3d.geometry.PointCloud()
    for p in planes:
        c = o3d.geometry.PointCloud(p["cloud"])
        if p is ceiling:
            c.paint_uniform_color([1.0, 0.4, 0.0])
        elif p["type"] == "horizontal":
            c.paint_uniform_color([0.4, 0.2, 1.0])
        elif p["type"] == "wall":
            c.paint_uniform_color([0.1, 0.4, 1.0])
        else:
            c.paint_uniform_color([0.6, 0.6, 0.6])
        debug += c

    return ceiling, debug


def copy_cloud_by_indices(pcd, indices):
    return pcd.select_by_index(indices.tolist())


def remove_ceiling_from_original(original_pcd, ceiling):
    """
    Вырезает потолок из полного original_pcd.
    Здесь НЕ используется downsampled cloud.
    """
    points = np.asarray(original_pcd.points)
    plane = normalize_plane(ceiling["model"])
    n = plane[:3]
    d = plane[3]

    signed_dist = points @ n + d
    abs_dist = np.abs(signed_dist)

    heights = points[:, VERTICAL_AXIS_INDEX]
    ceiling_height = ceiling["height"]

    high_enough = heights > (ceiling_height - CEILING_HEIGHT_BAND)
    near_plane = abs_dist < CUT_DISTANCE_TO_PLANE

    ceiling_mask = high_enough & near_plane

    ceiling_indices = np.where(ceiling_mask)[0]
    rest_indices = np.where(~ceiling_mask)[0]

    ceiling_cloud = original_pcd.select_by_index(ceiling_indices.tolist())
    rest_cloud = original_pcd.select_by_index(rest_indices.tolist())

    print()
    print("Original cutting stats:")
    print("  Original points:", len(original_pcd.points))
    print("  Ceiling points removed:", len(ceiling_cloud.points))
    print("  Remaining original points:", len(rest_cloud.points))
    print("  Check sum:", len(ceiling_cloud.points) + len(rest_cloud.points))
    print("  Ceiling detected height:", ceiling_height)
    print("  Height cut: y >", ceiling_height - CEILING_HEIGHT_BAND)
    print("  Distance cut:", CUT_DISTANCE_TO_PLANE)

    return ceiling_cloud, rest_cloud


def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    print("Loading ORIGINAL point cloud:")
    print(" ", INPUT_PATH)

    original_pcd = o3d.io.read_point_cloud(INPUT_PATH)

    if original_pcd.is_empty():
        raise RuntimeError("Input point cloud is empty or path is wrong.")

    print("Original points:", len(original_pcd.points))

    ceiling, debug_detection = detect_ceiling_plane(original_pcd)

    print()
    print("Removing ceiling from ORIGINAL full-resolution cloud...")
    ceiling_cloud, rest_cloud = remove_ceiling_from_original(original_pcd, ceiling)

    # Сохраняем debug downsampled detection
    o3d.io.write_point_cloud(OUTPUT_DEBUG_DETECTION, debug_detection)

    # Сохраняем именно полное оригинальное облако минус потолок
    if not KEEP_ORIGINAL_COLORS:
        ceiling_cloud.paint_uniform_color([1.0, 0.4, 0.0])
        rest_cloud.paint_uniform_color([0.65, 0.65, 0.65])

    o3d.io.write_point_cloud(OUTPUT_CEILING_ONLY, ceiling_cloud)
    o3d.io.write_point_cloud(OUTPUT_WITHOUT_CEILING, rest_cloud)

    print()
    print("Saved:")
    print(" ", OUTPUT_WITHOUT_CEILING)
    print(" ", OUTPUT_CEILING_ONLY)
    print(" ", OUTPUT_DEBUG_DETECTION)

    print()
    print("IMPORTANT:")
    print("Open this file, not the old one:")
    print(" ", OUTPUT_WITHOUT_CEILING)


if __name__ == "__main__":
    main()