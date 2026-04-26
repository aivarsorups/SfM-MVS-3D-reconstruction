import open3d as o3d
import numpy as np
import os


# ============================================================
# PATHS
# ============================================================

INPUT_PATH = r"C:\SVN\Project\src\main\resources\mag_test_video\room_v1t.ply"

OUTPUT_DIR = r"C:\SVN\Project\output"
base_name = os.path.splitext(os.path.basename(INPUT_PATH))[0]

OUTPUT_OLD_FLOOR = os.path.join(
    OUTPUT_DIR,
    f"{base_name}_old_floor_for_grid.ply"
)

OUTPUT_GRID_POINTS = os.path.join(
    OUTPUT_DIR,
    f"{base_name}_floor_grid_points.ply"
)

OUTPUT_GRID_MESH_PLY = os.path.join(
    OUTPUT_DIR,
    f"{base_name}_floor_grid_mesh.ply"
)

OUTPUT_GRID_MESH_OBJ = os.path.join(
    OUTPUT_DIR,
    f"{base_name}_floor_grid_mesh.obj"
)


# ============================================================
# SETTINGS
# ============================================================

# По твоим логам вертикальная ось — Y.
VERTICAL_AXIS_INDEX = 1  # 0=X, 1=Y, 2=Z

# Для поиска пола
DETECTION_VOXEL_SIZE = 0.03

# RANSAC для поиска плоскости пола
MAX_PLANES = 15
RANSAC_DISTANCE_THRESHOLD = 0.04
RANSAC_N = 3
RANSAC_ITERATIONS = 3000
MIN_PLANE_POINTS = 2500

# Какой слой считать старым полом
FLOOR_REMOVE_DISTANCE = 0.07
FLOOR_HEIGHT_BAND = 0.30

# Шаг регулярной сетки пола.
# 0.05 = 5 см
# 0.03 = 3 см
# 0.02 = 2 см
GRID_STEP = 0.01

# Границы прямоугольника берём по percentiles, чтобы убрать дальние выбросы.
BOUNDS_PERCENTILE_LOW = 0.0
BOUNDS_PERCENTILE_HIGH = 100.0

# Цвет новой вершины mesh берём от k ближайших старых точек пола.
COLOR_K_NEIGHBORS = 6

# Если True, прямоугольник будет полный.
# Если False, можно сделать маску, чтобы не заливать огромные пустоты.
FULL_RECTANGLE = True

# Используется только если FULL_RECTANGLE = False.
# Новая grid-вершина сохраняется, только если рядом есть старые точки пола.
MAX_DISTANCE_TO_OLD_FLOOR_2D = 0.25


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


def has_colors(pcd):
    return pcd.has_colors() and len(pcd.colors) == len(pcd.points)


def project_points_to_plane(points, plane):
    plane = normalize_plane(plane)
    n = plane[:3]
    d = plane[3]

    signed_dist = points @ n + d
    projected = points - np.outer(signed_dist, n)

    return projected


def compute_plane_basis(points, normal):
    """
    Создаём локальные оси u/v на плоскости пола.
    """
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


# ============================================================
# FLOOR DETECTION
# ============================================================

def detect_floor_plane(original_pcd):
    print("Creating downsampled cloud for floor detection only...")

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

    horizontal = [p for p in planes if p["type"] == "horizontal"]

    if not horizontal:
        raise RuntimeError("No horizontal planes detected. Cannot find floor.")

    floor = min(horizontal, key=lambda p: p["height"])

    print()
    print("Detected planes:")
    for p in planes:
        label = " <-- SELECTED FLOOR" if p is floor else ""
        print(
            f"Plane {p['index']}: "
            f"type={p['type']}, "
            f"height={p['height']:.3f}, "
            f"points={p['num_points']}, "
            f"model={p['model']}"
            f"{label}"
        )

    return floor


def extract_old_floor(original_pcd, floor):
    points = np.asarray(original_pcd.points)

    plane = normalize_plane(floor["model"])
    n = plane[:3]
    d = plane[3]

    signed_dist = points @ n + d
    abs_dist = np.abs(signed_dist)

    heights = points[:, VERTICAL_AXIS_INDEX]
    floor_height = floor["height"]

    low_enough = heights < (floor_height + FLOOR_HEIGHT_BAND)
    near_floor_plane = abs_dist < FLOOR_REMOVE_DISTANCE

    floor_mask = low_enough & near_floor_plane

    floor_indices = np.where(floor_mask)[0]
    old_floor_cloud = original_pcd.select_by_index(floor_indices.tolist())

    print()
    print("Old floor extracted:")
    print("  Old floor points:", len(old_floor_cloud.points))
    print("  Floor height:", floor_height)
    print("  Distance threshold:", FLOOR_REMOVE_DISTANCE)
    print("  Height threshold:", floor_height + FLOOR_HEIGHT_BAND)

    return old_floor_cloud


# ============================================================
# GRID FLOOR MESH
# ============================================================

def build_grid_floor_mesh(old_floor_cloud, floor):
    old_points = np.asarray(old_floor_cloud.points)

    if len(old_points) == 0:
        raise RuntimeError("Old floor cloud is empty.")

    if has_colors(old_floor_cloud):
        old_colors = np.asarray(old_floor_cloud.colors)
    else:
        print("WARNING: old floor has no colors. Using gray.")
        old_colors = np.tile(np.array([[0.5, 0.5, 0.5]]), (len(old_points), 1))

    plane = normalize_plane(floor["model"])
    normal = plane[:3]

    # Проецируем старый пол на идеальную плоскость,
    # чтобы новая сетка была ровной, но форма бралась от старого пола.
    projected_old = project_points_to_plane(old_points, plane)

    center, u, v = compute_plane_basis(projected_old, normal)

    rel = projected_old - center
    old_x = rel @ u
    old_y = rel @ v
    old_xy = np.column_stack([old_x, old_y])

    # Границы только для области перебора.
    # Форма всё равно будет задаваться не прямоугольником,
    # а расстоянием до реальных old_floor точек.
    xmin = np.percentile(old_x, BOUNDS_PERCENTILE_LOW)
    xmax = np.percentile(old_x, BOUNDS_PERCENTILE_HIGH)
    ymin = np.percentile(old_y, BOUNDS_PERCENTILE_LOW)
    ymax = np.percentile(old_y, BOUNDS_PERCENTILE_HIGH)

    print()
    print("Floor scan bounds:")
    print("  xmin/xmax:", xmin, xmax)
    print("  ymin/ymax:", ymin, ymax)
    print("  grid step:", GRID_STEP)

    xs = np.arange(xmin, xmax + GRID_STEP, GRID_STEP)
    ys = np.arange(ymin, ymax + GRID_STEP, GRID_STEP)

    nx = len(xs)
    ny = len(ys)

    print("  scan grid size:", nx, "x", ny)
    print("  candidate vertices:", nx * ny)

    old_xy_cloud = make_2d_cloud(old_xy)
    old_kdtree = o3d.geometry.KDTreeFlann(old_xy_cloud)

    vertices = []
    colors = []

    valid = np.zeros((nx, ny), dtype=bool)
    index_map = -np.ones((nx, ny), dtype=int)

    # ВАЖНО:
    # Чем меньше SHAPE_KEEP_RADIUS, тем точнее повторяет старую форму,
    # но тем больше дыр может остаться.
    # Чем больше — тем сильнее закрывает небольшие дырки.
    SHAPE_KEEP_RADIUS = 0.01  # 10 см

    # Для цвета используем чуть больше радиус/соседей.
    for i, xx in enumerate(xs):
        for j, yy in enumerate(ys):
            query = np.array([xx, yy, 0.0], dtype=float)

            k, idx, dist = old_kdtree.search_knn_vector_3d(
                query,
                COLOR_K_NEIGHBORS
            )

            if k == 0:
                continue

            nearest_dist = np.sqrt(dist[0])

            # Главное условие формы:
            # оставляем новую точку только если рядом был реальный старый пол.
            if nearest_dist > SHAPE_KEEP_RADIUS:
                continue

            p3 = center + xx * u + yy * v
            p3 = project_points_to_plane(p3.reshape(1, 3), plane)[0]

            color = interpolate_color(old_colors, idx, dist)

            index_map[i, j] = len(vertices)
            valid[i, j] = True

            vertices.append(p3)
            colors.append(color)

    vertices = np.asarray(vertices, dtype=float)
    colors = np.asarray(colors, dtype=float)

    triangles = []

    # Строим треугольники только там, где все 4 угла ячейки валидные.
    # Так mesh не будет заливать пустые области за пределами формы пола.
    for i in range(nx - 1):
        for j in range(ny - 1):
            a = index_map[i, j]
            b = index_map[i + 1, j]
            c = index_map[i + 1, j + 1]
            d = index_map[i, j + 1]

            if a < 0 or b < 0 or c < 0 or d < 0:
                continue

            triangles.append([a, b, c])
            triangles.append([a, c, d])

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
    print("Generated floor mesh with preserved shape:")
    print("  vertices:", len(vertices))
    print("  triangles:", len(triangles))
    print("  shape keep radius:", SHAPE_KEEP_RADIUS)

    return mesh, grid_points

# ============================================================
# MAIN
# ============================================================

def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    print("Loading:")
    print(" ", INPUT_PATH)

    original_pcd = o3d.io.read_point_cloud(INPUT_PATH)

    if original_pcd.is_empty():
        raise RuntimeError("Input point cloud is empty or path is wrong.")

    print("Original points:", len(original_pcd.points))
    print("Has colors:", original_pcd.has_colors())

    floor = detect_floor_plane(original_pcd)

    old_floor = extract_old_floor(original_pcd, floor)

    mesh, grid_points = build_grid_floor_mesh(old_floor, floor)

    o3d.io.write_point_cloud(OUTPUT_OLD_FLOOR, old_floor)
    o3d.io.write_point_cloud(OUTPUT_GRID_POINTS, grid_points)
    o3d.io.write_triangle_mesh(OUTPUT_GRID_MESH_PLY, mesh)
    o3d.io.write_triangle_mesh(OUTPUT_GRID_MESH_OBJ, mesh)

    print()
    print("Saved:")
    print(" ", OUTPUT_OLD_FLOOR)
    print(" ", OUTPUT_GRID_POINTS)
    print(" ", OUTPUT_GRID_MESH_PLY)
    print(" ", OUTPUT_GRID_MESH_OBJ)


if __name__ == "__main__":
    main()