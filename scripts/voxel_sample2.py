from pathlib import Path

import open3d as o3d


# =========================
# Parameters
# =========================

INPUT_PATH = Path(r"C:\SVN\Project\src\main\resources\reconstruction_workspace\dense\fused.ply")

VOXEL_SIZE = 0.003

# Радиус для расчёта normals point cloud.
# Обычно хорошо брать 5-8 * VOXEL_SIZE.
NORMAL_RADIUS = VOXEL_SIZE * 6.0

MAX_NN = 30

# Alpha для alpha shape.
# Обычно хорошо брать 3-5 * VOXEL_SIZE.
ALPHA = VOXEL_SIZE * 3.5

SHOW_RESULT = True


# =========================
# Output paths
# =========================

output_mesh_path = INPUT_PATH.with_name(
    f"{INPUT_PATH.stem}_alpha_mesh_normals.obj"
)

output_pcd_path = INPUT_PATH.with_name(
    f"{INPUT_PATH.stem}_downsampled_with_normals.ply"
)


# =========================
# Load point cloud
# =========================

print(f"Loading point cloud:")
print(INPUT_PATH)

pcd = o3d.io.read_point_cloud(str(INPUT_PATH))

if pcd.is_empty():
    raise RuntimeError("Point cloud is empty or could not be loaded.")

print(f"Original points: {len(pcd.points)}")


# =========================
# Downsample point cloud
# =========================

print(f"Downsampling with voxel_size = {VOXEL_SIZE}")

pcd_ds = pcd.voxel_down_sample(voxel_size=VOXEL_SIZE)

print(f"Downsampled points: {len(pcd_ds.points)}")

# =========================
# Remove point cloud outliers
# =========================

print("Removing statistical outliers...")

pcd_ds, ind = pcd_ds.remove_statistical_outlier(
    nb_neighbors=30,
    std_ratio=2.0
)

print(f"After statistical outlier removal: {len(pcd_ds.points)}")

# =========================
# Compute point cloud normals
# =========================

print("Estimating point cloud normals...")

pcd_ds.estimate_normals(
    search_param=o3d.geometry.KDTreeSearchParamHybrid(
        radius=NORMAL_RADIUS,
        max_nn=MAX_NN
    )
)

# Ориентируем normals более согласованно.
# Это полезно для некоторых reconstruction-методов и для диагностики.
print("Orienting point cloud normals...")

try:
    pcd_ds.orient_normals_consistent_tangent_plane(k=MAX_NN)
except Exception as e:
    print("Warning: could not orient point cloud normals consistently.")
    print(e)

print("Point cloud has normals:", pcd_ds.has_normals())

# Опционально сохраняем point cloud с normals
o3d.io.write_point_cloud(str(output_pcd_path), pcd_ds)
print(f"Downsampled point cloud with normals saved to:")
print(output_pcd_path)


# =========================
# Build triangle mesh by Alpha Shape
# =========================

print(f"Creating alpha shape mesh with alpha = {ALPHA}")

mesh = o3d.geometry.TriangleMesh.create_from_point_cloud_alpha_shape(
    pcd_ds,
    ALPHA
)

if mesh.is_empty():
    raise RuntimeError("Alpha shape mesh is empty. Try increasing ALPHA.")

print(f"Mesh vertices: {len(mesh.vertices)}")
print(f"Mesh triangles: {len(mesh.triangles)}")


# =========================
# Clean mesh a little
# =========================

print("Cleaning mesh...")

mesh.remove_duplicated_vertices()
mesh.remove_duplicated_triangles()
mesh.remove_degenerate_triangles()
mesh.remove_unreferenced_vertices()
mesh.remove_non_manifold_edges()


# =========================
# Compute triangle mesh normals
# =========================

print("Computing triangle normals...")
mesh.compute_triangle_normals()

print("Computing vertex normals...")
mesh.compute_vertex_normals()

print("Orienting triangles...")

try:
    mesh.orient_triangles()
except Exception as e:
    print("Warning: could not orient mesh triangles.")
    print(e)

# После orient_triangles лучше пересчитать normals ещё раз
mesh.compute_triangle_normals()
mesh.compute_vertex_normals()

print("Mesh has triangle normals:", mesh.has_triangle_normals())
print("Mesh has vertex normals:", mesh.has_vertex_normals())


# =========================
# Save mesh
# =========================

success = o3d.io.write_triangle_mesh(
    str(output_mesh_path),
    mesh,
    write_vertex_normals=True,
    write_triangle_uvs=False
)

if success:
    print(f"Mesh saved to:")
    print(output_mesh_path)
else:
    print("Failed to save mesh.")


# =========================
# Visualize
# =========================

if SHOW_RESULT:
    o3d.visualization.draw_geometries(
        [mesh],
        mesh_show_back_face=True
    )