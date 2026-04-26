import open3d as o3d
import open3d.core as o3c

path = r"C:\SVN\Project\src\main\resources\reconstruction_workspace\openmvs\scene.ply"

pcd = o3d.io.read_point_cloud(path)
pcd_ds = pcd.voxel_down_sample(voxel_size=0.003)
print("Has normals")
print(pcd_ds.has_normals())

if not pcd_ds.has_normals():
    pcd_ds.estimate_normals(
        search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.02, max_nn=30)
    )
print("Normals is calculated")
alpha = 0.01
mesh_alpha = o3d.geometry.TriangleMesh.create_from_point_cloud_alpha_shape(
    pcd_ds, alpha
)

mesh_alpha.compute_vertex_normals()
#o3d.visualization.draw_geometries([mesh_alpha], mesh_show_back_face=True)
o3d.io.write_triangle_mesh(r"C:\SVN\Project\src\main\resources\mag_test_video\mesh_alpha.obj", mesh_alpha)