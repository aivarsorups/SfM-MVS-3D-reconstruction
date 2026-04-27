from pathlib import Path
import argparse

import open3d as o3d


def parse_args():
    parser = argparse.ArgumentParser(description="Create alpha shape mesh from point cloud.")

    parser.add_argument(
        "--input_path",
        type=Path,
        help="Path to input point cloud, for example fused.ply"
    )

    parser.add_argument(
        "--voxel-size",
        type=float,
        default=0.003,
        help="Voxel size for downsampling. Default: 0.003"
    )

    parser.add_argument(
        "--alpha",
        type=float,
        default=None,
        help="Alpha value for alpha shape. Default: voxel_size * 3.5"
    )

    parser.add_argument(
        "--max-nn",
        type=int,
        default=30,
        help="Max nearest neighbours for normal estimation. Default: 30"
    )

    parser.add_argument(
        "--show",
        action="store_true",
        help="Show result in Open3D viewer"
    )

    parser.add_argument(
            "--output",
            type=Path,
            help="Path to output point cloud, for example fused.ply"
    )

    return parser.parse_args()


def main():
    args = parse_args()

    INPUT_PATH = args.input_path
    OUTPUT = args.output
    VOXEL_SIZE = args.voxel_size
    NORMAL_RADIUS = VOXEL_SIZE * 6.0
    MAX_NN = args.max_nn
    ALPHA = args.alpha if args.alpha is not None else VOXEL_SIZE * 3.5
    SHOW_RESULT = args.show

    if not INPUT_PATH.exists():
        raise FileNotFoundError(f"Input point cloud not found: {INPUT_PATH}")

    output_mesh_path = OUTPUT.with_name(
        f"{INPUT_PATH.stem}_alpha_mesh_normals.obj"
    )

    output_pcd_path = OUTPUT.with_name(
        f"{INPUT_PATH.stem}_downsampled_with_normals.ply"
    )

    print("Loading point cloud:")
    print(INPUT_PATH)

    pcd = o3d.io.read_point_cloud(str(INPUT_PATH))

    if pcd.is_empty():
        raise RuntimeError("Point cloud is empty or could not be loaded.")

    print(f"Original points: {len(pcd.points)}")

    print(f"Downsampling with voxel_size = {VOXEL_SIZE}")

    pcd_ds = pcd.voxel_down_sample(voxel_size=VOXEL_SIZE)

    print(f"Downsampled points: {len(pcd_ds.points)}")

    print("Removing statistical outliers...")

    pcd_ds, ind = pcd_ds.remove_statistical_outlier(
        nb_neighbors=30,
        std_ratio=2.0
    )

    print(f"After statistical outlier removal: {len(pcd_ds.points)}")

    print("Estimating point cloud normals...")

    pcd_ds.estimate_normals(
        search_param=o3d.geometry.KDTreeSearchParamHybrid(
            radius=NORMAL_RADIUS,
            max_nn=MAX_NN
        )
    )

    print("Orienting point cloud normals...")

    try:
        pcd_ds.orient_normals_consistent_tangent_plane(k=MAX_NN)
    except Exception as e:
        print("Warning: could not orient point cloud normals consistently.")
        print(e)

    print("Point cloud has normals:", pcd_ds.has_normals())

    o3d.io.write_point_cloud(str(output_pcd_path), pcd_ds)
    print("Downsampled point cloud with normals saved to:")
    print(output_pcd_path)

    print(f"Creating alpha shape mesh with alpha = {ALPHA}")

    mesh = o3d.geometry.TriangleMesh.create_from_point_cloud_alpha_shape(
        pcd_ds,
        ALPHA
    )

    if mesh.is_empty():
        raise RuntimeError("Alpha shape mesh is empty. Try increasing ALPHA.")

    print(f"Mesh vertices: {len(mesh.vertices)}")
    print(f"Mesh triangles: {len(mesh.triangles)}")

    print("Cleaning mesh...")

    mesh.remove_duplicated_vertices()
    mesh.remove_duplicated_triangles()
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    mesh.remove_non_manifold_edges()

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

    mesh.compute_triangle_normals()
    mesh.compute_vertex_normals()

    print("Mesh has triangle normals:", mesh.has_triangle_normals())
    print("Mesh has vertex normals:", mesh.has_vertex_normals())

    success = o3d.io.write_triangle_mesh(
        str(output_mesh_path),
        mesh,
        write_vertex_normals=True,
        write_triangle_uvs=False
    )

    if success:
        print("Mesh saved to:")
        print(output_mesh_path)
    else:
        raise RuntimeError("Failed to save mesh.")

    if SHOW_RESULT:
        o3d.visualization.draw_geometries(
            [mesh],
            mesh_show_back_face=True
        )


if __name__ == "__main__":
    main()