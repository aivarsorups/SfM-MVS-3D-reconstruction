from pathlib import Path
import pymeshlab


input_mesh = Path(r"C:\SVN\Project\src\main\resources\reconstruction_workspace\mesh\mesh_alpha.obj")
output_mesh = input_mesh.with_name(input_mesh.stem + "_manifold_holes_filled.obj")


ms = pymeshlab.MeshSet()
ms.load_new_mesh(str(input_mesh))

print("Loaded:", input_mesh)


# =========================
# 1. Basic cleanup
# =========================

print("Basic cleanup...")

try:
    ms.meshing_remove_duplicate_vertices()
except Exception as e:
    print("remove_duplicate_vertices failed:", e)

try:
    ms.meshing_remove_duplicate_faces()
except Exception as e:
    print("remove_duplicate_faces failed:", e)

try:
    ms.meshing_remove_null_faces()
except Exception as e:
    print("remove_null_faces failed:", e)

try:
    ms.meshing_remove_unreferenced_vertices()
except Exception as e:
    print("remove_unreferenced_vertices failed:", e)


# =========================
# 2. Repair non-manifold topology
# =========================

print("Repairing non-manifold vertices...")

try:
    ms.meshing_repair_non_manifold_vertices()
except Exception as e:
    print("meshing_repair_non_manifold_vertices failed:", e)


print("Repairing non-manifold edges...")

try:
    ms.meshing_repair_non_manifold_edges()
except Exception as e:
    print("meshing_repair_non_manifold_edges failed:", e)


# Ещё раз чистка после ремонта
print("Cleanup after non-manifold repair...")

try:
    ms.meshing_remove_duplicate_vertices()
except Exception as e:
    print("remove_duplicate_vertices failed:", e)

try:
    ms.meshing_remove_duplicate_faces()
except Exception as e:
    print("remove_duplicate_faces failed:", e)

try:
    ms.meshing_remove_null_faces()
except Exception as e:
    print("remove_null_faces failed:", e)

try:
    ms.meshing_remove_unreferenced_vertices()
except Exception as e:
    print("remove_unreferenced_vertices failed:", e)


# =========================
# 3. Close holes
# =========================

print("Closing holes...")

for max_hole_size in [20, 50, 100, 300, 1000]:
    print(f"Trying close holes with maxholesize={max_hole_size}")

    try:
        ms.meshing_close_holes(
            maxholesize=max_hole_size,
            selfintersection=True,
            refinehole=True
        )
    except Exception as e:
        print(f"Close holes failed for maxholesize={max_hole_size}:")
        print(e)


# =========================
# 4. Recompute normals
# =========================

print("Recomputing normals...")

try:
    ms.compute_normal_per_face()
except Exception as e:
    print("compute_normal_per_face failed:", e)

try:
    ms.compute_normal_per_vertex(weightmode="By Angle")
except Exception as e:
    print("compute_normal_per_vertex failed:", e)


# =========================
# 5. Save
# =========================

ms.save_current_mesh(str(output_mesh))

print("Saved:", output_mesh)