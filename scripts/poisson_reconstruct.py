import pymeshlab
import sys
from pathlib import Path

# input_file = r"C:\SVN\Project\src\main\resources\reconstruction_workspace\dense\fused.ply"
# output_file = r"C:\SVN\Project\src\main\resources\reconstruction_workspace\dense\scene_poisson.obj"

input_file = r"C:\SVN\Project\src\main\resources\reconstruction_workspace\openmvs\scene_dense.ply"
output_file = r"C:\SVN\Project\src\main\resources\reconstruction_workspace\openmvs\scene_poisson.obj"

print("start")

if not Path(input_file).exists():
    print(f"ERROR: input file not found: {input_file}")
    sys.exit(3)

ms = pymeshlab.MeshSet()

print("loading")
ms.load_new_mesh(input_file)

m = ms.current_mesh()
print(f"loaded: vertices={m.vertex_number()}, faces={m.face_number()}")

print("poisson")

ms.generate_surface_reconstruction_screened_poisson()
ms.apply_coord_taubin_smoothing()

m = ms.current_mesh()
print(f"after poisson: vertices={m.vertex_number()}, faces={m.face_number()}")

print("saving")
Path(output_file).parent.mkdir(parents=True, exist_ok=True)
ms.save_current_mesh(output_file)

print("done")
sys.exit(0)