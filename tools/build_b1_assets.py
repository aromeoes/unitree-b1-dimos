"""Convert Unitree's B1 meshes (unitree_ros/robots/b1_description, COLLADA, ~250k faces each) into light OBJ files for
MuJoCo and the app's 3D view. Run once; the output is committed under src/unitree_b1/sim/assets/b1/.

    python tools/build_b1_assets.py /path/to/b1_description
"""

from __future__ import annotations

from pathlib import Path
import shutil
import sys

import numpy as np
import open3d as o3d
import trimesh

OUT = Path(__file__).resolve().parents[1] / "src/unitree_b1/sim/assets/b1"
MESHES = {"trunk": ("trunkb.dae", 24000), "hip": ("hipb.dae", 4000), "thigh": ("thighb.dae", 6000),
          "thigh_mirror": ("thigh_mirrorb.dae", 6000), "calf": ("calfb.dae", 5000)}  # fmt: skip


def convert(src: Path, dst: Path, faces: int) -> None:
    mesh = trimesh.load(src, force="mesh")
    o3 = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(mesh.vertices), o3d.utility.Vector3iVector(mesh.faces))
    o3 = o3.remove_duplicated_vertices().remove_degenerate_triangles()
    small = o3.simplify_quadric_decimation(target_number_of_triangles=faces)
    out = trimesh.Trimesh(np.asarray(small.vertices), np.asarray(small.triangles), process=True)
    out.export(dst)
    print(f"{src.name}: {len(mesh.faces)} -> {len(out.faces)} faces, {dst.stat().st_size // 1024} KB")


def main() -> None:
    description = Path(sys.argv[1])
    OUT.mkdir(parents=True, exist_ok=True)
    for name, (file, faces) in MESHES.items():
        convert(description / "meshes" / file, OUT / f"{name}.obj", faces)
    licence = description / "LICENSE.unitree_ros"
    if licence.exists():
        shutil.copy(licence, OUT / "LICENSE.unitree_ros")


if __name__ == "__main__":
    main()
