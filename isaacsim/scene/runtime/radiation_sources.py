"""Source tracking for authored or PhysX-written USD transforms."""
from pxr import Gf, UsdGeom
import numpy as np


def source_center(stage, mesh_path, center_local):
    """Include the mesh's own transform and all ancestor transforms.

    This reads USD: the standalone demo disables rigid bodies, while the facility
    disables Fabric so PhysX writes simulated transforms back to USD.
    Dynamic Fabric bodies need a separate physics/Fabric pose reader.
    A fresh cache prevents stale positions after viewport manipulation.
    """
    mesh = stage.GetPrimAtPath(mesh_path)
    if not mesh or not mesh.IsA(UsdGeom.Mesh):
        raise ValueError(f'Radiation source mesh is missing: {mesh_path}')
    transform = UsdGeom.XformCache().GetLocalToWorldTransform(mesh)
    return np.array(transform.Transform(Gf.Vec3d(*center_local)), dtype=float)
