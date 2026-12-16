"""Source tracking for authored or PhysX-written USD transforms."""
from pxr import Gf, Sdf, UsdGeom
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


def prim_position(stage, prim_path, offset_local=(0., 0., 0.)):
    """World position of a point fixed to any transformable prim, such as a detector probe."""
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsA(UsdGeom.Xformable):
        raise ValueError(f'Transformable prim is missing: {prim_path}')
    transform = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    return np.array(transform.Transform(Gf.Vec3d(*offset_local)), dtype=float)


class SurveyMeterPrim:
    """Stand-in for a survey meter; the prim origin is the sensitive point of the tube.

    The latest reading is authored on the prim as radiation:sensor:* attributes and
    the lamp turns red while the alarm is on.
    """
    OUTPUTS = (('doseRate_uSv_h', Sdf.ValueTypeNames.Float, 'dose_rate_usv_h'),
               ('cps', Sdf.ValueTypeNames.Float, 'cps'),
               ('counts', Sdf.ValueTypeNames.Int, 'counts'),
               ('dose_uSv', Sdf.ValueTypeNames.Float, 'dose_usv'),
               ('alarm', Sdf.ValueTypeNames.Bool, 'alarm'))

    def __init__(self, stage, path, position):
        self.stage, self.path = stage, str(path)
        root = UsdGeom.Xform.Define(stage, self.path)
        self.translate = root.AddTranslateOp()
        self.translate.Set(Gf.Vec3d(*position))
        body = UsdGeom.Cube.Define(stage, self.path + '/Body')
        body.CreateSizeAttr(1)
        body.AddTranslateOp().Set(Gf.Vec3d(0.13, 0, 0))
        body.AddScaleOp().Set(Gf.Vec3f(0.16, 0.09, 0.05))
        body.CreateDisplayColorAttr([(0.85, 0.65, 0.05)])
        tube = UsdGeom.Cylinder.Define(stage, self.path + '/Tube')
        tube.CreateAxisAttr('X')
        tube.CreateRadiusAttr(0.012)
        tube.CreateHeightAttr(0.11)
        tube.CreateDisplayColorAttr([(0.25, 0.25, 0.27)])
        lamp = UsdGeom.Sphere.Define(stage, self.path + '/AlarmLamp')
        lamp.CreateRadiusAttr(0.018)
        lamp.AddTranslateOp().Set(Gf.Vec3d(0.13, 0, 0.035))
        self._lamp = lamp.CreateDisplayColorAttr([(0.1, 0.8, 0.2)])
        self._outputs = [(root.GetPrim().CreateAttribute('radiation:sensor:' + name, kind), field)
                         for name, kind, field in self.OUTPUTS]

    def position(self):
        return prim_position(self.stage, self.path)

    def show(self, reading):
        for attribute, field in self._outputs:
            attribute.Set(getattr(reading, field))
        self._lamp.Set([(0.95, 0.1, 0.05) if reading.alarm else (0.1, 0.8, 0.2)])
