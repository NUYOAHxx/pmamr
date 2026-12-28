"""Resolve sparse Studio dimensions to the existing production vehicle selection."""

from vehicle_core.mechanics import controls as controls, selection as configure
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, StrictBool, StrictFloat

from vehicle_core import design
from vehicle_core.sensor_mount import layout as sensor_layout, lift_limit_mm
from vehicle_core.sensor_coverage import coverage
from vehicle_core.casters import layout
from vehicle_core.course import require
from vehicle_core.geometry import surface
from vehicle_core.model import load_model
from vehicle_core.workbench import dimensions


class Structure(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    model: Literal["differential", "mecanum", "orthogonal_omni", "dual_steer"]
    values: dict[str, StrictFloat | StrictBool] = Field(default_factory=dict, max_length=48)


def selection(name, size, speed, structure, *, motion=None):
    require(structure is None or name == structure.model,"车辆结构与底盘不匹配，请恢复默认结构")
    return configure(name, size, speed, structure.values if structure else None, motion=motion)


def assembly_data(selection):
    """Send unique part surfaces once; positions, sizes and Z-up vertices are in metres."""
    model = load_model(selection)
    meshes = []
    indices = {}
    parts = []
    for p in design.parts_for(model):
        key = (p.size, p.cylinder, p.corner, p.sphere, p.wall, p.pattern)
        if key not in indices:
            indices[key] = len(meshes)
            points, faces = surface(*key)
            meshes.append(
                {
                    "vertices": [x for v in points for x in v],
                    "indices": [
                        i
                        for face in faces
                        for j in range(1, len(face) - 1)
                        for i in (face[0], face[j], face[j + 1])
                    ],
                }
            )
        parts.append(
            {
                "name": p.name,
                "mesh": indices[key],
                "size": p.size,
                "position": p.position,
                "rotation": p.rotation,
                "color": p.color,
            }
        )
    return {
        "parts": parts,
        "sensors": sensor_layout(model),
        "lift_limit_mm": lift_limit_mm(model),
        "coverage": coverage(model),
        "meshes": meshes,
        "dimensions": dimensions(model),
        "center": [model.center_x, model.center_y],
        "caster_count": len(layout(model)),
        "wheels": len(model.wheels),
        "envelope": model.envelope,
    }
