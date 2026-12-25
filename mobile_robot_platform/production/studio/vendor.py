"""Supplier specifications for equivalent chassis. Legacy asset IDs are inert metadata."""
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, StrictFloat
from vehicle_core.nav_config import navigation_selection, tuning, TUNING_LIMITS
from vehicle_core.course import require
from vehicle_core.model import load_model
from . import mechanics


class LegacyAsset(BaseModel):
    model_config = ConfigDict(extra='forbid',frozen=True)
    digest: str = Field(pattern='^[0-9a-f]{64}$')
    format: Literal['glb','stl','urdf','usd','usda','usdc','usdz']
    bundle: bool = False
    units: Literal['mm','m']
    rotation: Literal[0,90,180,270]


class Physics(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    body_kg: StrictFloat
    wheel_kg: StrictFloat
    cargo_kg: StrictFloat
    static_mu: StrictFloat
    dynamic_mu: StrictFloat
    torque_nm: StrictFloat
    drive_damping: StrictFloat
    com_x_mm: StrictFloat | None = None
    com_y_mm: StrictFloat | None = None
    com_z_mm: StrictFloat | None = None
    ixx: StrictFloat | None = None
    iyy: StrictFloat | None = None
    izz: StrictFloat | None = None
    ixy: StrictFloat | None = None
    ixz: StrictFloat | None = None
    iyz: StrictFloat | None = None


class Product(BaseModel):
    model_config = ConfigDict(extra='forbid',str_strip_whitespace=True)
    maker: str = Field(min_length=1,max_length=80)
    product: str = Field(min_length=1,max_length=80)
    physics: Physics | None = None
    asset: LegacyAsset | None = None
    revision: str = Field(default="", max_length=64)
    defaults: list[str] = Field(default_factory=list, max_length=32)


class Navigation(BaseModel):
    model_config = ConfigDict(extra="forbid")
    planner: Literal["navfn", "smac", "smac2d", "lattice"]
    controller: Literal["dwb", "mppi", "rpp", "nmpc"]
    tuning: dict[str, StrictFloat] = Field(default_factory=dict, max_length=len(TUNING_LIMITS))


class MeshConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")
    units: Literal["m", "mm"]
    rotation: Literal[0, 90, 180, 270] = 0


MOTION = {
    "reverse": "倒车速度 m/s", "lateral": "横移速度 m/s", "yaw_rate": "角速度 rad/s",
    "linear_accel": "线加速度 m/s²", "angular_accel": "角加速度 rad/s²", "fine_speed": "精停速度 m/s",
}


class Specification(BaseModel):
    model_config = ConfigDict(extra='forbid',allow_inf_nan=False,str_strip_whitespace=True)
    maker: str = Field(min_length=1,max_length=80)
    product: str = Field(min_length=1,max_length=80)
    physics: Physics | None = None
    model: Literal['differential','mecanum','dual_steer','orthogonal_omni']
    size_mm: tuple[StrictFloat,StrictFloat,StrictFloat]
    speed_m_s: StrictFloat = Field(gt=0,le=3)
    parameters: dict[str,StrictFloat] = Field(default_factory=dict,max_length=20)

    revision: str = Field(default="", max_length=64)
    motion: dict[str, StrictFloat] = Field(default_factory=dict, max_length=6)
    navigation: Navigation | None = None
    # Accept older JSON templates, without opening or looking up any files.
    mesh: MeshConfig | None = None

    def patch(self):
        options = supplier_fields(self.model)
        unknown = self.parameters.keys() - options.keys()
        require(not unknown, "请核对底盘与轮组参数 " + "、".join(sorted(unknown)))
        fields = motion_fields(self.model)
        invalid = self.motion.keys() - fields.keys()
        require(not invalid, "当前底盘不支持运动参数 " + "、".join(sorted(invalid)))
        structure = mechanics.Structure(model=self.model, values=self.parameters)
        require(all(50 <= v <= 5000 for v in self.size_mm), "外形尺寸须为 50–5000 mm")
        selection = mechanics.selection(self.model, self.size_mm, self.speed_m_s, structure)
        selection["overrides"].update(self.motion)
        model = load_model(selection)
        defaults = [v["label"] for k,v in options.items() if k not in self.parameters]
        defaults.extend(label for k,label in fields.items() if k not in self.motion)
        patch = dict(model=self.model, size=self.size_mm, speed=self.speed_m_s, structure=structure,
                     motion=self.motion, nav_tuning={},
                     vendor=Product(maker=self.maker, product=self.product,
                                    revision=self.revision, defaults=defaults, physics=self.physics))
        if self.physics:
            from vehicle_core.physics import parameters
            parameters(model, self.physics.model_dump(exclude_none=True))
        if self.navigation:
            nav = self.navigation.model_dump(exclude={"tuning"})
            patch.update(navigation_selection({"navigation": nav}, model))
            values = self.navigation.tuning
            require(model.holonomic or "travel_mode" not in values, "差速底盘无需设置全向行驶策略")
            patch["nav_tuning"] = tuning({"nav_tuning": values})
        return patch


def supplier_fields(model):
    return {k:v for k,v in mechanics.controls(model)["controls"].items()
            if v["group"] in ("drive", "caster") or k == "scan_height"}


def motion_fields(model):
    return {k:v for k,v in MOTION.items() if k != "lateral" or model != "differential"}


def template(model):
    from vehicle_core.model import MODELS
    base = MODELS[model]
    return dict(maker="示例厂商", product="Demo-840", revision="示例参数，请按实测值替换", model=model,
                size_mm=[840, 510, 612], speed_m_s=base.forward,
                parameters={k: round(v["value"], 6) for k,v in supplier_fields(model).items()},
                motion={k: getattr(base,k) for k in motion_fields(model)})


class SpecRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    specification: Specification
