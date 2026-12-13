"""Immutable v1 inputs. Coordinates are in metres, seconds and radians."""
from dataclasses import dataclass
from math import cos, sin, atan2
from pathlib import Path
from typing import Mapping, Optional, Tuple

Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class Pose2D:
    x_m: float
    y_m: float
    yaw_rad: float

    def compose(self, other: "Pose2D") -> "Pose2D":
        c, s = cos(self.yaw_rad), sin(self.yaw_rad)
        a = self.yaw_rad + other.yaw_rad
        return Pose2D(self.x_m + c * other.x_m - s * other.y_m,
                      self.y_m + s * other.x_m + c * other.y_m, atan2(sin(a), cos(a)))

    def inverse(self) -> "Pose2D":
        return Pose2D(0, 0, -self.yaw_rad).compose(Pose2D(-self.x_m, -self.y_m, 0))


@dataclass(frozen=True)
class Envelope:
    length_m: float
    width_m: float
    height_m: float


@dataclass(frozen=True)
class Wheel:
    id: str
    xyz_m: Vec3
    diameter_m: float
    width_m: float
    yaw_rad: float
    axis: Vec3
    roller_angle_rad: Optional[float]
    handedness: Optional[int]
    drive_joint: str
    drive_sign: int
    drive_max_radps: float
    steer_joint: Optional[str]
    steer_sign: Optional[int]
    steer_zero_rad: Optional[float]
    steer_min_rad: Optional[float]
    steer_max_rad: Optional[float]
    steer_max_radps: Optional[float]

    @property
    def radius_m(self) -> float:
        return self.diameter_m / 2


@dataclass(frozen=True)
class Attachment:
    id: str
    xyz_m: Vec3
    size_m: Vec3
    enabled: bool


@dataclass(frozen=True)
class Carter:
    asset_id: str
    version: str
    usd: str
    root_prim: str
    joint_map: Mapping[str, str]


@dataclass(frozen=True)
class Vehicle:
    source: str
    drive: str
    envelope: Envelope
    padding_m: float
    base_T_center: Pose2D
    center_z_m: float
    wheels: Tuple[Wheel, ...]
    wheelbase_m: Optional[float]
    track_m: Optional[float]
    sensors: Tuple[Attachment, ...]
    payload: Tuple[Attachment, ...]
    carter: Optional[Carter] = None
    dynamics: Optional[Mapping[str, object]] = None

    caster_xy_m: Optional[Tuple[Tuple[float, float], ...]] = None
    flat_deck: bool = False

    def footprint(self, navigation: bool = False) -> Tuple[Tuple[float, float], ...]:
        pad = self.padding_m if navigation else 0
        x, y = self.envelope.length_m / 2 + pad, self.envelope.width_m / 2 + pad
        points = (self.base_T_center.compose(Pose2D(a, b, 0))
                  for a, b in ((x, y), (-x, y), (-x, -y), (x, -y)))
        return tuple((p.x_m, p.y_m) for p in points)


@dataclass(frozen=True)
class Limits:
    forward_mps: float
    reverse_mps: float
    lateral_mps: float
    fine_mps: float
    yaw_radps: float
    accel_mps2: float
    steer_radps: float


@dataclass(frozen=True)
class Goal:
    id: str
    pose: Pose2D
    reference: str
    base_pose: Pose2D
    center_pose: Pose2D
    pre_pose: Optional[Pose2D]
    pre_base_pose: Optional[Pose2D]


@dataclass(frozen=True)
class Mission:
    mode: str
    start: Goal
    goals: Tuple[Goal, ...]


@dataclass(frozen=True)
class Scene:
    usd: Path
    map_yaml: Path
    map_pgm: Path
    world_T_map: Pose2D
    ground_z_m: float
    resolution_m: float
    origin: Pose2D
    width: int
    height: int
    negate: bool
    occupied_thresh: float
    free_thresh: float

    def pixel_center(self, i: int, j: int) -> Pose2D:
        if not (0 <= i < self.height and 0 <= j < self.width):
            raise IndexError((i, j))
        return self.origin.compose(Pose2D((j + .5) * self.resolution_m,
                                          (self.height - i - .5) * self.resolution_m, 0))


@dataclass(frozen=True)
class Profile:
    mode: str
    dt_s: float
    command_ttl_s: float
    reset_tolerance_m: float
    reset_yaw_rad: float
    settle_s: float
    settle_mps: float
    settle_radps: float
    reset_timeout_s: float
    goal_timeout_s: float
    repeats: int
    robot_count: int
    arrival: str


@dataclass(frozen=True)
class Config:
    schema_version: int
    dataset: str
    seed: int
    run_id: str
    scene: Scene
    vehicle: Vehicle
    mission: Mission
    profile: Profile
    limits: Limits
