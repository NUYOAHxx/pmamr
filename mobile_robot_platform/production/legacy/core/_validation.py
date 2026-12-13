"""Strict fixture reader. Keep this layer independent of simulation and ROS."""
import json
import math
import re
from itertools import combinations
from pathlib import Path
from types import MappingProxyType

from .config import ConfigError
from .models import (Attachment, Carter, Config, Envelope, Goal, Limits, Mission,
                     Pose2D, Profile, Scene, Vehicle, Wheel)


def require(condition, field):
    if not condition:
        raise ConfigError(f"invalid or unsupported {field}")


def fields(data, required, optional=""):
    require(isinstance(data, dict), "object")
    missing = set(required.split()) - data.keys()
    extra = data.keys() - set((required + " " + optional).split())
    if missing or extra:
        raise ConfigError(f"missing {sorted(missing)}, unknown {sorted(extra)}")
    return data


def unique(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, f"duplicate key {key}")
        result[key] = value
    return result


def number(value, field, positive=False):
    require(type(value) in (float, int) and math.isfinite(value)
            and (not positive or value > 0), field)
    return float(value)


def pos(data, key):
    return number(data[key], key, True)


def vector(value, field, n=3, positive=False):
    require(isinstance(value, list) and len(value) == n, field)
    return tuple(number(x, field, positive) for x in value)


def identifier(value):
    require(isinstance(value, str) and re.fullmatch(r'[A-Za-z0-9_-]+', value), f"id {value}")
    return value


def path(root, name, parent=None):
    require(isinstance(name, str) and name and ':' not in name and '\\' not in name
            and not Path(name).is_absolute(), f"path {name}")
    target = ((parent or root) / name).resolve(strict=True)
    require(root in target.parents and target.is_file(), f"path {name}")
    return target


def pose(d):
    fields(d, "x_m y_m yaw_deg")
    return Pose2D(number(d["x_m"], "x_m"), number(d["y_m"], "y_m"),
                  math.radians(number(d["yaw_deg"], "yaw_deg")))


def read_map(root, yaml, pgm):
    # Flat ROS map YAML subset. Values except the image use JSON literal syntax.
    pairs = []
    for line in yaml.read_text(encoding="utf8").splitlines():
        line = line.partition("#")[0].strip()
        if line:
            key, sep, value = line.partition(":")
            require(sep, "map YAML")
            key, value = key.strip(), value.strip()
            pairs.append((key, value.strip("'\x22") if key == "image" else json.loads(value)))
    m = fields(unique(pairs), "image resolution origin negate occupied_thresh free_thresh", "mode")
    require(m.get("mode", "trinary") == "trinary", "mode")
    require(path(root, m["image"], yaml.parent) == pgm, "image != map_pgm")
    require(type(m["negate"]) is int and m["negate"] in (0, 1), "negate")
    free = number(m["free_thresh"], "free_thresh")
    occ = number(m["occupied_thresh"], "occupied_thresh")
    require(0 <= free < occ <= 1, "map thresholds")
    data = pgm.read_bytes()
    tokens = re.finditer(rb"#[^\r\n]*|[^\s#]+", data)
    stream = (t for t in tokens if not t[0].startswith(b'#'))
    header = list(next(stream, None) for _ in range(4))
    require(all(header) and header[0][0] in (b"P2", b"P5")
            and all(t[0].isdigit() for t in header[1:]), "PGM header")
    w, h, maximum = (int(t[0]) for t in header[1:])
    require(w > 0 and h > 0 and 0 < maximum <= 255, "PGM dimensions or maxval")
    if header[0][0] == b"P5":
        rest = data[header[-1].end():]
        require(rest[:1].isspace(), "PGM separator")
        pixels = rest[2:] if rest.startswith(b'\r\n') and len(rest) == w*h+2 else rest[1:]
    else:
        pixels = [int(t[0]) if t[0].isdigit() else -1 for t in stream]
    require(len(pixels) == w*h and min(pixels) >= 0 and max(pixels) <= maximum, "PGM raster")
    return (pos(m, "resolution"), Pose2D(*vector(m["origin"], "origin")), w, h,
            bool(m["negate"]), occ, free)


def scene(d, root):
    fields(d, "dataset usd map_yaml map_pgm world_T_map ground_z_m control_points")
    require(d["dataset"] == "fixture", "scene.dataset")
    usd, yaml, pgm = (path(root, d[k]) for k in ("usd", "map_yaml", "map_pgm"))
    # Only standalone ASCII fixture layers are supported. No dependency fetching.
    text = usd.read_text(encoding="utf8")
    require(text.startswith("#usda 1.0") and "@" not in text
            and re.search(r'(?m)^\s*metersPerUnit\s*=\s*1(?:\.0+)?\s*$', text)
            and re.search(r'(?m)^\s*upAxis\s*=\s*"Z"\s*$', text), "standalone metre/Z USDA")
    transform = pose(d["world_T_map"])
    points = []
    require(isinstance(d["control_points"], list), "control_points")
    for point in d["control_points"]:
        fields(point, "map_xy_m world_xy_m")
        xy = vector(point["map_xy_m"], "map_xy_m", 2)
        world = vector(point["world_xy_m"], "world_xy_m", 2)
        p = transform.compose(Pose2D(*xy, 0))
        require(math.dist((p.x_m, p.y_m), world) <= 1e-6, "control point registration")
        points.append(xy)
    require(any(abs((b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])) > 1e-10
                for a,b,c in combinations(points, 3)), "noncollinear control_points")
    return Scene(usd, yaml, pgm, transform, number(d["ground_z_m"], "ground_z_m"),
                 *read_map(root, yaml, pgm))


def wheel(d, drive):
    roller = "roller_angle_deg handedness"
    steering = "steer_joint steer_sign steer_zero_deg steer_min_deg steer_max_deg steer_max_degps"
    fields(d, "id xyz_mm diameter_mm width_mm yaw_deg axis drive_joint drive_sign drive_max_radps "
           + roller + " " + steering)
    def sign(key):
        require(type(d[key]) is int and d[key] in (-1, 1), key)
        return d[key]

    def angle(key):
        return math.radians(number(d[key], key))

    yaw = angle("yaw_deg")
    axis = vector(d["axis"], "axis")
    require(math.dist(axis, (-math.sin(yaw), math.cos(yaw), 0)) < 1e-7, "wheel axis")
    roll = hand = joint = direction = zero = low = high = rate = None
    if drive == "mecanum":
        roll, hand = angle("roller_angle_deg"), sign("handedness")
        require(0 < roll < math.pi/2, "roller_angle_deg")
    else:
        require(all(d[k] is None for k in roller.split()), roller)
    if drive == "dual_steer":
        joint, direction = identifier(d["steer_joint"]), sign("steer_sign")
        zero, low, high = map(angle, ("steer_zero_deg", "steer_min_deg", "steer_max_deg"))
        require(low <= zero <= high and high-low >= math.pi, "steer limits")
        rate = math.radians(pos(d, "steer_max_degps"))
    else:
        require(all(d[k] is None for k in steering.split()), steering)
    xyz = tuple(v/1000 for v in vector(d["xyz_mm"], "xyz_mm"))
    return Wheel(identifier(d["id"]), xyz, pos(d, "diameter_mm")/1000, pos(d, "width_mm")/1000,
                 yaw, axis, roll, hand, identifier(d["drive_joint"]), sign("drive_sign"),
                 pos(d, "drive_max_radps"), joint, direction, zero, low, high, rate)


def layout(group, drive):
    fields(group, "count items track_mm wheelbase_mm track_pair wheelbase_pair")
    count = 2 if drive in ("diff", "dual_steer") else 4
    require(type(group["count"]) is int and isinstance(group["items"], list)
            and group["count"] == len(group["items"]) == count, "wheel count")
    wheels = tuple(wheel(d, drive) for d in group["items"])
    points = {w.id:w.xyz_m[:2] for w in wheels}
    require(len(points) == len(set(points.values())) == count, "wheel ids/positions")
    joints = [j for w in wheels for j in (w.drive_joint, w.steer_joint) if j]
    require(len(joints) == len(set(joints)), "duplicate joint")

    def distance(name, index):
        pair = group[name+"_pair"]
        if pair is None and group[name+"_mm"] is None:
            require(name != "track" or drive != "diff", "diff track")
            return None
        length = pos(group, name+"_mm") / 1000
        require(isinstance(pair, list) and len(pair) == 2 and
                all(identifier(i) in points for i in pair), name+"_pair")
        a, b = (points[i] for i in pair)
        require(abs(abs(a[index]-b[index])-length) < 1e-9
                and abs(a[1-index]-b[1-index]) < 1e-9, name)
        return length

    if drive == "diff":
        require(all(abs(w.xyz_m[0]) < 1e-9 and abs(math.sin(w.yaw_rad)) < 1e-9
                    for w in wheels), "diff axle through base_link")
    if drive in ("mecanum", "omni4"):
        rows = []
        for w in wheels:
            x,y,_ = w.xyz_m
            c,s = math.cos(w.yaw_rad), math.sin(w.yaw_rad)
            k = w.handedness / math.tan(w.roller_angle_rad) if w.handedness else 0
            u,v = c-k*s, s+k*c
            rows.append((u,v,x*v-y*u))
        if drive == "omni4":
            require(all(sum(abs(math.sin(w.yaw_rad-q.yaw_rad)) > 1-1e-9 for q in wheels) == 2
                        for w in wheels), "orthogonal omni4")
        else:
            require(sum(w.handedness for w in wheels) == 0, "mecanum handedness")
        require(any(abs(a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g)) > 1e-10
                    for (a,b,c),(d,e,f),(g,h,i) in combinations(rows,3)), "wheel rank")
    return wheels, distance("wheelbase",0), distance("track",1)


def attachment(d):
    fields(d, "id xyz_mm size_mm enabled")
    require(type(d["enabled"]) is bool, "enabled")
    return Attachment(identifier(d["id"]), tuple(x/1000 for x in vector(d["xyz_mm"], "xyz_mm")),
                      tuple(x/1000 for x in vector(d["size_mm"], "size_mm", positive=True)),
                      d["enabled"])


def carter_asset(data, root, wheels):
    fields(data, "asset_id version usd root_prim joint_map")
    require(path(root, data["usd"]).suffix.lower() in (".usd", ".usda", ".usdc"), "Carter USD")
    require(isinstance(data["version"], str) and data["version"].strip(), "asset version")
    prim = data["root_prim"]
    require(isinstance(prim, str) and re.fullmatch(r"(/[A-Za-z_]\w*)+", prim), "root_prim")
    mapping = data["joint_map"]
    require(isinstance(mapping, dict) and set(mapping) == {w.drive_joint for w in wheels}
            and all(isinstance(v, str) and re.fullmatch(r"[A-Za-z_]\w*(/[A-Za-z_]\w*)*", v)
                    for v in mapping.values())
            and len(set(mapping.values())) == len(wheels), "joint_map")
    return Carter(identifier(data["asset_id"]), data["version"], data["usd"], prim,
                  MappingProxyType(mapping))


def dynamics(data):
    if data is None:
        return None
    fields(data, "mass_kg com_m inertia_kg_m2 static_friction dynamic_friction restitution")
    pos(data, "mass_kg")
    data["com_m"] = vector(data["com_m"], "com_m")
    matrix = data["inertia_kg_m2"]
    require(isinstance(matrix, list) and len(matrix) == 3, "inertia_kg_m2")
    data["inertia_kg_m2"] = tuple(vector(row, "inertia_kg_m2") for row in matrix)
    (a,b,c),(d,e,f),(g,h,i) = data["inertia_kg_m2"]
    require((b,c,f) == (d,g,h), "symmetric inertia")

    def determinant(x,y,z,u,v,w):
        return x*y*z + 2*u*v*w - x*w*w - y*v*v - z*u*u

    require(a > 0 and a*e > b*b and determinant(a,e,i,b,c,f) > 0, "positive inertia")
    # Triangle inequalities iff trace(I)/2 * Id - I is positive semidefinite.
    t = (a+e+i)/2
    x,y,z = t-a,t-e,t-i
    require(min(x,y,z) >= -1e-12 and min(x*y-b*b,x*z-c*c,y*z-f*f) >= -1e-12
            and determinant(x,y,z,-b,-c,-f) >= -1e-12, "principal inertia triangle")
    require(number(data["static_friction"], "static_friction") >=
            number(data["dynamic_friction"], "dynamic_friction") >= 0
            and 0 <= number(data["restitution"], "restitution") <= 1, "contact")
    return MappingProxyType(data)


def vehicle(d, root):
    fields(d, "source drive envelope_mm padding_mm base_T_center wheels sensors payload dynamics", "carter")
    require(d["source"] in ("carter", "parametric"), "source")
    require(("carter" in d) == (d["source"] == "carter"), "Carter asset declaration")
    require(d["source"] != "carter" or d["drive"] == "diff", "Carter drive")
    drive = d["drive"]
    require(drive in ("diff", "dual_steer", "mecanum", "omni4"), "drive")
    size = fields(d["envelope_mm"], "length width height")
    l, w, h = (pos(size,k)/1000 for k in ("length", "width", "height"))
    pad = number(d["padding_mm"], "padding_mm")/1000
    require(pad >= 0, "padding_mm")
    offset = fields(d["base_T_center"], "x_m y_m z_m yaw_deg")
    center = pose({k:v for k,v in offset.items() if k != "z_m"})
    z = number(offset["z_m"], "z_m")
    wheels, wb, track = layout(d["wheels"], drive)
    require(all(isinstance(d[k], list) for k in ("sensors", "payload")), "attachments")
    sensors, payload = (tuple(map(attachment,d[k])) for k in ("sensors", "payload"))
    parts = wheels + sensors + payload
    require(len({p.id for p in parts}) == len(parts), "duplicate part id")

    def fits(part, dx, dy, dz):
        x, y, height = part.xyz_m
        local = center.inverse().compose(Pose2D(x, y, 0))
        require(abs(local.x_m)+dx <= l/2+1e-9 and abs(local.y_m)+dy <= w/2+1e-9
                and abs(height-z)+dz <= h/2+1e-9, f"{part.id} outside envelope")

    for item in wheels:
        t = item.yaw_rad-center.yaw_rad
        c,s = abs(math.cos(t)),abs(math.sin(t))
        r,b = item.radius_m,item.width_m/2
        if item.steer_joint:  # At least a half-turn, so both extrema are reached.
            dx = dy = math.hypot(r,b)
        else:
            dx,dy = c*r+s*b, s*r+c*b
        fits(item, dx, dy, r)
    c,s = abs(math.cos(center.yaw_rad)),abs(math.sin(center.yaw_rad))
    for item in sensors + payload:
        if item.enabled:
            x,y,height = item.size_m
            fits(item, (c*x+s*y)/2, (s*x+c*y)/2, height/2)
    return Vehicle(d["source"], drive, Envelope(l,w,h), pad, center, z,
                   wheels, wb, track, sensors, payload,
                   carter_asset(d["carter"], root, wheels) if "carter" in d else None,
                   dynamics(d["dynamics"]))


def mission(d, robot):
    fields(d, "dataset start goals", "mode")
    require(d["dataset"] == "fixture" and d.get("mode", "independent") == "independent",
            "mission.dataset/mode")
    require(isinstance(d["goals"], list) and len(d["goals"]) == 9, "nine goals")

    def target(item, start=False):
        keys = "x_m y_m yaw_deg"
        fields(item, keys if start else "id "+keys,
               "reference base_T_reference" + ("" if start else
                                               " pre_pose approach_yaw_deg approach_length_m"))
        name = "start" if start else identifier(item["id"])
        final = pose({key:item[key] for key in keys.split()})
        reference = identifier(item.get("reference", "center"))
        if reference in ("center", "base_link"):
            require("base_T_reference" not in item, "redundant reference")
            ref = robot.base_T_center if reference == "center" else Pose2D(0,0,0)
        else:
            require("base_T_reference" in item, "base_T_reference")
            ref = pose(item["base_T_reference"])
        base = final.compose(ref.inverse())
        pre = pose(item["pre_pose"]) if "pre_pose" in item else None
        if "approach_yaw_deg" in item or "approach_length_m" in item:
            require("approach_yaw_deg" in item and "approach_length_m" in item, "approach pair")
            yaw = math.radians(number(item["approach_yaw_deg"], "approach_yaw_deg"))
            length = pos(item,"approach_length_m")
            x,y = final.x_m-length*math.cos(yaw), final.y_m-length*math.sin(yaw)
            if pre is None:
                pre = Pose2D(x,y,final.yaw_rad)
            require(math.hypot(x-pre.x_m,y-pre.y_m) <= 1e-8, "approach mismatch")
        pre_base = pre.compose(ref.inverse()) if pre else None
        if pre_base:
            delta = base.inverse().compose(pre_base)
            require(math.hypot(delta.x_m, delta.y_m) > 1e-9, "zero approach")
            if robot.drive == "diff":
                require(abs(delta.y_m) < 1e-8 and abs(delta.yaw_rad) < 1e-8, "diff approach")
        return Goal(name,final,reference,base,base.compose(robot.base_T_center),pre,pre_base)

    goals = tuple(map(target,d["goals"]))
    require(len({g.id for g in goals} | {"start"}) == 10, "duplicate goal id")
    return Mission("independent", target(d["start"],True), goals)


def limits(d):
    fields(d, "forward_mps reverse_mps lateral_mps fine_mps yaw_degps accel_mps2 steer_degps")
    return Limits(pos(d,"forward_mps"), pos(d,"reverse_mps"), pos(d,"lateral_mps"),
                  pos(d,"fine_mps"), math.radians(pos(d,"yaw_degps")), pos(d,"accel_mps2"),
                  math.radians(pos(d,"steer_degps")))


def profile(d):
    fields(d, "mode dt_s command_ttl_s reset_tolerance_mm reset_yaw_deg settle_s settle_mps "
           "settle_degps reset_timeout_s goal_timeout_s repeats robot_count arrival")
    require(d["mode"] == "kinematic" and d["arrival"] in ("keep","delete"), "mode/arrival")
    require(type(d["robot_count"]) is int and d["robot_count"] == 1, "robot_count")
    require(type(d["repeats"]) is int and d["repeats"] > 0, "repeats")
    return Profile(d["mode"], pos(d,"dt_s"), pos(d,"command_ttl_s"),
                   pos(d,"reset_tolerance_mm")/1000, math.radians(pos(d,"reset_yaw_deg")),
                   pos(d,"settle_s"), pos(d,"settle_mps"), math.radians(pos(d,"settle_degps")),
                   pos(d,"reset_timeout_s"), pos(d,"goal_timeout_s"), d["repeats"], 1, d["arrival"])


def load(manifest, root):
    def parse(name, parser, *args):
        try:
            obj = json.loads(path(root,name).read_text(encoding="utf8"), object_pairs_hook=unique)
            return parser(obj,*args)
        except (ValueError, OSError, OverflowError, RuntimeError) as exc:
            raise ConfigError(f"{name}: {exc}") from exc

    def header(d):
        fields(d,"schema_version dataset seed run_id scene vehicle mission profile limits")
        require(type(d["schema_version"]) is int and d["schema_version"] == 1,"schema_version")
        require(d["dataset"] == "fixture", "dataset (formal inputs unavailable)")
        require(type(d["seed"]) is int and d["seed"] >= 0, "seed")
        identifier(d["run_id"])
        return d

    m = parse(str(manifest),header)
    robot = parse(m["vehicle"],vehicle,root)
    return Config(1,m["dataset"],m["seed"],m["run_id"],parse(m["scene"],scene,root),
                  robot,parse(m["mission"],mission,robot),parse(m["profile"],profile),
                  parse(m["limits"],limits))
