# starling2max/tether.py
""" tether + slung payload: drone/payload attach points (ring or explicit points layouts), payload mass/inertia/visuals,
plugin params. Only variants with a 'tether' section get any of this """

import math
import warnings

from .drone import box_inertia, positive
from .render import COLORS

PAYLOAD_LINK = "payload" # genesis base link and gazebo link name
PAYLOAD_MODEL = "payload" # gazebo nested model wrapping the payload link (gets its own OdometryPublisher)
PAYLOAD_SHAPES = ("box", ) # could be extended in future
PLUGINS = ("TetherPlugin", "TetherVisual") # gz plugin libraries (uav_sim requires_plugins)
PLUGIN_PARAMS= ("rest_length", "stiffness", "damping", "torsional_damping", "gate_tension")
ATTACH_MARKER_RADIUS = 0.01 # [m] for visual only

LAYOUTS = ("ring", "points") # attach spec layouts, exactly one per spec (see resolve_attach)
PAIR_ANGLE_WARN_DEG = 30.0 # warn when a cable's drone and payload ends point this far apart in xy

REQUIRED = {
    "tether.rest_length",
    "tether.stiffness",
    "tether.damping",
    "tether.torsional_damping",
    "tether.gate_tension",
    "tether.drone_attach",
    "payload.shape",
    "payload.mass",
    "payload.size",
    "payload.attach",
    "payload.spawn_offset",
    "gazebo.payload_odom_topic",
}

Point = tuple[float, float, float]

# geometry...
def ring(count: int, radius: float, z: float, phase_deg: float = 0.0) -> list[Point]:
    """ count points evenly spaced (counter-clockwise) on a horizontal circle, the first at phase_deg from +x.
    Rounded so multiples of 90 deg give exact zeros instead of ~1e-17 noise in the generated files """
    phase = math.radians(phase_deg)
    step = 2 * math.pi / count
    return [(round(radius * math.cos(phase + i * step), 9) + 0.0,
             round(radius * math.sin(phase + i * step), 9) + 0.0,
             float(z)) for i in range(count)]

def _num(value, where: str) -> float:
    """ value as float, or a ValueError naming the key (catches strings like '0.9,' from YAML typos) """
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{where}: expected a number, got {value!r}")
    return float(value)

def _points(pt, where: str) -> list[Point]:
    """ points layout: {xyz: [[x, y, z] | [x, y], ...], z: shared z for [x, y] entries (optional)} """
    if not isinstance(pt, dict) or not isinstance(pt.get("xyz"), list):
        raise ValueError(f"{where}: must be a mapping with an 'xyz' list")
    z = pt.get("z")
    pts = []
    for i, q in enumerate(pt["xyz"]):
        if not isinstance(q, list) or len(q) not in (2, 3):
            raise ValueError(f"{where}.xyz[{i}]: need [x, y, z] or [x, y], got {q!r}")
        if len(q) == 2:
            if z is None:
                raise ValueError(f"{where}.xyz[{i}]: [x, y] needs a shared {where}.z")
            q = [*q, z]
        pts.append(tuple(_num(c, f"{where}.xyz[{i}]") for c in q))
    if not pts:
        raise ValueError(f"{where}.xyz: no attach points given")
    if len(set(pts)) != len(pts):
        raise ValueError(f"{where}.xyz: duplicate points {pts}")
    return pts

def _ring(r, where: str, *, count: int | None, ref_radius: float | None, z_default: float | None) -> list[Point]:
    """ ring layout: {count, radius | radius_frac, z, phase_deg}. count, radius_frac and z may come from the caller """
    if not isinstance(r, dict):
        raise ValueError(f"{where}: must be a mapping")
    n = r.get("count", count)
    if isinstance(n, bool) or not isinstance(n, int) or n < 1:
        raise ValueError(f"{where}.count: must be an integer >= 1, got {n!r}")
    if count is not None and n != count:
        raise ValueError(f"{where}.count: {n} points, but {count} cables (leave count out to follow the drone)")

    given = [k for k in ("radius", "radius_frac") if k in r]
    if given == ["radius"]:
        radius = _num(r["radius"], f"{where}.radius")
    elif given == ["radius_frac"] and ref_radius is not None:
        frac = _num(r["radius_frac"], f"{where}.radius_frac")
        if not 0 < frac <= 1:
            raise ValueError(f"{where}.radius_frac: must be in (0, 1], got {frac}")
        radius = frac * ref_radius
    else:
        allowed = "'radius' or 'radius_frac'" if ref_radius is not None else "'radius'"
        raise ValueError(f"{where}: needs exactly one of {allowed}, got {given or 'none'}")
    if radius <= 0:
        raise ValueError(f"{where}.radius: must be positive, got {radius}")

    z = r.get("z", z_default)
    if z is None:
        raise ValueError(f"{where}: needs 'z'")
    return ring(n, radius, _num(z, f"{where}.z"), _num(r.get("phase_deg", 0.0), f"{where}.phase_deg"))

def resolve_attach(spec, where: str, *, count: int | None = None,
                   ref_radius: float | None = None, z_default: float | None = None) -> list[Point]:
    """ Normalize an attach spec, exactly one of {ring: {...}} | {points: {...}}, to a list of xyz.
    count: number of cables the result must have (None: the spec defines it)
    ref_radius: what ring.radius_frac is a fraction of (None: radius_frac not allowed)
    z_default: ring/points z when the spec leaves it out """
    if not isinstance(spec, dict):
        raise ValueError(f"{where}: must be a mapping with one of {LAYOUTS}")
    kinds = [k for k in LAYOUTS if k in spec]
    if len(kinds) != 1:
        raise ValueError(f"{where}: needs exactly one of {LAYOUTS}, got {kinds or 'none'}")

    if kinds == ["ring"]:
        return _ring(spec["ring"], f"{where}.ring", count=count, ref_radius=ref_radius, z_default=z_default)

    points = spec["points"]
    if isinstance(points, dict) and "z" not in points and z_default is not None:
        points = {**points, "z": z_default}
    pts = _points(points, f"{where}.points")
    if count is not None and len(pts) != count:
        raise ValueError(f"{where}.points: {len(pts)} points, but {count} cables")
    return pts

def drone_attach(p: dict) -> list[Point]:
    """ drone attach points in the base_link frame. Their number sets the number of cables """
    return resolve_attach(p["tether"]["drone_attach"], "tether.drone_attach")

def payload_attach(p: dict, count: int | None = None) -> list[Point]:
    """ payload attach points in the payload link frame, one per cable (default z: top face).
    count: number of cables, if the caller already resolved drone_attach """
    sx, sy, sz = p["payload"]["size"]
    return resolve_attach(
        p["payload"]["attach"],
        "payload.attach",
        count=len(drone_attach(p)) if count is None else count,
        ref_radius=min(sx, sy) / 2,
        z_default=sz / 2,
    )

def cables(p: dict) -> list[tuple[Point, Point]]:
    """ (drone point, payload point) per cable """
    d_att = drone_attach(p)
    return list(zip(d_att, payload_attach(p, len(d_att))))

def bracket(p: dict) -> dict | None:
    """ optional tether.drone_attach.bracket (visual only), normalized to {mesh, yaw, pose, color}.
    yaw: 'radial' (frame +x points outward from base_link z), a fixed angle [deg] for every attach frame,
         or a list of angles [deg], one per attach point (e.g. the arm directions when the arms are not radial)
    pose: mesh origin -> attach frame correction (x y z [m], roll pitch yaw [rad]) """
    br = p["tether"]["drone_attach"].get("bracket")
    if br is None:
        return None
    where = "tether.drone_attach.bracket"
    if not isinstance(br, dict):
        raise ValueError(f"{where}: must be a mapping")
    unknown = set(br) - {"mesh", "yaw", "pose", "color"}
    if unknown:
        raise ValueError(f"{where}: unknown keys {sorted(unknown)}")
    mesh = br.get("mesh")
    if not isinstance(mesh, str) or not mesh:
        raise ValueError(f"{where}.mesh: needs a mesh file name (in models/<base>/meshes/)")
    yaw = br.get("yaw", "radial")
    if isinstance(yaw, list):
        n = len(drone_attach(p))
        if len(yaw) != n:
            raise ValueError(f"{where}.yaw: {len(yaw)} angles, but {n} attach points")
        yaw = tuple(_num(v, f"{where}.yaw[{i}]") for i, v in enumerate(yaw))
    elif yaw != "radial":
        yaw = _num(yaw, f"{where}.yaw (or 'radial', or a list with one angle per point)")
    pose = br.get("pose", [0.0] * 6)
    if not isinstance(pose, list) or len(pose) != 6:
        raise ValueError(f"{where}.pose: need [x, y, z, roll, pitch, yaw], got {pose!r}")
    pose = tuple(_num(v, f"{where}.pose") for v in pose)
    color = br.get("color", "grey")
    if color not in COLORS:
        raise ValueError(f"{where}.color: must be one of {sorted(COLORS)}, got {color!r}")
    return {"mesh": mesh, "yaw": yaw, "pose": pose, "color": color}

def attach_frames(p: dict) -> dict:
    """ drone attach points as named frames in base_link: {attach{i}: {xyz, rpy}}.
    Yaw is radial (+x outward) unless bracket.yaw sets one angle or one per point """
    if "tether" not in p:
        return {}
    br = bracket(p)
    out = {}
    for i, (x, y, z) in enumerate(drone_attach(p)):
        if br is None or br["yaw"] == "radial":
            yaw = math.atan2(y, x) if math.hypot(x, y) > 1e-9 else 0.0
        elif isinstance(br["yaw"], tuple):
            yaw = math.radians(br["yaw"][i])
        else:
            yaw = math.radians(br["yaw"])
        out[f"attach{i}"] = {"xyz": (x, y, z), "rpy": (0.0, 0.0, round(yaw, 9) + 0.0)}
    return out

def brackets(p: dict) -> list[dict]:
    """ one bracket visual per attach frame (empty without tether.drone_attach.bracket):
    {name, frame, mesh, pose, color}, pose relative to the attach frame """
    br = bracket(p)
    if br is None:
        return []
    return [{"name": f"{frame}_bracket", "frame": frame, **br} for frame in attach_frames(p)]

def payload_visuals(size) -> list[dict]:
    """ Box body + top panel + arrow pointing to +x (heading marker). All boxes: {name, xyz, rpy, size, color} """
    sx, sy, sz = size
    panel_h, arrow_h = 0.004, 0.01
    arrow_len = 0.35 * sx
    head = 0.30 * arrow_len
    shaft = arrow_len - head
    z_panel = sz / 2 + panel_h / 2
    z_arrow = sz / 2 + panel_h + arrow_h / 2
    return [
        {"name": "body", "xyz": (0, 0, 0), "rpy": (0, 0, 0), "size": (sx, sy, sz), "color": "blue"},
        {"name": "top_panel", "xyz": (0, 0, z_panel), "rpy": (0, 0, 0), "size": (sx, sy, panel_h), "color": "red"},
        {"name": "arrow_shaft", "xyz": (-arrow_len / 2 + shaft / 2, 0, z_arrow), "rpy": (0, 0, 0),
         "size": (shaft, 0.12 * arrow_len, arrow_h), "color": "green"},
        {"name": "arrow_head", "xyz": (arrow_len / 2 - head / 2, 0, z_arrow), "rpy": (0, 0, math.pi / 4),
         "size": (head, head, arrow_h), "color": "green"},
    ]

def spawn_pose(p: dict) -> tuple[float, ...]:
    """ Payload (nested model) pose in the drone model frame, resting on the ground.
    The model frame is at ground level; base_link sits gazebo.spawn_z above it (sdf/base.sdf.j2). """
    ox, oy = p["payload"]["spawn_offset"]
    sz = p["payload"]["size"][2]
    return (ox, oy, sz / 2, 0.0, 0.0, 0.0)

# deriving...
def derive(p: dict) -> dict:
    """ template context for the tether system """
    if "tether" not in p:
        return {"tether": None}
    t, pl = p["tether"], p["payload"]
    m_d, m_p = p["body"]["mass"], pl["mass"]
    pairs = cables(p)
    return {"tether": {
        "count": len(pairs),
        "params": {k: t[k] for k in PLUGIN_PARAMS},
        "cables": pairs,
        "plugins":  PLUGINS,
        "brackets": brackets(p),
        "mass_eff": m_d * m_p / (m_d + m_p), # info/tests, the plugin computes its own from the SDF
        "payload": {
            "model": PAYLOAD_MODEL,
            "link": PAYLOAD_LINK,
            "scoped_link": f"{PAYLOAD_MODEL}::{PAYLOAD_LINK}", # how the plugins reach it from the drone model
            "odom_topic": p["gazebo"]["payload_odom_topic"],
            "mass": m_p,
            "size": tuple(pl["size"]),
            "attach": [b for _, b in pairs],
            "inertia": box_inertia(m_p, *pl["size"]),
            "visuals": payload_visuals(pl["size"]),
            "marker_radius": ATTACH_MARKER_RADIUS,
            "spawn_pose": spawn_pose(p),
        },
    }}

# Validating...
def validate(p: dict) -> None:
    """ Tether/payload checks. Required keys are already checked by params.validate. """
    where = p["name"]
    t, pl = p["tether"], p["payload"]

    if pl["shape"] not in PAYLOAD_SHAPES:
        raise ValueError(f"{where}: payload.shape must be one of {PAYLOAD_SHAPES}, got {pl['shape']!r}")
    if len(pl["size"]) != 3:
        raise ValueError(f"{where}: payload.size must have 3 values")
    if len(pl["spawn_offset"]) != 2:
        raise ValueError(f"{where}: payload.spawn_offset must have 2 values (x, y)")

    positive(where, {
        "tether.rest_length": t["rest_length"],
        "tether.stiffness": t["stiffness"],
        "tether.damping": t["damping"],
        "tether.gate_tension": t["gate_tension"],
        "payload.mass": pl["mass"],
        **{f"payload.size[{i}]": s for i, s in enumerate(pl["size"])},
    })
    if t["torsional_damping"] < 0:
        raise ValueError(f"{where}: tether.torsional_damping must be >= 0")

    try:
        pairs = cables(p)
        bracket(p)
    except ValueError as e:
        raise ValueError(f"{where}: {e}") from None

    clash = set(p["frames"] or {}) & set(attach_frames(p))
    if clash:
        raise ValueError(f"{where}: frames {sorted(clash)} collide with generated tether attach frames")

    # Drone attach points must lie on the body (bbox centered on base_link)
    bbox = p["body"]["bbox"]
    for i, (a, _) in enumerate(pairs):
        if any(abs(c) > h / 2 for c, h in zip(a, bbox)):
            raise ValueError(f"{where}: drone attach point {i} {a} is outside the body bbox {bbox}")

    # Each cable should hang straight: drone and payload ends in roughly the same xy direction.
    # Not an error (could be on purpose), but a phase_deg mismatch twists the payload at rest
    for i, (a, b) in enumerate(pairs):
        if math.hypot(a[0], a[1]) > 1e-9 and math.hypot(b[0], b[1]) > 1e-9:
            diff = math.degrees(math.atan2(a[1], a[0]) - math.atan2(b[1], b[0]))
            diff = abs((diff + 180) % 360 - 180)
            if diff > PAIR_ANGLE_WARN_DEG:
                warnings.warn(f"{where}: cable {i} drone/payload attach directions differ by {diff:.0f} deg "
                              f"(check payload.attach phase_deg / point order)", stacklevel=2)

    # Spawn: payload must not overlap the drone, and every cable must start slack
    bx, by, _ = bbox
    sx, sy, _ = pl["size"]
    ox, oy = pl["spawn_offset"]
    if abs(ox) < (bx + sx) / 2 and abs(oy) < (by + sy) / 2:
        raise ValueError(f"{where}: payload.spawn_offset {pl['spawn_offset']} overlaps the drone body")

    # Both ends in the model frame: drone attach points are in base_link (spawn_z up),
    # payload attach points in the payload link (at spawn_pose)
    pose = spawn_pose(p)
    base_z = p["gazebo"]["spawn_z"]
    for i, (a, b) in enumerate(pairs):
        a_model = (a[0], a[1], a[2] + base_z)
        b_model = (b[0] + pose[0], b[1] + pose[1], b[2] + pose[2])
        span = math.dist(a_model, b_model)
        if span >= t["rest_length"]:
            raise ValueError(f"{where}: cable {i} spans {span:.3f} m at spawn >= rest_length {t['rest_length']} m")