"""A simulated forward range sensor on the torso front, both envs (#417 section 28, docs/design-v6/
2026-12-22-walk-ref-analytic.md).

The model is a VL53-class time-of-flight sensor (the rover in the same lab carries a VL53L8CX). Everything about the
mount -- its position, its tilt, even the choice of sensor -- is an ASSUMPTION for the owner, not a measured part of
the robot: the default is section 26.4's analysis geometry.

  * GEOMETRY. One ray (fan_deg 0) or three rays (fan_deg > 0: yaw +fan, 0, -fan in the torso frame, i.e. left,
    centre, right) from the mount point (mount_x/y/z in the torso body frame; the torso origin is the hip-yaw axis
    height on the centre line, +x forward) along the torso's forward axis pitched tilt_deg down. A real VL53L1X has a
    ~27 deg cone and a VL53L8CX an 8x8 grid over 45 deg; the fan stands for a few of its centre zones, its minimum
    for the nearest return in them.
  * WHAT IT SEES: the floor plane and the lab world's static geoms (walls, furniture, clutter, cables, door: every
    geom world_geoms.inject put in, boxes and capsules), never the robot's own bodies (they are not in the table).
    A terrain heightfield floor (line_rough's mosaic) is seen as a level plane at its mean height (an approximation).
    Analytic ray-vs-box (slab), ray-vs-capsule and ray-vs-plane in closed form, one function under numpy and
    jax.numpy, so the two envs read the same geometry the same way (the world is static: its geoms are gathered
    once from the compiled model by world_table; a room varied per env, #419, is read again from that env's own
    model: walker_env at each reset, env_mjx by table_moved). section 28 checks it against mujoco.mj_ray.
  * READING: the distance along the ray to the first hit (m); nothing within max_range (2 m) reads max_range.
    + bias (per episode) + Gaussian noise, sigma = noise_mm + noise_frac x distance; clipped to [0, max_range];
    quantised to quant_mm; a dropout (probability `dropout` per ray per reading) reads max_range (the sensor's
    "no target" status, which a firmware treats as clear).
  * TIMING: one reading per control tick (50 Hz, the VL53L1X's fastest short-mode rate), taken at the tick's start
    pose and delivered one tick later (latency 1 tick): the controller and the observation at tick t see the
    reading measured at tick t - 1.
  * DOMAIN RANDOMISATION (the env's domain_rand): per episode, a mount tilt error U(-tilt_dr_deg, +tilt_dr_deg) and
    a range bias U(-bias_dr_mm, +bias_dr_mm). tilt_off_deg / bias_mm are fixed offsets for sensitivity studies.
  * RANDOM STREAMS: the sensor never draws from the env's own generator (walker_env: its own numpy Generator,
    reseeded from the reset seed; env_mjx: fold_in of the keys it already has), so switching it on changes no
    other draw: with a controller that ignores it (v1-v7) an env with the sensor walks bit for bit as one without.

The envs carry the sensor's state as one flat vector: the delivered readings (n_rays(P)), the episode's tilt error
(rad) and its bias (m).
"""
from __future__ import annotations

import math

import numpy as np

DEFAULTS = dict(
    mount_x=0.10,        # m, torso frame: 6 cm in front of the housing's front face (x 0.041), on the centre line
    mount_y=0.0,
    mount_z=0.07,        # m above the hip-yaw axis: the housing's mid-height (chest height, below the shoulders)
    tilt_deg=15.0,       # the ray pitched down from the torso's forward axis (section 26.4)
    fan_deg=0.0,         # 0: one ray; > 0: three rays at yaw +fan, 0, -fan (left, centre, right)
    max_range=2.0,       # m: no return within it reads this
    noise_mm=5.0,        # Gaussian sigma = noise_mm + noise_frac x distance
    noise_frac=0.01,
    quant_mm=1.0,        # the reading's resolution
    dropout=0.0,         # probability per ray per reading of no return (reads max_range)
    tilt_dr_deg=2.0,     # per episode under domain_rand: tilt error U(-, +)
    bias_dr_mm=10.0,     # per episode under domain_rand: range bias U(-, +)
    tilt_off_deg=0.0,    # fixed tilt error (sensitivity)
    bias_mm=0.0,         # fixed range bias (sensitivity)
)
BIG = 1.0e6              # "no hit" before the max-range clip (finite: no inf * 0 under jax)
SALT = 0x5E45            # the sensor's random streams: fold_in / seed salt


def parse(spec):
    """None / False -> None (off); True or '' -> DEFAULTS; a dict or 'k=v,k=v' -> DEFAULTS updated (floats).
    Unknown keys raise."""
    if spec is None or spec is False:
        return None
    P = dict(DEFAULTS)
    if spec is True:
        return P
    if isinstance(spec, str):
        items = [kv.split("=", 1) for kv in spec.split(",") if kv.strip()]
        spec = {k.strip(): v for k, v in items}
    for k, v in dict(spec).items():
        if k not in DEFAULTS:
            raise ValueError(f"range_sensor: unknown key {k!r} (known: {sorted(DEFAULTS)})")
        P[k] = float(v)
    if not P["max_range"] > 0.0:
        raise ValueError("range_sensor: max_range must be > 0")
    if not 0.0 <= P["dropout"] <= 1.0:
        raise ValueError("range_sensor: dropout must be in [0, 1]")
    if P["fan_deg"] < 0.0 or P["noise_mm"] < 0.0 or P["noise_frac"] < 0.0 or P["quant_mm"] < 0.0:
        raise ValueError("range_sensor: fan_deg, noise_mm, noise_frac, quant_mm must be >= 0")
    return P


def n_rays(P):
    return 1 if P["fan_deg"] == 0.0 else 3


def state_n(P):
    """the env's sensor state: the delivered readings (n_rays), the episode's tilt error (rad), its bias (m)"""
    return n_rays(P) + 2


# ---------------------------------------------------------------------------------------------- the world's table
def world_table(model):
    """The static geometry the ray sees, from a compiled MuJoCo model: the floor plane's height and every world
    geom (name 'world_*' on the world body, world_geoms.inject) as boxes (centre, rotation, half-sizes) and capsules
    (end points, radius). Plain float64 numpy arrays; the MJX env converts them once."""
    import mujoco
    T = mujoco.mjtGeom
    floor_z = None
    bc, bR, bh, ca, cb, cr = [], [], [], [], [], []
    for g in range(model.ngeom):
        if int(model.geom_bodyid[g]) != 0:
            continue
        name = model.geom(g).name or ""
        t = int(model.geom_type[g])
        pos = np.array(model.geom_pos[g], dtype=np.float64)
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, np.array(model.geom_quat[g], dtype=np.float64))
        R = R.reshape(3, 3)
        size = np.array(model.geom_size[g], dtype=np.float64)
        if name == "floor":
            if abs(R[2, 2] - 1.0) > 1e-9:
                raise ValueError("range_sensor: the floor must be level")
            if t == int(T.mjGEOM_PLANE):
                floor_z = float(pos[2])
            elif t == int(T.mjGEOM_HFIELD):
                # a terrain heightfield (the referee's line_rough: the 0-20 mm tiled mosaic) is seen as a level
                # plane at the field's MEAN surface height (MuJoCo: surface z = geom z + data x size[2]). An
                # APPROXIMATION: with the default mount (15 deg down) a 20 mm step moves the floor hit by <= 8 cm
                # at ~1 m. Elevations read now, at build: walker_env loads the mosaic before it builds the table.
                h = int(model.geom_dataid[g])
                adr, nr, nc = int(model.hfield_adr[h]), int(model.hfield_nrow[h]), int(model.hfield_ncol[h])
                elev = np.asarray(model.hfield_data[adr:adr + nr * nc], dtype=np.float64)
                floor_z = float(pos[2] + (elev.mean() if elev.size else 0.0) * float(model.hfield_size[h][2]))
            else:
                raise ValueError(f"range_sensor: the floor has geom type {t} (a plane or a heightfield only)")
        elif name.startswith("world_"):
            if t == int(T.mjGEOM_BOX):
                bc.append(pos)
                bR.append(R)
                bh.append(size[:3])
            elif t == int(T.mjGEOM_CAPSULE):
                ax = R[:, 2] * size[1]
                ca.append(pos - ax)
                cb.append(pos + ax)
                cr.append(size[0])
            else:
                raise ValueError(f"range_sensor: world geom {name!r} has type {t} (boxes and capsules only)")
    if floor_z is None:
        raise ValueError("range_sensor: the model has no 'floor' plane")
    return dict(floor_z=floor_z,
                box_c=np.array(bc, dtype=np.float64).reshape(-1, 3),
                box_R=np.array(bR, dtype=np.float64).reshape(-1, 3, 3),
                box_h=np.array(bh, dtype=np.float64).reshape(-1, 3),
                cap_a=np.array(ca, dtype=np.float64).reshape(-1, 3),
                cap_b=np.array(cb, dtype=np.float64).reshape(-1, 3),
                cap_r=np.array(cr, dtype=np.float64).reshape(-1))


def table_as(tab, xp, dtype=None):
    """the table's arrays as xp arrays (jax: once, at env build)"""
    out = dict(floor_z=float(tab["floor_z"]))
    for k, v in tab.items():
        if k != "floor_z":
            out[k] = xp.asarray(v, dtype=dtype) if dtype is not None else xp.asarray(v)
    return out


def table_gids(model):
    """(boxes, capsules): the geom ids behind world_table's rows, in its order"""
    import mujoco
    w = [g for g in range(model.ngeom)
         if int(model.geom_bodyid[g]) == 0 and (model.geom(g).name or "").startswith("world_")]
    return tuple(np.array([g for g in w if int(model.geom_type[g]) == int(t)], dtype=np.int32)
                 for t in (mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CAPSULE))


def table_moved(tab, gids, geom_pos, geom_quat, geom_size, xp=np):
    """tab with its boxes and capsules read again from a model's geom fields: a varied room per env (#419,
    world_geoms.RoomVariation) moves them after the compile, where the ray has to see what the feet meet"""
    b, c = gids
    ax = quat_mat(geom_quat[c], xp)[..., 2] * geom_size[c, 1:2]
    return dict(tab, box_c=geom_pos[b], box_R=quat_mat(geom_quat[b], xp), box_h=geom_size[b],
                cap_a=geom_pos[c] - ax, cap_b=geom_pos[c] + ax, cap_r=geom_size[c, 0])


# ---------------------------------------------------------------------------------------------- the ray cast
def _dot(a, b, xp):
    return xp.sum(a * b, axis=-1)


def _boxes(tab, o, d, xp):
    """o (..., 3) origin, d (..., R, 3) unit directions -> (..., R) the nearest box hit (BIG if none); an origin
    inside a box reads 0"""
    c, Rm, h = tab["box_c"], tab["box_R"], tab["box_h"]
    nb = c.shape[0]
    if nb == 0:
        return xp.full(d.shape[:-1], BIG)
    oc = o[..., None, :] - c                                         # (..., Nb, 3)
    ol = xp.matmul(oc[..., None, :], Rm)[..., 0, :]                  # R^T (o - c), (..., Nb, 3)
    dl = xp.matmul(d[..., :, None, None, :], Rm)[..., 0, :]          # (..., R, Nb, 3)
    ol = ol[..., None, :, :]                                         # (..., 1, Nb, 3)
    eps = 1e-12
    dls = xp.where(xp.abs(dl) < eps, eps, dl)
    t1 = (-h - ol) / dls
    t2 = (h - ol) / dls
    tn = xp.max(xp.minimum(t1, t2), axis=-1)
    tf = xp.min(xp.maximum(t1, t2), axis=-1)
    hit = (tf >= tn) & (tf >= 0.0)
    t = xp.where(hit, xp.maximum(tn, 0.0), BIG)
    return xp.min(t, axis=-1)


def _sphere(cen, r, o, d, xp):
    """ray (o (..., 1, 1, 3) / d (..., R, 1, 3)) vs spheres cen (N, 3), r (N,) -> (..., R, N), BIG if none"""
    oc = o - cen
    b = _dot(d, oc, xp)
    cc = _dot(oc, oc, xp) - r * r
    disc = b * b - cc
    t = -b - xp.sqrt(xp.maximum(disc, 0.0))
    return xp.where((disc >= 0.0) & (t >= 0.0), t, BIG)


def _capsules(tab, o, d, xp):
    """o (..., 3), d (..., R, 3) -> (..., R) the nearest capsule hit (BIG if none)"""
    a, b, r = tab["cap_a"], tab["cap_b"], tab["cap_r"]
    if a.shape[0] == 0:
        return xp.full(d.shape[:-1], BIG)
    o4 = o[..., None, None, :]                                       # (..., 1, 1, 3)
    d4 = d[..., :, None, :]                                          # (..., R, 1, 3)
    ba = b - a                                                       # (N, 3)
    oa = o4 - a                                                      # (..., 1, N, 3)
    baba = _dot(ba, ba, xp)                                          # (N,)
    bard = _dot(ba, d4, xp)                                          # (..., R, N)
    baoa = _dot(ba, oa, xp)                                          # (..., 1, N)
    rdoa = _dot(d4, oa, xp)
    oaoa = _dot(oa, oa, xp)
    k2 = baba - bard * bard
    k1 = baba * rdoa - baoa * bard
    k0 = baba * oaoa - baoa * baoa - r * r * baba
    disc = k1 * k1 - k2 * k0
    k2s = xp.where(k2 > 1e-12, k2, 1e-12)
    t = (-k1 - xp.sqrt(xp.maximum(disc, 0.0))) / k2s
    y = baoa + t * bard
    body = xp.where((disc >= 0.0) & (k2 > 1e-12) & (y > 0.0) & (y < baba) & (t >= 0.0), t, BIG)
    t_a = _sphere(a, r, o4, d4, xp)
    t_b = _sphere(b, r, o4, d4, xp)
    return xp.min(xp.minimum(body, xp.minimum(t_a, t_b)), axis=-1)


def _plane(tab, o, d, xp):
    dz = d[..., 2]
    dzs = xp.where(dz < -1e-9, dz, -1e-9)
    t = (tab["floor_z"] - o[..., None, 2]) / dzs
    return xp.where((dz < -1e-9) & (t >= 0.0), t, BIG)


def cast(tab, o, d, max_range, xp=np):
    """the true distance (m) along each ray to the first static hit, max_range when none within it.
    o (..., 3) the origin, d (..., R, 3) unit directions -> (..., R)"""
    t = xp.minimum(xp.minimum(_boxes(tab, o, d, xp), _capsules(tab, o, d, xp)), _plane(tab, o, d, xp))
    return xp.where(t < max_range, t, max_range)


def quat_mat(q, xp=np):
    """(..., 4) wxyz -> (..., 3, 3)"""
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return xp.stack([
        xp.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], axis=-1),
        xp.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], axis=-1),
        xp.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], axis=-1)], axis=-2)


def local_dirs(P, tilt_err, xp=np):
    """the rays' unit directions in the torso frame, (..., R, 3): pitched down by tilt_deg + tilt_off_deg + the
    episode's tilt_err (rad, (...)), yawed by +fan, 0, -fan"""
    th = math.radians(P["tilt_deg"] + P["tilt_off_deg"]) + tilt_err
    yaws = [0.0] if n_rays(P) == 1 else [math.radians(P["fan_deg"]), 0.0, -math.radians(P["fan_deg"])]
    ct, st = xp.cos(th)[..., None], xp.sin(th)[..., None]
    cy = xp.asarray([math.cos(a) for a in yaws])
    sy = xp.asarray([math.sin(a) for a in yaws])
    return xp.stack([ct * cy, ct * sy, -st * xp.ones_like(cy)], axis=-1)


def true_range(P, tab, qpos, tilt_err, xp=np):
    """the noise-free distances (..., R) from the robot's root pose (qpos[..., 0:7]: the torso's free joint)"""
    p = qpos[..., 0:3]
    R = quat_mat(qpos[..., 3:7], xp)
    m = xp.asarray([P["mount_x"], P["mount_y"], P["mount_z"]])
    o = p + xp.matmul(R, m[..., None])[..., 0]
    dl = local_dirs(P, tilt_err, xp)                                 # (..., R, 3)
    dw = xp.matmul(dl, xp.swapaxes(R, -1, -2))                       # rows R @ d
    return cast(tab, o, dw, P["max_range"], xp)


def reading(P, true_d, bias, n01, u01, xp=np):
    """the sensor's reading from the true distances (..., R): + bias + N(0, sigma) (n01 standard normals), clipped,
    quantised; no return (true_d at max_range) or a dropout (u01 < dropout) reads max_range"""
    mx = P["max_range"]
    sig = P["noise_mm"] * 1e-3 + P["noise_frac"] * true_d
    r = xp.clip(true_d + bias[..., None] + sig * n01, 0.0, mx)
    if P["quant_mm"] > 0.0:
        q = P["quant_mm"] * 1e-3
        r = xp.round(r / q) * q
    miss = (true_d >= mx) | (u01 < P["dropout"])
    return xp.where(miss, mx, r)


def init_state(P, u_tilt, u_bias, dr, xp=np):
    """the state at an episode start: readings at max_range (nothing delivered yet), the episode's tilt error and
    bias (u_tilt, u_bias uniform in [0, 1); dr False: none)"""
    nr = n_rays(P)
    if dr:
        te = (2.0 * u_tilt - 1.0) * math.radians(P["tilt_dr_deg"])
        be = (2.0 * u_bias - 1.0) * P["bias_dr_mm"] * 1e-3
    else:
        te = 0.0 * u_tilt
        be = 0.0 * u_bias
    be = be + P["bias_mm"] * 1e-3
    return xp.concatenate([xp.full(xp.shape(u_tilt) + (nr,), P["max_range"]), xp.stack([te, be], axis=-1)],
                          axis=-1)


def step(P, tab, s, qpos, n01, u01, xp=np):
    """one control tick: (the new state, the readings delivered this tick = the previous tick's). The new reading is
    measured at qpos (the tick's start pose)"""
    nr = n_rays(P)
    te, be = s[..., nr], s[..., nr + 1]
    d = true_range(P, tab, qpos, te, xp)
    r = reading(P, d, be, n01, u01, xp)
    return xp.concatenate([r, s[..., nr:]], axis=-1), s[..., :nr]


def nearest(readings, xp=np):
    """the observation's value: the minimum over the rays (..., R) -> (...)"""
    return xp.min(readings, axis=-1)
