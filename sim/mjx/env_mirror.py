"""Left/right mirror test of the MJX training env's STEP (#413).

`mirror.py` gives the signed permutations; tests/test_mirror.py pins them on
the raw plant and on the obs layout. This module pins the WHOLE env step the
trainer runs: physics through the env's actuator chain (shaper, motion
limiter, dead time, lag, quantization, backlash, foot-off sag springs,
goal-speed slew), the reward and every term in it, the observation, and the
imitation reference. With an exactly mirrored state Ms of a state s and the
mirrored action Ma of an action a,

    step(Ms, Ma) == M step(s, a)        (state, obs; reward and each term equal)

must hold to float noise, or the env carries a left/right asymmetry that the
mirror loss (`--w-mirror-loss`) would train into every seed the same way.

What it reports (`python sim/mjx/env_mirror.py --run <run>`):
  plant   every L/R pair of the env's compiled model that is not a mirror
          image (bodies: mass, world-frame inertia and CoM; geoms; joints;
          actuators), the centreline bodies' own asymmetry, and the env's
          per-servo tables (gains, ranges, delays, reference coefficients)
  step    the largest mismatch per state field and per channel after 1 step
          and after N steps, open loop (a recorded action sequence) and
          closed loop (the run's policy on both sides), next to a float-noise
          baseline (s against s with every float leaf nudged by 1e-7 relative)
  reward  each reward term separately (contributions found by evaluating the
          step's reward with one weight on at a time -- reward is linear in
          its weights)
  ref     the imitation reference q_ref(Mcmd, phase + pi) vs M q_ref(cmd, phase)
  yaw     closed-loop forward walks with the policy pi and with its mirror
          image pi_M(o) = M pi(M o): with a mirror-exact env the two yaw
          rates are equal and opposite, so (wz(pi) + wz(pi_M)) / 2 is the
          env's share of the yaw and (wz(pi) - wz(pi_M)) / 2 the policy's

DR is pinned to the nominal plant (env.model, no batch DR), the per-episode
draws are pinned symmetric (zero offsets 0, IMU mount identity, bias 0, the
foot-off sag the same on both sides or off, per-servo dead time the same on
both sides), IMU noise and pushes are off. Scalar per-episode draws (gains,
lag poles, backlash, gyro delay/gain, the loop gain) are left as drawn: they
act on both sides alike.

CPU only (JAX_PLATFORMS=cpu is set below unless the caller set it).
"""
import argparse
import inspect
import json
import os
import sys

os.environ.setdefault("JAX_PLATFORMS", "cpu")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for p in (HERE, os.path.join(ROOT, "sim"), ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np  # noqa: E402

M3 = np.diag([1.0, -1.0, 1.0])

# metrics the env reports per step, and their sign under the mirror
METRIC_SIGN = {"wz": -1.0, "vy_body": -1.0}


# =====================================================================
#  the env as a run trains it
# =====================================================================
def run_config(run_dir):
    with open(os.path.join(run_dir, "config.json")) as f:
        return json.load(f)


def env_kwargs(cfg, impl="jax", cmd=(0.15, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
               sag="symmetric", overrides=None):
    """The BimoMJXEnv kwargs of a run's config.json, pinned for the mirror test:
    the given fixed command, IMU noise and pushes off, the mjx backend `impl`
    (the trainer's warp needs a GPU). sag: 'symmetric' keeps the foot-off sag
    springs (their per-episode draw is pinned L = R by pin_state), 'off'
    removes them, 'asis' keeps the run's L/R ranges for the draw."""
    from env_mjx import BimoMJXEnv
    import paths
    params = inspect.signature(BimoMJXEnv.__init__).parameters
    kw = {k: (tuple(v) if isinstance(v, list) else v)
          for k, v in cfg.items() if k in params}
    kw["xml_path"] = paths.v6_plant(cfg["xml_path"])
    kw.update(mjx_impl=impl, cmd_fixed=tuple(float(c) for c in cmd),
              imu_noise=0.0, push_prob=0.0, push_force=0.0, yaw_kick_range=None)
    if sag == "off":
        kw["footoff_sag"] = None
    if overrides:
        kw.update(overrides)
    return kw


def build_env(cfg, sym_plant=False, **kw):
    from env_mjx import BimoMJXEnv
    env = BimoMJXEnv(**env_kwargs(cfg, **kw))
    if sym_plant:
        symmetrize_plant(env)
    return env


def _quat_mirror(q):
    """The mirror image M R M of the rotation of quaternion q (w, x, y, z)."""
    return np.array([q[0], -q[1], q[2], -q[3]])


def _qmat(q):
    import mujoco
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, np.asarray(q, dtype=float))
    return r.reshape(3, 3)


def _matq(R):
    import mujoco
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R, dtype=float).reshape(9))
    return q


def _sym_inertial(m, i, k):
    """Body i and its mirror partner k (i == k on the centreline) set to the
    average of i and the mirror image of k, and k to its mirror image. Needs
    the two body frames to be mirror images (body_pos y-negated, identity
    body_quat), which the v6 plants are."""
    Ri, Rk = _qmat(m.body_iquat[i]), _qmat(m.body_iquat[k])
    Ii = Ri @ np.diag(m.body_inertia[i]) @ Ri.T
    Ik = M3 @ (Rk @ np.diag(m.body_inertia[k]) @ Rk.T) @ M3
    I = 0.5 * (Ii + Ik)
    w, V = np.linalg.eigh(I)
    if np.linalg.det(V) < 0:
        V[:, 0] = -V[:, 0]
    c = 0.5 * (m.body_ipos[i] + M3 @ m.body_ipos[k])
    mass = 0.5 * (m.body_mass[i] + m.body_mass[k])
    for b, mir in ((i, False), (k, True)):
        Vb = M3 @ V @ M3 if mir else V
        Ib = w
        if mir and np.linalg.det(Vb) < 0:
            Vb = Vb.copy()
            Vb[:, 0] = -Vb[:, 0]
        m.body_ipos[b] = M3 @ c if mir else c
        m.body_iquat[b] = _matq(Vb)
        m.body_inertia[b] = Ib
        m.body_mass[b] = mass


def symmetrize_plant(env):
    """Make env's plant an exact mirror image of itself: every L/R body pair's
    inertial (mass, CoM, inertia) and the centreline bodies' own, and every
    COLLIDING geom pair's pose (the visual meshes do not act). The --sym-plant
    control of the step test: with it, any mismatch left is the env CODE's."""
    symmetrize_model(env.mj_model)
    env.model = env._put_model(env.mj_model)
    env.sym_plant = True


def symmetrize_model(m):
    """symmetrize_plant on a bare MjModel, in place."""
    import mujoco
    bid = {m.body(i).name: i for i in range(m.nbody)}
    for i in range(1, m.nbody):
        n = m.body(i).name
        k = bid[_partner(n)]
        if k < i:
            continue
        assert np.allclose(m.body_pos[k], M3 @ m.body_pos[i]) and np.allclose(m.body_quat[i], m.body_quat[k]) \
            and np.allclose(m.body_quat[i], [1, 0, 0, 0]), f"{n}: body frames are not mirror images"
        _sym_inertial(m, i, k)
    paired = set(m.pair_geom1.tolist()) | set(m.pair_geom2.tolist())
    coll = [g for g in range(m.ngeom) if m.geom_bodyid[g]
            and (m.geom_contype[g] or m.geom_conaffinity[g] or g in paired)]
    done = set()
    for g in coll:
        if g in done:
            continue
        b = m.geom_bodyid[g]
        pb = bid[_partner(m.body(b).name)]
        cands = [h for h in coll if m.geom_bodyid[h] == pb and m.geom_type[h] == m.geom_type[g]
                 and h not in done and np.allclose(m.geom_size[h], m.geom_size[g])]
        h = min(cands, key=lambda h: np.abs(M3 @ m.geom_pos[g] - m.geom_pos[h]).max())
        done.update((g, h))
        p = 0.5 * (m.geom_pos[g] + M3 @ m.geom_pos[h])
        m.geom_pos[g] = p
        m.geom_pos[h] = M3 @ p
        if g != h:
            m.geom_quat[h] = _quat_mirror(m.geom_quat[g])
    d = mujoco.MjData(m)
    mujoco.mj_setConst(m, d)


def write_sym_xml(src, dst):
    """src plant XML -> dst with the same symmetrization (symmetrize_model), for
    the CPU grader (GRADE_XML=<dst basename>, dst beside src under build/v6/sim)."""
    import mujoco
    spec = mujoco.MjSpec.from_file(src)
    m = spec.compile()
    m0 = spec.compile()
    symmetrize_model(m)
    for i in range(1, m.nbody):
        b = spec.body(m.body(i).name)
        b.ipos = m.body_ipos[i].copy()
        b.iquat = m.body_iquat[i].copy()
        b.inertia = m.body_inertia[i].copy()
        b.mass = float(m.body_mass[i])
        b.fullinertia = np.full(6, np.nan)
        b.explicitinertial = True
    geoms = spec.geoms
    assert len(geoms) == m.ngeom
    for g, sg in enumerate(geoms):
        # only the geoms symmetrize_model moved (never a mesh geom: its compiled pos
        # carries the mesh's own centring)
        if not (np.allclose(m.geom_pos[g], m0.geom_pos[g]) and np.allclose(m.geom_quat[g], m0.geom_quat[g])):
            assert m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH
            sg.fromto = np.full(6, np.nan)       # pos/quat/size replace a fromto
            sg.pos = m.geom_pos[g].copy()
            sg.quat = m.geom_quat[g].copy()
            sg.size = m.geom_size[g].copy()
    with open(dst, "w") as f:
        f.write(spec.to_xml())
    # the written plant must compile to the symmetrized model
    m2 = mujoco.MjModel.from_xml_path(dst)
    for f_ in ("body_ipos", "body_mass", "body_inertia", "geom_pos"):
        assert np.allclose(getattr(m2, f_), getattr(m, f_), atol=1e-7), f_
    return dst


# =====================================================================
#  the mirror maps over the env's state
# =====================================================================
class EnvMirror:
    """Signed permutations over every leaf of env_mjx.State, built from the
    env's own joint/actuator/obs layouts (mirror.py)."""

    def __init__(self, env):
        import mirror as mm
        self.env = env
        m = env.mj_model
        self.jp_, self.js = mm.joint_perm_signs(m, joints=env._servo_names)   # servo order
        self.ap, self.as_ = mm.action_perm_signs(m, joints=env._act_names)    # policy order
        self.pp, self.ps = mm.joint_perm_signs(m, joints=env._act_names)
        self.op, self.os_ = mm.obs_perm_signs(m, ncmd=(7 if env.ext_cmd else 2),
                                              hist_len=env.obs_hist_len,
                                              joints=env._act_names)
        self.fp, self.fs = mm.frame_perm_signs(m, ncmd=(7 if env.ext_cmd else 2),
                                               joints=env._act_names)
        # qpos / qvel: free base + the servo joints, contiguous in servo order
        assert env._jq0 == 7 and env._jv0 == 6, "free base first"
        assert env._jq1 - env._jq0 == len(env._servo_names) == m.nq - 7
        self.cmd_sign = (np.array([1, -1, -1, 1, -1, 1, 1.0]) if env.ext_cmd
                         else np.array([1, -1.0]))

    # -- primitives ------------------------------------------------------
    @staticmethod
    def _sp(x, perm, sign):
        return x[..., perm] * sign

    def servo_ang(self, x):      # angle-like, servo order (sign flips on roll/yaw)
        return self._sp(x, self.jp_, self.js)

    def servo_sc(self, x):       # per-servo scalar (gain, delay, half-width)
        return x[..., self.jp_]

    def act(self, a):
        return self._sp(a, self.ap, self.as_)

    def pol_ang(self, x):
        return self._sp(x, self.pp, self.ps)

    def obs(self, o):
        return self._sp(o, self.op, self.os_)

    def frame(self, o):
        return self._sp(o, self.fp, self.fs)

    def qpos(self, q):
        import jax.numpy as jp
        base = q[:7] * jp.asarray([1, -1, 1, 1, -1, 1, -1.0], dtype=q.dtype)
        return jp.concatenate([base, self.servo_ang(q[7:])])

    def qvel(self, v):
        import jax.numpy as jp
        base = v[:6] * jp.asarray([1, -1, 1, -1, 1, -1.0], dtype=v.dtype)
        return jp.concatenate([base, self.servo_ang(v[6:])])

    @staticmethod
    def gyro(g):                 # angular velocity: a pseudovector
        return g * np.array([-1.0, 1.0, -1.0], dtype=np.float64).astype(g.dtype)

    @staticmethod
    def wrap(x):
        import jax.numpy as jp
        return jp.mod(x + jp.pi, 2 * jp.pi) - jp.pi

    # -- the whole state ---------------------------------------------------
    def data(self, d, model=None):
        """Mirrored physics state, derived quantities recomputed (mjx.forward)."""
        from mujoco import mjx
        env = self.env
        m = env.model if model is None else model
        d = d.replace(qpos=self.qpos(d.qpos), qvel=self.qvel(d.qvel),
                      qacc_warmstart=self.qvel(d.qacc_warmstart),
                      ctrl=self.servo_ang(d.ctrl))
        return mjx.forward(m, d)

    def state(self, st):
        """M(st). st.data must already be forward-consistent (see forwarded)."""
        import jax.numpy as jp
        S = self
        two = lambda x: x[..., ::-1]                         # noqa: E731  per-foot (L, R)
        ang_rows = lambda x: S.servo_ang(x) if x.shape[-1] == len(S.js) else x  # noqa: E731
        sc_rows = lambda x: S.servo_sc(x) if x.ndim and x.shape[-1] == len(S.js) else x  # noqa: E731
        hist = st.obs_hist
        if hist.shape[0]:
            hist = S.frame(hist)
        cmd_tgt = st.cmd_tgt
        if cmd_tgt.shape[0]:
            cmd_tgt = cmd_tgt * jp.asarray([1, -1, -1.0], dtype=cmd_tgt.dtype)
        dq_qhist = st.dq_qhist
        if dq_qhist.shape[0]:
            dq_qhist = S.pol_ang(dq_qhist)
        assert not np.any(np.asarray(st.trim)), "stance trim state is not mirrored"
        return st._replace(
            data=S.data(st.data),
            obs=S.obs(st.obs),
            prev_action=S.act(st.prev_action),
            prev_action2=S.act(st.prev_action2),
            lg_ema=S.act(st.lg_ema),
            last_target=S.servo_ang(st.last_target),
            air_time=two(st.air_time), last_air=two(st.last_air),
            swing_peak=two(st.swing_peak),
            march_cur=two(st.march_cur), march_last=two(st.march_last),
            cmd=st.cmd * jp.asarray(S.cmd_sign, dtype=st.cmd.dtype),
            cmd_tgt=cmd_tgt,
            gait_phase=S.wrap(st.gait_phase + jp.pi).astype(st.gait_phase.dtype),
            obs_hist=hist,
            head_ref=-st.head_ref,
            lash=sc_rows(st.lash),
            zero_off=S.servo_ang(st.zero_off),
            lag_y=S.servo_ang(st.lag_y), shp_y=S.servo_ang(st.shp_y),
            lim_hp=S.servo_ang(st.lim_hp), lim_hv=S.servo_ang(st.lim_hv),
            act_hist=S.servo_ang(st.act_hist),
            act_delay=sc_rows(st.act_delay),
            imu_R=jp.asarray(M3, st.imu_R.dtype) @ st.imu_R @ jp.asarray(M3, st.imu_R.dtype),
            imu_bias=S.gyro(st.imu_bias),
            gyro_hist=S.gyro(st.gyro_hist),
            dq_qhist=dq_qhist,
            ser_c=sc_rows(st.ser_c), ser_defl=ang_rows(st.ser_defl),
            rp_h=sc_rows(st.rp_h), rp_off=ang_rows(st.rp_off),
            fs_amp=ang_rows(st.fs_amp), fs_defl=ang_rows(st.fs_defl),
            th_t=sc_rows(st.th_t), th_off=sc_rows(st.th_off),
            # zone_mu (friction per floor zone) has no side: it stays as it is
        )


def forwarded(env, st):
    """st with its Data's derived quantities recomputed at its qpos (a stepped
    Data's kinematics lag its qpos by one substep; a mirrored copy is built by
    mjx.forward, so the original must be too for the two to be comparable)."""
    from mujoco import mjx
    return st._replace(data=mjx.forward(env.model, st.data))


def pin_state(env, st, sag_theta_deg=None):
    """Per-episode draws pinned nominal and L/R symmetric (module docstring)."""
    import jax.numpy as jp
    from walker_env import FOOTOFF_SAG_GAIN
    S = EnvMirror(env)
    ad = st.act_delay
    if ad.ndim and ad.shape[0] == len(S.js):
        # the same dead time on a joint and its mirror partner: the left's draw
        left = np.array([n.startswith("L_") or not n.startswith("R_") for n in env._servo_names])
        ad_np = np.asarray(ad)
        ad = jp.asarray(np.where(left, ad_np, ad_np[S.jp_]), dtype=ad.dtype)
    rep = dict(
        servo=jp.asarray(env._nom_servo, dtype=st.servo.dtype),
        zero_off=jp.zeros_like(st.zero_off),
        imu_R=jp.eye(3, dtype=st.imu_R.dtype),
        imu_bias=jp.zeros_like(st.imu_bias),
        act_delay=ad,
    )
    if st.lash.ndim and st.lash.shape[0] == len(S.js):
        rep["lash"] = jp.full_like(st.lash, float(np.mean(np.asarray(st.lash))))
    if st.fs_amp.shape[0]:
        # theta per side (L, R), deg; one value = the same both sides (default: SH's 2.3)
        th = np.broadcast_to(np.deg2rad(2.3 if sag_theta_deg is None else sag_theta_deg), (2,))
        th = jp.asarray(th * FOOTOFF_SAG_GAIN)
        rep["fs_amp"] = (env._fs_part * env._fs_sign * th[env._fs_side]).astype(st.fs_amp.dtype)
    return st._replace(**rep)


# =====================================================================
#  comparison
# =====================================================================
def _names(env):
    base_q = ["x", "y", "z", "qw", "qx", "qy", "qz"]
    base_v = ["vx", "vy", "vz", "wx", "wy", "wz"]
    return base_q + list(env._servo_names), base_v + list(env._servo_names)


def _obs_names(env):
    pj = list(env._act_names)
    cmd = (["c_vx", "c_vy", "c_wz", "c_crouch", "c_lift", "c_fx", "c_fz"] if env.ext_cmd
           else ["c_vx", "c_wz"])
    frame = ([f"q:{n}" for n in pj] + [f"dq:{n}" for n in pj] + ["up_x", "up_y", "up_z"]
             + ["lin_x", "lin_y", "lin_z"] + ["gyro_x", "gyro_y", "gyro_z"]
             + [f"a_prev:{n}" for n in pj] + ["height", "ph_sin", "ph_cos"] + cmd)
    return [f"h{h}:{c}" for h in range(env.obs_hist_len) for c in frame]


SKIP_FIELDS = ("rng", "metrics", "data")


def state_diff(env, S, a_next, b_next):
    """Per field max |b - M(a)|, with the worst channel's name where it has one."""
    import jax
    ma = S.state(forwarded(env, a_next))
    b = forwarded(env, b_next)
    qn, vn = _names(env)
    out = {}
    for fld, nm in ((("qpos", qn)), ("qvel", vn)):
        d = np.abs(np.asarray(getattr(b.data, fld)) - np.asarray(getattr(ma.data, fld)))
        out[f"data.{fld}"] = (float(d.max()), nm[int(d.argmax())])
    for fld in ("xpos", "subtree_com", "sensordata", "geom_xpos"):
        d = np.abs(np.asarray(getattr(b.data, fld)) - _mirror_world(fld, np.asarray(getattr(ma.data, fld))))
        out[f"data.{fld}"] = (float(d.max()), "")
    on = _obs_names(env)
    d = np.abs(np.asarray(b.obs) - np.asarray(ma.obs))
    out["obs"] = (float(d.max()), on[int(d.argmax())])
    for fld in b._fields:
        if fld in SKIP_FIELDS or fld == "obs":
            continue
        x, y = np.asarray(getattr(b, fld)), np.asarray(getattr(ma, fld))
        if x.size == 0:
            continue
        if fld == "gait_phase":
            d = np.abs(np.angle(np.exp(1j * (x - y))))
        else:
            d = np.abs(x.astype(np.float64) - y.astype(np.float64))
        ch = ""
        if d.ndim and d.shape[-1] == len(env._servo_names):
            ch = env._servo_names[int(np.unravel_index(d.argmax(), d.shape)[-1])]
        out[fld] = (float(d.max()), ch)
    # metrics: equal, or negated for the lateral ones
    for k, v in b.metrics.items():
        s = METRIC_SIGN.get(k, 1.0)
        out[f"metric.{k}"] = (float(abs(np.asarray(v) - s * np.asarray(a_next.metrics[k]))), "")
    del jax
    return out


def _mirror_world(fld, x):
    """The mirror of a ma.data field is computed by forward on ma's (already
    mirrored) qpos, so these already ARE the mirrored quantities: identity.
    Kept as a hook in case a field ever needs it."""
    return x


# =====================================================================
#  reward terms (reward is linear in the weights)
# =====================================================================
WEIGHT_NAMES_EXTRA = ("alive_bonus", "fall_cost", "stand_bonus")


class _W:
    """A reward weight held as a traced value but truthy at trace time, so the
    env's `if self.w_x:` branches stay on while `self.w_x * term` follows the
    traced weight."""
    __slots__ = ("v",)

    def __init__(self, v):
        self.v = v

    def __bool__(self):
        return True

    def __mul__(self, o):
        return self.v * o

    def __rmul__(self, o):
        return o * self.v

    def __neg__(self):
        return -self.v

    def __add__(self, o):
        return self.v + o

    def __radd__(self, o):
        return o + self.v

    def __sub__(self, o):
        return self.v - o

    def __rsub__(self, o):
        return o - self.v

    def __truediv__(self, o):
        return self.v / o


def active_weights(env):
    names = []
    for k, v in sorted(vars(env).items()):
        if (k.startswith("w_") or k in WEIGHT_NAMES_EXTRA) and isinstance(v, (int, float)) \
                and not isinstance(v, bool) and float(v) != 0.0:
            names.append(k)
    return names


def make_term_fn(env):
    """jit fn(state, action) -> (K+1,) rewards: row k with only weight k on
    (its contribution, after the weight-free remainder in the last row is
    subtracted), last row with every weight off."""
    import jax
    import jax.numpy as jp
    names = active_weights(env)
    w0 = np.array([float(getattr(env, n)) for n in names])
    rows = np.vstack([np.diag(w0), np.zeros((1, len(names)))])

    def one(st, a, wv):
        saved = {n: getattr(env, n) for n in names}
        try:
            for i, n in enumerate(names):
                setattr(env, n, _W(wv[i]))
            return env.step(st, a).reward
        finally:
            for n, v in saved.items():
                setattr(env, n, v)

    @jax.jit
    def terms(st, a):
        r = jax.vmap(one, in_axes=(None, None, 0))(st, a, jp.asarray(rows))
        return jp.concatenate([r[:-1] - r[-1], r[-1:]])
    return names + ["(weight-free)"], terms


# =====================================================================
#  policy
# =====================================================================
def _hidden_sizes(net_params, fallback):
    """MLP hidden sizes from a checkpoint's param shapes (eval_precision's rule)."""
    try:
        layers = net_params["params"]
        ks = sorted((k for k in layers if k.startswith("hidden_")),
                    key=lambda k: int(k.split("_")[1]))
        return tuple(int(layers[k]["kernel"].shape[1]) for k in ks[:-1])
    except Exception:
        return fallback


def load_policy(run_dir, obs_size, act_size):
    """Deterministic policy a = tanh(loc) of a run's params.pkl, a jax fn."""
    import pickle
    from brax.training.acme import running_statistics
    from brax.training.agents.ppo import networks as ppo_networks
    with open(os.path.join(run_dir, "params.pkl"), "rb") as f:
        params = pickle.load(f)
    net = ppo_networks.make_ppo_networks(
        observation_size=obs_size, action_size=act_size,
        preprocess_observations_fn=running_statistics.normalize,
        policy_hidden_layer_sizes=_hidden_sizes(params[1], (128, 128)),
        value_hidden_layer_sizes=(_hidden_sizes(params[2], (256, 256))
                                  if len(params) > 2 else (256, 256)))
    import jax
    import jax.numpy as jp
    dist = net.parametric_action_distribution

    def pol(obs):
        logits = net.policy_network.apply(params[0], params[1],
                                          obs.astype(jp.float32)[None])[0]
        return dist.mode(logits)
    return jax.jit(pol)


def mirror_params(params, S):
    """A checkpoint's (normalizer, policy[, value]) rewritten as its mirror image:
    pi_M(o) = M_a pi(M_o o), exactly (the obs map folds into the normalizer and
    the first layer, the action map into the last layer's loc half; tanh is odd).
    With (M_o o)_i = s_i o_p(i): mean'_p(i) = s_i mean_i, std'_p(i) = std_i,
    W0'[p(i)] = s_i W0[i]; loc'_j = s_j loc_q(j) (q, s the action map)."""
    import copy
    norm, pol = params[0], copy.deepcopy(params[1])
    op, os_ = np.asarray(S.op), np.asarray(S.os_)
    ap, as_ = np.asarray(S.ap), np.asarray(S.as_)

    def obs_fold(x, signed):
        x = np.asarray(x)
        y = np.empty_like(x)
        y[op] = x * (os_ if signed else 1.0)
        return y
    rep = dict(mean=obs_fold(norm.mean, True), std=obs_fold(norm.std, False),
               summed_variance=obs_fold(norm.summed_variance, False))
    norm2 = norm.replace(**rep) if hasattr(norm, "replace") else norm._replace(**rep)
    layers = pol["params"]
    ks = sorted(layers, key=lambda k: int(k.split("_")[1]))
    W0 = np.asarray(layers[ks[0]]["kernel"])
    W0n = np.empty_like(W0)
    W0n[op] = W0 * os_[:, None]
    layers[ks[0]]["kernel"] = W0n
    Wl, bl = np.asarray(layers[ks[-1]]["kernel"]), np.asarray(layers[ks[-1]]["bias"])
    na = Wl.shape[1] // 2
    col = np.concatenate([ap, na + ap])
    sg = np.concatenate([as_, np.ones(na)])
    layers[ks[-1]]["kernel"] = (Wl[:, col] * sg).astype(Wl.dtype)
    layers[ks[-1]]["bias"] = (bl[col] * sg).astype(bl.dtype)
    out = (norm2, pol) + tuple(params[2:])
    return out


def write_mirrored_run(src, dst, S):
    """dst/ = src/ (config.json, params.pkl) with the policy mirrored: grade it
    beside src to split a yaw between the policy and the grading env."""
    import pickle
    import shutil
    os.makedirs(dst, exist_ok=True)
    for f in os.listdir(src):
        if f.endswith(".json"):
            shutil.copy(os.path.join(src, f), dst)
    with open(os.path.join(src, "params.pkl"), "rb") as f:
        params = pickle.load(f)
    with open(os.path.join(dst, "params.pkl"), "wb") as f:
        pickle.dump(mirror_params(params, S), f)


# =====================================================================
#  plant L/R audit
# =====================================================================
def _partner(name):
    if name.startswith("L_"):
        return "R_" + name[2:]
    if name.startswith("R_"):
        return "L_" + name[2:]
    return name


def plant_audit(env, tol=1e-9):
    """Every L/R pair of the env's compiled model (and env tables) that is not
    a mirror image, as rows (what, L, R, |diff|). World-frame comparison at
    the mirrored home pose (qpos0, base at y = 0)."""
    import mujoco
    m = env.mj_model
    d = mujoco.MjData(m)
    d.qpos[:] = m.qpos0
    mujoco.mj_forward(m, d)
    rows = []

    def add(what, a, b, diff):
        if diff > tol:
            rows.append((what, a, b, float(diff)))

    # home pose itself must be mirror-symmetric
    S = EnvMirror(env)
    qm = np.concatenate([d.qpos[:7] * [1, -1, 1, 1, -1, 1, -1],
                         np.asarray(S.servo_ang(np.asarray(d.qpos[7:])))])
    add("qpos0 (home pose) vs its mirror", "", "", np.abs(qm - d.qpos).max())

    def bname(i):
        return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) or f"body{i}"

    bid = {bname(i): i for i in range(m.nbody)}
    seen = set()
    for i in range(1, m.nbody):
        n = bname(i)
        k = bid.get(_partner(n))
        if k is None:
            add(f"body {n}: no mirror partner", n, "", 1.0)
            continue
        if (min(i, k), max(i, k)) in seen:
            continue
        seen.add((min(i, k), max(i, k)))
        tag = n if i == k else f"{n}/{bname(k)}"
        add(f"body {tag} mass (kg)", m.body_mass[i], m.body_mass[k],
            abs(m.body_mass[i] - m.body_mass[k]))
        Ri = d.ximat[i].reshape(3, 3)
        Rk = d.ximat[k].reshape(3, 3)
        Ii = Ri @ np.diag(m.body_inertia[i]) @ Ri.T
        Ik = Rk @ np.diag(m.body_inertia[k]) @ Rk.T
        add(f"body {tag} world inertia (kg m^2, max elem)", "", "", np.abs(M3 @ Ii @ M3 - Ik).max())
        add(f"body {tag} CoM world (m)", d.xipos[i].round(5).tolist(), d.xipos[k].round(5).tolist(),
            np.abs(M3 @ d.xipos[i] - d.xipos[k]).max())
        add(f"body {tag} origin world (m)", d.xpos[i].round(5).tolist(), d.xpos[k].round(5).tolist(),
            np.abs(M3 @ d.xpos[i] - d.xpos[k]).max())

    # geoms: matched within mirrored bodies by mirrored world position
    gfields = ("geom_type", "geom_size", "geom_friction", "geom_solref", "geom_solimp",
               "geom_condim", "geom_contype", "geom_conaffinity", "geom_margin", "geom_gap",
               "geom_priority", "geom_solmix")
    gname = lambda g: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}"  # noqa: E731
    paired = set(m.pair_geom1.tolist()) | set(m.pair_geom2.tolist())
    done = set()
    for g in range(m.ngeom):
        if g in done:
            continue
        b = m.geom_bodyid[g]
        pb = bid[_partner(bname(b))] if b else 0
        cands = [h for h in range(m.ngeom) if m.geom_bodyid[h] == pb
                 and m.geom_type[h] == m.geom_type[g] and h not in done]
        if not cands:
            add(f"geom {gname(g)}: no mirror partner", gname(g), "", 1.0)
            continue
        dist = [np.abs(M3 @ d.geom_xpos[g] - d.geom_xpos[h]).max() for h in cands]
        h = cands[int(np.argmin(dist))]
        done.update((g, h))
        tag = gname(g) if g == h else f"{gname(g)}/{gname(h)}"
        acts = lambda x: bool(m.geom_contype[x] or m.geom_conaffinity[x] or x in paired)  # noqa: E731
        if not (acts(g) or acts(h)):
            tag += " (visual)"
        add(f"geom {tag} world position (m)", "", "", min(dist))
        Rg = d.geom_xmat[g].reshape(3, 3)
        Rh = d.geom_xmat[h].reshape(3, 3)
        # a box/sphere/plane is its own mirror image up to an axis flip; compare the
        # unsigned axes
        add(f"geom {tag} world orientation (|axis| elem)", "", "",
            np.abs(np.abs(M3 @ Rg @ M3) - np.abs(Rh)).max())
        for f in gfields:
            a, c = np.atleast_1d(getattr(m, f)[g]), np.atleast_1d(getattr(m, f)[h])
            add(f"geom {tag} {f[5:]}", a.round(6).tolist(), c.round(6).tolist(),
                np.abs(a.astype(float) - c.astype(float)).max())

    # joints and dofs (servo order)
    for i, n in enumerate(env._servo_names):
        k = S.jp_[i]
        if k < i:
            continue
        sg = S.js[i]
        ji, jk = m.joint(n), m.joint(env._servo_names[k])
        di, dk = ji.dofadr[0], jk.dofadr[0]
        lo, hi = m.jnt_range[ji.id]
        exp = (lo, hi) if sg > 0 else (-hi, -lo)
        add(f"joint {n}/{env._servo_names[k]} range (rad)", m.jnt_range[ji.id].round(5).tolist(),
            m.jnt_range[jk.id].round(5).tolist(), np.abs(np.array(exp) - m.jnt_range[jk.id]).max())
        for f in ("dof_damping", "dof_armature", "dof_frictionloss"):
            add(f"joint {n}/{env._servo_names[k]} {f[4:]}", getattr(m, f)[di], getattr(m, f)[dk],
                abs(getattr(m, f)[di] - getattr(m, f)[dk]))
        add(f"joint {n}/{env._servo_names[k]} stiffness", m.jnt_stiffness[ji.id],
            m.jnt_stiffness[jk.id], abs(m.jnt_stiffness[ji.id] - m.jnt_stiffness[jk.id]))
        a_i, a_k = i, k                                     # actuator i drives servo i
        for f in ("actuator_gainprm", "actuator_biasprm", "actuator_gear"):
            x, y = getattr(m, f)[a_i], getattr(m, f)[a_k]
            add(f"actuator {n}/{env._servo_names[k]} {f[9:]}", "", "", np.abs(x - y).max())
        cr_i, cr_k = m.actuator_ctrlrange[a_i], m.actuator_ctrlrange[a_k]
        exp = cr_i if sg > 0 else (-cr_i[1], -cr_i[0])
        add(f"actuator {n}/{env._servo_names[k]} ctrlrange", cr_i.round(5).tolist(),
            cr_k.round(5).tolist(), np.abs(np.array(exp) - cr_k).max())
        fr_i, fr_k = m.actuator_forcerange[a_i], m.actuator_forcerange[a_k]
        exp = fr_i if sg > 0 else (-fr_i[1], -fr_i[0])
        add(f"actuator {n}/{env._servo_names[k]} forcerange", fr_i.round(5).tolist(),
            fr_k.round(5).tolist(), np.abs(np.array(exp) - fr_k).max())

    # env tables, servo order: scalars (perm) and angles (perm + sign)
    def tab(name, x, angle):
        x = np.asarray(x, dtype=float)
        if x.ndim == 0 or x.shape[-1] != len(S.js):
            return
        y = x[..., S.jp_] * (S.js if angle else 1.0)
        dd = np.abs(y - x)
        if dd.max() > tol:
            j = int(np.unravel_index(dd.argmax(), dd.shape)[-1])
            add(f"env.{name} ({env._servo_names[j]} vs mirror)", x[..., j].round(6).tolist(),
                x[..., S.jp_[j]].round(6).tolist(), dd.max())

    for nm in ("_kp_prof", "_kd_prof", "_stall_prof", "_w0_prof", "servo_kp_scale",
               "_tick_dir", "_ad_lo", "_ad_hi", "_act_delay_extra", "_fs_mask", "_fs_part",
               "_mimic_w", "_roll_mask", "_fs_k"):
        v = getattr(env, nm, None)
        if v is not None:
            tab(nm, v, False)
    for nm in ("_sdefault", "_default", "_tick_ctr"):
        tab(nm, getattr(env, nm), True)
    # policy ranges: mirrored as (lo, hi) -> (-hi, -lo) on the flipped joints
    lo, hi = np.asarray(env._lo, float), np.asarray(env._hi, float)
    pp, ps = S.pp, S.ps
    elo = np.where(ps > 0, lo[pp], -hi[pp])
    ehi = np.where(ps > 0, hi[pp], -lo[pp])
    for nm, x, y in (("_lo", lo, elo), ("_hi", hi, ehi)):
        dd = np.abs(x - y)
        if dd.max() > tol:
            j = int(dd.argmax())
            add(f"env.{nm} ({env._act_names[j]} vs mirror)", x[j], y[j], dd.max())
    for nm in ("_soft_lo", "_soft_hi"):
        pass  # derived from _lo/_hi
    # foot-off sag layout: sign flips with the roll joints (both are roll axes)
    if getattr(env, "_fs_on", False):
        sgn = np.asarray(env._fs_sign, float)
        dd = np.abs(sgn[S.jp_] * S.js - sgn) * np.asarray(env._fs_mask)
        add("env._fs_sign (sag direction) vs mirror", sgn.tolist(), "", dd.max())
        add("env.footoff_sag ranges L vs R (deg)", list(env.footoff_sag.get("L", ())),
            list(env.footoff_sag.get("R", ())),
            np.abs(np.asarray(env._fs_lo[0] - env._fs_lo[1])).max()
            + np.abs(np.asarray(env._fs_hi[0] - env._fs_hi[1])).max())
    # per-leg reference tables (L row vs R row)
    for nm in ("_lift_ch", "_lift_ck"):
        v = getattr(env, nm, None)
        if v is not None:
            v = np.asarray(v, float)
            add(f"env.{nm} L vs R row", v[0].round(6).tolist(), v[1].round(6).tolist(),
                np.abs(v[0] - v[1]).max())
    fr = np.asarray(env._foot_rel0, float)
    add("env._foot_rel0 L vs mirrored R (m)", fr[0].round(5).tolist(), fr[1].round(5).tolist(),
        np.abs(M3 @ fr[0] - fr[1]).max())
    # the action -> target map (full map: default + span * a)
    rng = np.random.default_rng(0)
    a = rng.uniform(-1, 1, size=(64, len(env._act_names)))
    def tgt(x):
        x = np.asarray(x)
        span = np.where(x >= 0, hi - np.asarray(env._default), np.asarray(env._default) - lo)
        return np.asarray(env._default) + span * x
    t1 = tgt(a)[:, pp] * ps
    t2 = tgt(a[:, S.ap] * S.as_)
    add("action->target map: target(Ma) vs M target(a) (rad)", "", "", np.abs(t1 - t2).max())
    return rows


# =====================================================================
#  the step test
# =====================================================================
def nudge(st, rel=1e-7, seed=0):
    """st with every float leaf of the physics state scaled by (1 + rel*u), u
    in [-1, 1]: the float-noise baseline."""
    import jax
    import jax.numpy as jp
    k = jax.random.PRNGKey(seed)

    def f(x):
        nonlocal k
        if not hasattr(x, "dtype") or not jp.issubdtype(x.dtype, jp.floating) or x.size == 0:
            return x
        k, s = jax.random.split(k)
        return x * (1 + rel * jax.random.uniform(s, x.shape, x.dtype, -1, 1))
    d = st.data.replace(qpos=f(st.data.qpos), qvel=f(st.data.qvel))
    return st._replace(data=d)


def settle(env, st):
    """st with every leaf cast to the dtype env.step returns it in (under x64 a
    reset state carries float64 leaves the step hands back as float32; a scan
    carry must keep its dtypes)."""
    import jax
    import jax.numpy as jp
    out = jax.eval_shape(env.step, st, jp.zeros(env.action_size, jp.float32))
    return jax.tree_util.tree_map(lambda x, s: jp.asarray(x, s.dtype), st, out)


def start_state(env, seed, sag=None):
    import jax
    return settle(env, pin_state(env, jax.jit(env.reset)(jax.random.PRNGKey(seed)), sag))


def walk_state(env, pol, seed, warmup, sag=None):
    """A state after `warmup` steps of the policy walking the env's fixed command,
    from a reset whose per-episode draws are pinned (pin_state)."""
    import jax
    st = start_state(env, seed, sag)
    step = jax.jit(env.step)

    @jax.jit
    def run(st):
        def body(s, _):
            a = pol(s.obs)
            return step(s, a), (a, s.data.qvel[5])
        return jax.lax.scan(body, st, None, length=warmup)
    st, (acts, wz) = run(st)
    return st, np.asarray(wz)


def compare_runs(env, S, s0, n, actions=None, pol=None, b0=None, terms=None):
    """Step s0 and b0 (default M s0) side by side for n steps: open loop with
    `actions` (A gets a_t, B gets M a_t) or closed loop with `pol` on both.
    Returns per-step state diffs and reward-term mismatches."""
    import jax
    step = jax.jit(env.step)
    a_st = forwarded(env, s0)
    b_st = S.state(a_st) if b0 is None else forwarded(env, b0)
    out = []
    for t in range(n):
        if pol is not None:
            a_a = pol(a_st.obs)
            a_b = pol(b_st.obs)
        else:
            a_a = actions[t]
            a_b = S.act(actions[t]) if b0 is None else actions[t]
        rec = {}
        if terms is not None:
            names, tf = terms
            ta, tb = np.asarray(tf(a_st, a_a)), np.asarray(tf(b_st, a_b))
            rec["terms"] = {nm: float(abs(x - y)) for nm, x, y in zip(names, ta, tb)}
            rec["terms_a"] = {nm: float(x) for nm, x in zip(names, ta)}
        a_nx, b_nx = step(a_st, a_a), step(b_st, a_b)
        rec["reward"] = float(abs(a_nx.reward - b_nx.reward))
        rec["done"] = (float(a_nx.done), float(b_nx.done))
        if b0 is None:
            rec["state"] = state_diff(env, S, a_nx, b_nx)
        else:
            rec["state"] = _plain_diff(env, a_nx, b_nx)
        if pol is not None:
            rec["policy_equiv"] = float(np.abs(np.asarray(pol(S.obs(a_st.obs)))
                                               - np.asarray(S.act(a_a))).max())
        out.append(rec)
        a_st, b_st = a_nx, b_nx
    return out


def _plain_diff(env, a, b):
    """Baseline: b against a itself (no mirror)."""
    qn, vn = _names(env)
    out = {}
    for fld, nm in (("qpos", qn), ("qvel", vn)):
        d = np.abs(np.asarray(getattr(b.data, fld)) - np.asarray(getattr(a.data, fld)))
        out[f"data.{fld}"] = (float(d.max()), nm[int(d.argmax())])
    on = _obs_names(env)
    d = np.abs(np.asarray(b.obs) - np.asarray(a.obs))
    out["obs"] = (float(d.max()), on[int(d.argmax())])
    return out


def ref_check(env, S, n=721):
    """q_ref(Mcmd, phase + pi) vs M q_ref(cmd, phase) over a phase sweep and a
    set of commands (forward, backward, turning, sidestep)."""
    import jax
    import jax.numpy as jp
    cmds = [(0.15, 0, 0, 1, 0, 0, 0), (0.24, 0, 0, 1, 0, 0, 0), (-0.1, 0, 0, 1, 0, 0, 0),
            (0.15, 0, 0.5, 1, 0, 0, 0), (0.0, 0.1, 0, 1, 0, 0, 0), (0.1, 0.05, -0.3, 1, 0, 0, 0)]
    ph = np.linspace(-np.pi, np.pi, n)
    worst = 0.0
    where = ""
    f = jax.jit(jax.vmap(env._mimic_ref, in_axes=(None, 0, None)))
    for c in cmds:
        c = jp.asarray(c, jp.float32)
        for freq in (0.7, 0.8):
            qa = np.asarray(f(c, jp.asarray(ph), freq))
            qb = np.asarray(f(c * jp.asarray(S.cmd_sign, jp.float32),
                              jp.asarray(np.mod(ph + 2 * np.pi, 2 * np.pi) - np.pi), freq))
            d = np.abs(qb - np.asarray(S.pol_ang(qa)))
            if d.max() > worst:
                worst = float(d.max())
                j = int(np.unravel_index(d.argmax(), d.shape)[1])
                where = f"{env._act_names[j]} cmd={np.asarray(c).round(2).tolist()} f={freq}"
    return worst, where


def yaw_rollouts(env, S, pol, seeds, steps, warm, sag=None):
    """Closed-loop walks with pi and with pi_M(o) = M pi(M o), from the same
    pinned resets; mean yaw rate after `warm` steps, per seed."""
    import jax
    step = jax.jit(env.step)

    def pol_m(o):
        return S.act(pol(S.obs(o)))

    res = {"pi": [], "pi_M": []}
    for nm, p in (("pi", pol), ("pi_M", pol_m)):
        @jax.jit
        def run(st, p=p):
            def body(s, _):
                a = p(s.obs)
                nx = step(s, a)
                eq = pol(S.obs(s.obs)) - S.act(pol(s.obs))     # pi's own equivariance error
                return nx, (nx.data.qvel[5], nx.done, nx.metrics["vx_body"], eq)
            return jax.lax.scan(body, st, None, length=steps)
        starts = [start_state(env, sd, sag) for sd in seeds]
        batch = jax.tree_util.tree_map(lambda *x: jax.numpy.stack(x), *starts)
        _, (WZ, DONE, VX, EQ) = jax.jit(jax.vmap(run))(batch)
        for i, sd in enumerate(seeds):
            wz, done, vx, eq = (np.asarray(WZ[i]), np.asarray(DONE[i]), np.asarray(VX[i]),
                                np.asarray(EQ[i]))
            fell = bool(done.any())
            end = int(np.argmax(done)) if fell else steps
            res[nm].append(dict(seed=int(sd), wz=float(np.mean(wz[warm:end])) if end > warm else None,
                                vx=float(np.mean(vx[warm:end])) if end > warm else None,
                                fell=fell,
                                equiv_mean=(eq[warm:end].mean(0).tolist() if end > warm else None),
                                equiv_rms=(float(np.sqrt((eq[warm:end] ** 2).mean()))
                                           if end > warm else None)))
    return res


def onset_rollouts(env, S, pol, seeds, sag=None, vx=0.15, stand_steps=100, walk_steps=500,
                   window=(50, 200)):
    """The compass probe's shape in the MJX env: stand `stand_steps` (the gait
    clock coasts to env.clock_stand_coast and holds), then walk vx straight
    for walk_steps. Mean yaw rate over `window` (walk steps; the compass grades
    1 s after the command change to 4 s) and over the rest (steady walking).

    Four arms separate the clock's fixed start phase from a policy L/R bias:
      pi  @ +c   the env as trained (coast to +c: left swings first)
      pi  @ -c   the same policy started on the mirrored phase
      piM @ +c   the policy's mirror image, as-trained start
      piM @ -c   the exact mirror world of arm 1 (env mirror-exact => -arm 1
                 in distribution)
    """
    import jax
    import jax.numpy as jp
    c0 = env.clock_stand_coast
    stand = jp.asarray((0, 0, 0, 1, 0, 0, 0), jp.float32)
    walk = jp.asarray((vx, 0, 0, 1, 0, 0, 0), jp.float32)

    def pol_m(o):
        return S.act(pol(S.obs(o)))

    out = {}
    for coast in (c0, -c0):
        env.clock_stand_coast = coast
        try:
            step = jax.jit(env.step)        # a fresh trace: the coast target is a trace constant
            for nm, p in (("pi", pol), ("piM", pol_m)):
                def run(st, p=p, step=step):
                    def body(s, _):
                        nx = step(s, p(s.obs))
                        return nx, (nx.data.qvel[5], nx.done, nx.gait_phase)
                    st = st._replace(cmd=stand)
                    st, (_, d1, ph) = jax.lax.scan(body, st, None, length=stand_steps)
                    st = st._replace(cmd=walk)
                    st, (wz, d2, _) = jax.lax.scan(body, st, None, length=walk_steps)
                    return wz, jp.maximum(d1.max(), d2.max()), ph[-1]
                starts = [start_state(env, sd, sag) for sd in seeds]
                batch = jax.tree_util.tree_map(lambda *x: jp.stack(x), *starts)
                WZ, F, PH = jax.jit(jax.vmap(run))(batch)
                WZ, F = np.asarray(WZ), np.asarray(F)
                ok = F < 0.5
                a, b = window
                out[f"{nm}@{coast:+.2f}"] = dict(
                    onset=float(WZ[ok, a:b].mean()), steady=float(WZ[ok, b:].mean()),
                    onset_per_seed=WZ[ok, a:b].mean(1).round(3).tolist(),
                    falls=int((~ok).sum()), stand_phase=float(np.asarray(PH).mean()))
        finally:
            env.clock_stand_coast = c0
    return out


# =====================================================================
#  the gate's check (tests/test_env_mirror.py)
# =====================================================================
# The LG recipe's env flags (night job 1214002209, run
# robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s21): the selftest builds
# its env through train_mjx.build_env_kw, as the trainer does.
LG_FLAGS = (
    "--out mirror_selftest --robot --xml bimo_biped_v6legs_meas_sole.xml --precision "
    "--action-map full --ctrl-within-stops --servo-kp-scale asbuilt --quantize --mjx-impl warp "
    "--floor-contacts feet --family loco --walk-submix 0.25,0.25 --cmd-v-range 0.05,0.24 "
    "--turn-emph --mimic-lift 0.02 --swing-height 0.025 --w-mimic 1.5 --feet-phase-s2 0.002 "
    "--w-feet-phase 2.0 --backlash-deg 0,0.25 --zero-offset-deg 2 --torso-mass-range 0.4 "
    "--torso-com-y 0.015 --imu-mount-deg 3 --eval-scenarios walk_steps_L,walk_steps_R "
    "--stop-grace-s 0.75 --w-low-swing 0 --joint-frictionloss 0.35 "
    "--joint-frictionloss-range 0.1,0.4 --gyro-delay-max 1 --w-action-rate 0.3 "
    "--servo-kd-range 0.12,1.0 --servo-kp-range 0.6,1.2 --gyro-gain-range 0.7,1.6 "
    "--act-delay-types sts3215=2:4,sts3250=0:1 --fw-goal-speed --act-lag 2.65,8 "
    "--act-lag-order 1 --act-lag-scale sts2026 --clock-coast-stand 1.5708 --w-squeeze 1.0 "
    "--fw-shaper 8 --steps 300000000 --contact-mu 0.3,0.7 "
    "--servo-envelope hip_pitch=2.0:0.87,knee=2.0:1.0 --supply-voltage 12 --w-qacc 4e-5 "
    "--w-action-acc 1.0 --seed 103 --dq-obs-window 2,3 --dq-obs-quantum 50 "
    "--gait-freq 0.7,0.8 --w-joint-speed 0.2 --joint-speed-soft 120 "
    "--footoff-sag L=3.2:9.6,R=1.45:4.35 --cmd-volume 1.0 --mimic-volume-ref "
    "--loop-gain-range 1.0,1.45 --w-mirror-loss 1.0 --num-evals 12")

# float32-stored state (the shaper / loop-gain / obs leaves are cast to float32 by
# the env): their mirror can differ by float32 rounding of values computed in a
# different order; everything else is float64 under x64
F32_FIELDS = ("obs", "obs_hist", "shp_y", "lg_ema", "lag_y", "last_target", "act_hist",
              "lim_hp", "lim_hv", "prev_action", "prev_action2", "fs_defl", "dq_qhist")


def selftest(warm=20, n=3, seed=0, vx=0.15):
    """The env step's mirror check on the LG recipe's env with the plant
    symmetrized (symmetrize_plant): what is left is the env code's. Returns
    {'state': {field: max}, 'terms': {term: max}, 'reward': max, 'ref': max,
    'plant': [rows]}. Run it under x64 (JAX_ENABLE_X64=1)."""
    import jax
    import train_mjx
    kw = train_mjx.build_env_kw(train_mjx.make_parser().parse_args(LG_FLAGS.split()))
    env = build_env(kw, sym_plant=True, cmd=(vx, 0, 0, 1, 0, 0, 0))
    S = EnvMirror(env)
    out = {"ref": ref_check(env, S, n=181)[0],
           "plant": [r for r in plant_audit(env)
                     if "(visual)" not in r[0]
                     and not r[0].startswith("env.footoff_sag ranges")]}
    step = jax.jit(env.step)
    rng = np.random.default_rng(seed)
    st = start_state(env, seed)
    for _ in range(warm):
        st = step(st, jax.numpy.asarray(rng.uniform(-0.3, 0.3, env.action_size), jax.numpy.float32))
    acts = [jax.numpy.asarray(rng.uniform(-0.5, 0.5, env.action_size), jax.numpy.float32)
            for _ in range(n)]
    recs = compare_runs(env, S, st, n, actions=acts, terms=make_term_fn(env))
    sm, tm = {}, {}
    for r in recs:
        for k, v in r["state"].items():
            sm[k] = max(sm.get(k, 0.0), v[0])
        for k, v in r["terms"].items():
            tm[k] = max(tm.get(k, 0.0), v)
    out.update(state=sm, terms=tm, reward=max(r["reward"] for r in recs),
               done=[r["done"] for r in recs])
    return out


# =====================================================================
#  CLI
# =====================================================================
def _fmt(rows, k=8):
    return "\n".join(f"  {w:<64s} {v[0]:.3e}  {v[1]}" for w, v in rows[:k])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--run", default="robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s21_s128r24")
    ap.add_argument("--runs-dir", default=os.path.join(ROOT, "sim", "runs"))
    ap.add_argument("--x64", action="store_true", help="jax_enable_x64 (float64 physics)")
    ap.add_argument("--impl", default="jax", choices=("jax", "warp"))
    ap.add_argument("--vx", type=float, default=0.15)
    ap.add_argument("--sag", default="symmetric", choices=("symmetric", "off"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--warmup", type=int, default=300, help="policy steps before s")
    ap.add_argument("--n", type=int, default=50, help="steps compared after s")
    ap.add_argument("--yaw-seeds", type=int, default=0, help="closed-loop yaw rollouts (pi, pi_M)")
    ap.add_argument("--yaw-steps", type=int, default=500)
    ap.add_argument("--no-plant", action="store_true")
    ap.add_argument("--yaw-only", action="store_true", help="only the closed-loop yaw rollouts")
    ap.add_argument("--onset-seeds", type=int, default=0,
                    help="walk-from-stand rollouts (onset_rollouts), 4 arms x this many seeds")
    ap.add_argument("--sag-deg", default=None,
                    help="foot-off sag preload theta, deg: one value (both sides) or L,R "
                         "(default 2.3 both; the step test needs L = R)")
    ap.add_argument("--sym-plant", action="store_true",
                    help="symmetrize the plant first (isolates the env code)")
    ap.add_argument("--json", help="write the full result here")
    ap.add_argument("--write-sym-xml", metavar="SRC:DST",
                    help="write plant SRC symmetrized as DST (both under build/v6/sim), and exit")
    ap.add_argument("--write-mirror", metavar="DIR",
                    help="write --run's mirror-image policy (mirror_params) as a run dir, and exit")
    ap.add_argument("--selftest", action="store_true",
                    help="the gate's check (selftest()), printed as JSON; implies --x64")
    args = ap.parse_args(argv)

    import jax
    if args.x64 or args.selftest:
        jax.config.update("jax_enable_x64", True)
    if args.write_sym_xml:
        import paths
        src = paths.v6_plant(args.write_sym_xml.split(":")[0])
        dst = paths.v6_plant(args.write_sym_xml.split(":")[1])
        print(f"wrote {write_sym_xml(src, dst)}")
        return dst
    if args.write_mirror:
        run_dir = os.path.join(args.runs_dir, args.run)
        env = build_env(run_config(run_dir))
        S = EnvMirror(env)
        write_mirrored_run(run_dir, args.write_mirror, S)
        pol = load_policy(run_dir, env.obs_size, env.action_size)
        polm = load_policy(args.write_mirror, env.obs_size, env.action_size)
        o = jax.numpy.asarray(np.random.default_rng(0).normal(size=env.obs_size), jax.numpy.float32)
        err = float(np.abs(np.asarray(polm(o)) - np.asarray(S.act(pol(S.obs(o))))).max())
        print(f"wrote {args.write_mirror}: |pi_M(o) - M pi(M o)| = {err:.2e}")
        return err
    if args.selftest:
        r = selftest()
        print(json.dumps(r, default=lambda o: float(o) if np.isscalar(o) else str(o)))
        return r
    run_dir = os.path.join(args.runs_dir, args.run)
    cfg = run_config(run_dir)
    env = build_env(cfg, impl=args.impl, cmd=(args.vx, 0, 0, 1, 0, 0, 0), sag=args.sag,
                    sym_plant=args.sym_plant)
    S = EnvMirror(env)
    sag_deg = (None if args.sag_deg is None
               else tuple(float(x) for x in args.sag_deg.split(",")))
    if sag_deg is not None and len(sag_deg) == 1:
        sag_deg = sag_deg[0]
    res = {"sag_deg": sag_deg, "run": args.run, "x64": args.x64, "impl": args.impl, "vx": args.vx, "sag": args.sag,
           "sym_plant": args.sym_plant}
    print(f"env: {args.run}  impl={args.impl}  x64={args.x64}  sag={args.sag}  sym_plant={args.sym_plant}  "
          f"substeps={env.n_substeps}  obs={env.obs_size}  act={env.action_size}")

    if not args.no_plant and not args.yaw_only:
        rows = plant_audit(env)
        rows.sort(key=lambda r: -r[3])
        res["plant"] = [list(map(lambda x: x if isinstance(x, (str, float, list)) else float(x), r))
                        for r in rows]
        print(f"\n[plant] {len(rows)} L/R differences above 1e-9 (largest first):")
        for r in rows[:40]:
            print(f"  {r[3]:.3e}  {r[0]}  L={r[1]}  R={r[2]}")

    w, where = ref_check(env, S)
    res["ref"] = {"max": w, "where": where}
    print(f"\n[ref] imitation reference mirror mismatch: {w:.3e} rad ({where})")

    pol = load_policy(run_dir, env.obs_size, env.action_size)
    if not args.yaw_only:
        s, wz_warm = walk_state(env, pol, args.seed, args.warmup, sag_deg)
        print(f"\n[s] after {args.warmup} policy steps: yaw rate mean {wz_warm[len(wz_warm) // 3:].mean():+.3f} rad/s, "
              f"done={float(s.done)}, phase={float(s.gait_phase):+.3f}")

        names, tf = make_term_fn(env)
        terms = (names, tf)
        print(f"[terms] {len(names) - 1} active weights: {', '.join(names[:-1])}")

        # open loop: the policy's own next n actions from s, recorded
        step = jax.jit(env.step)
        acts, st = [], forwarded(env, s)
        for _ in range(args.n):
            a = pol(st.obs)
            acts.append(a)
            st = step(st, a)

        def summarize(tag, recs):
            first, last = recs[0]["state"], recs[-1]["state"]
            worst_t = {}
            for r in recs:
                for k, v in r["state"].items():
                    if v[0] >= worst_t.get(k, (-1, ""))[0]:
                        worst_t[k] = v
            top = sorted(worst_t.items(), key=lambda kv: -kv[1][0])
            print(f"\n[{tag}] step 1, largest per field:")
            print(_fmt(sorted(first.items(), key=lambda kv: -kv[1][0]), 10))
            print(f"[{tag}] over {len(recs)} steps, largest per field:")
            print(_fmt(top, 10))
            rw = [r["reward"] for r in recs]
            print(f"[{tag}] |reward_B - reward_A|: step 1 {rw[0]:.3e}, max {max(rw):.3e}")
            if "terms" in recs[0]:
                tmax = {}
                for r in recs:
                    for k, v in r["terms"].items():
                        tmax[k] = max(tmax.get(k, 0.0), v)
                tt = sorted(tmax.items(), key=lambda kv: -kv[1])
                print(f"[{tag}] reward terms, max |B - A| over the run: "
                      + ", ".join(f"{k} {v:.2e}" for k, v in tt[:8]))
            if "policy_equiv" in recs[0]:
                pe = [r["policy_equiv"] for r in recs]
                print(f"[{tag}] policy equivariance |pi(Mo) - M pi(o)|: mean {np.mean(pe):.3e}, "
                      f"max {max(pe):.3e}")
            return {"step1": first, "worst": dict(top),
                    "reward": rw, "terms_max": (tmax if "terms" in recs[0] else None),
                    "policy_equiv": [r.get("policy_equiv") for r in recs],
                    "qpos_t": [r["state"]["data.qpos"][0] for r in recs],
                    "done": [r["done"] for r in recs]}

        recs = compare_runs(env, S, s, args.n, actions=acts, terms=terms)
        res["open_loop"] = summarize("open loop", recs)
        base = compare_runs(env, S, s, args.n, actions=acts, b0=nudge(s))
        res["baseline"] = {"qpos_t": [r["state"]["data.qpos"][0] for r in base],
                           "obs_t": [r["state"]["obs"][0] for r in base],
                           "reward": [r["reward"] for r in base]}
        print(f"\n[baseline] s vs s nudged 1e-7: qpos mismatch step 1 {base[0]['state']['data.qpos'][0]:.3e}, "
              f"step {args.n} {base[-1]['state']['data.qpos'][0]:.3e}; mirror: step 1 "
              f"{recs[0]['state']['data.qpos'][0]:.3e}, step {args.n} {recs[-1]['state']['data.qpos'][0]:.3e}")
        recs = compare_runs(env, S, s, args.n, pol=pol)
        res["closed_loop"] = summarize("closed loop (policy both sides)", recs)

    if args.yaw_seeds:
        y = yaw_rollouts(env, S, pol, range(100, 100 + args.yaw_seeds), args.yaw_steps, 100,
                         sag=sag_deg)
        res["yaw"] = y
        for nm in ("pi", "pi_M"):
            w_ = [r["wz"] for r in y[nm] if r["wz"] is not None]
            print(f"[yaw] {nm:4s}: mean wz {np.mean(w_):+.4f} rad/s over {len(w_)} walks "
                  f"(falls {sum(r['fell'] for r in y[nm])}); per seed "
                  + " ".join(f"{v:+.3f}" for v in w_))
        wp = np.mean([r["wz"] for r in y["pi"] if r["wz"] is not None])
        wm = np.mean([r["wz"] for r in y["pi_M"] if r["wz"] is not None])
        print(f"[yaw] env share (wz_pi + wz_piM)/2 = {(wp + wm) / 2:+.4f}; "
              f"policy share (wz_pi - wz_piM)/2 = {(wp - wm) / 2:+.4f} rad/s")
        eqm = np.mean([r["equiv_mean"] for r in y["pi"] if r["equiv_mean"] is not None], axis=0)
        eqr = np.mean([r["equiv_rms"] for r in y["pi"] if r["equiv_rms"] is not None])
        print(f"[yaw] policy equivariance along pi's walks: rms {eqr:.3f}; signed mean per action "
              "channel (pi(Mo) - M pi(o)): "
              + ", ".join(f"{n} {v:+.3f}" for n, v in zip(env._act_names, eqm)))
    if args.onset_seeds:
        o = onset_rollouts(env, S, pol, list(range(200, 200 + args.onset_seeds)), sag=sag_deg,
                           vx=args.vx)
        res["onset"] = o
        for k, v in o.items():
            print(f"[onset] {k:10s}: wz onset window {v['onset']:+.4f}, steady {v['steady']:+.4f} rad/s "
                  f"(falls {v['falls']}, stand phase {v['stand_phase']:+.3f})")
    if args.json:
        with open(args.json, "w") as f:
            json.dump(res, f, indent=1, default=lambda o: float(o) if np.isscalar(o) else str(o))
    return res


if __name__ == "__main__":
    main()
