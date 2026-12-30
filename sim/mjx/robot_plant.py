"""The robot's training plant: the env settings that make BimoMJXEnv /
BimoWalkerEnv the 17-joint robot (DESIGN.md). One place, so the trainer (train_mjx.py --robot), the referee and
the tests configure the same robot.

Nothing here is read by the envs themselves: a run's config.json pins every
value explicitly (the kp map as {actuator: factor}, the holds as
{actuator: deg}), so a later edit here never re-means an old run.

    ROBOT_XML        build/v6/sim/bimo_biped_v6ar.xml (CAD inertials; weighed masses
                     replace them once the parts exist, issue #82)
    policy joints    the 12 leg joints -- 6 per leg, ankle roll included
    held joints      neck yaw at 0 (the camera looks ahead), and -- where
                     the plant has them -- both arms at their folded rest
                     pose, shoulder 15 deg forward and elbow folded 95 deg
                     (cad/v6/dimensions_v6.ARM_REST, DESIGN.md 5.4: there the
                     arms clear every leg joint's full range)
    stiffness        the robot's servo set (DESIGN.md section 4): the hip
                     rolls are STS3250s (the model's 4x), the ankle-roll and
                     knee STS3215s run the bench's P 96 / D 0 (~2.8x). The
                     STS3250s' larger stall and speed ARE modelled since
                     2026-10-10 (SERVO_TYPES_ROBOT -> servo_types; before,
                     the env had one STS3215 envelope)
    hip pitch        policy range -120 deg flexion (the leg link's relief
                     gives 120; DESIGN.md section 3)
    payload          none: the camera is in the head, which the plant models
    imitation        the sole-level ankle reference (mimic_sole_level)

Pure python + mujoco (no jax), so the CPU side imports it without the MJX
stack.
"""
import functools
import os
import sys

import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import paths  # noqa: E402
ROBOT_XML = "bimo_biped_v6ar.xml"
# the body as built 2026-10-24: 12 leg servos + the control board, no pack, Pi,
# head, neck or arms (build_v6_inertia.asbuilt_legs; `--robot --xml` selects it)
ROBOT_LEGS_XML = "bimo_biped_v6legs.xml"
# the same bodies with the joint stops MEASURED on the robot 2026-11-02 (gen_plant_v6.
# measured_stops; `--robot --xml bimo_biped_v6legs_meas.xml`). Their ctrlranges keep the
# action map a --ctrl-within-stops run has on the plants above, so such a checkpoint
# warm-starts on them unchanged; a --ctrl-physical run's map is the joint range, which
# they widen -- physical-mode runs stay on the plants above (tests/test_plant_measured.py)
ROBOT_LEGS_MEAS_XML = "bimo_biped_v6legs_meas.xml"
# v6legs_meas with the sole friction MEASURED on the robot 2026-11-04 (gen_plant_v6.measured_sole:
# mu 0.5, torsional 0, pad priority, "flat" pads; `--robot --xml bimo_biped_v6legs_meas_sole.xml`).
# Only the pads differ (tests/test_plant_sole.py); docs/design-v6/2026-11-04-sole-friction.md
ROBOT_LEGS_MEAS_SOLE_XML = "bimo_biped_v6legs_meas_sole.xml"
ROBOT_MEAS_XML = "bimo_biped_v6ar_meas.xml"
# the full (v9) robot on the legs recipe's measured sole: v6ar_meas with gen_plant_v6.measured_sole()
# pads -- the armed walking plant (2026-12-18, #417; docs/design-v6/2026-12-18-walk-v9.md)
ROBOT_MEAS_SOLE_XML = "bimo_biped_v6ar_meas_sole.xml"

# rest pose per held joint role (deg); a joint the plant does not have is
# simply not held. The arms' values are cad/v6/dimensions_v6.ARM_REST
# (tests/test_v6_design_gates.py pins them to it and to the plant's qpos0).
HOLD_DEG = {"neck_yaw": 0.0, "shoulder": -15.0, "elbow": -95.0}
SERVO_TYPES_ROBOT = {"hip_roll": "sts3250"}   # walker_env.SERVO_TYPES; the rest are STS3215
KP_SCALE = "planb"              # env_mjx.SERVO_KP_PRESETS; "robot" (STS3250 hip rolls) is passed explicitly until the SIL obs-spec test follows it
HIP_FLEX_DEG = 120.0


# A 17-servo stand-in for tests, until the committed plant carries the arms:
# sim/gen_plant_v6.py with the as-drawn arm geometry (upper arm and forearm
# 160 mm with an elbow servo, the shoulder girdle and its servos on the
# torso, CAD link masses, the elbow servo on the upper arm -- the get-up
# study's r6_asdrawn_rom120 arms).
# Generator defaults otherwise (geometry-derived inertials, not the CAD ones
# the committed plant carries): it exercises the 17-servo layout, it is not
# the robot's mass model.
ARMS_TEST_PARAMS = dict(
    arms=True, arm_z=0.09016, arm_len=0.16, arm_elbow=True, arm_fore_len=0.16,
    arm_shoulder_x=0.0, arm_shoulder_y_extra=0.023, arm_cad_servos=True,
    arm_elbow_servo_upper=True,
    arm_girdle=True, arm_mass=0.0278, arm_fore_mass=0.0415, m_girdle=0.084,
    arm_hold=HOLD_DEG["shoulder"], arm_elbow_hold=HOLD_DEG["elbow"],
    hip_pitch_range=(-120.0, 90.0))


def write_arms_test_plant(path):
    """Write the 17-servo stand-in plant (ARMS_TEST_PARAMS) to path."""
    sim_dir = os.path.normpath(os.path.join(HERE, ".."))
    if sim_dir not in sys.path:
        sys.path.insert(0, sim_dir)
    from gen_plant_v6 import DesignParams, build_xml
    with open(path, "w") as f:
        f.write(build_xml(DesignParams(**ARMS_TEST_PARAMS)))
    return path


def robot_xml_path(xml=None):
    """Absolute path of the robot plant (a bare basename resolves in build/v6/sim/)."""
    xml = xml or ROBOT_XML
    if os.path.exists(xml):
        return os.path.abspath(xml)
    return paths.v6_plant(xml)


def _role(name):
    for side in ("L_", "R_"):
        if name.startswith(side):
            return name[2:]
    return name


@functools.lru_cache(maxsize=None)
def actuated_joints(path):
    """The plant's actuated joint names, in actuator order."""
    m = mujoco.MjModel.from_xml_path(path)
    return tuple(m.joint(int(j)).name for j in m.actuator_trnid[:, 0])


def hold_unpoliced(cfg, xml):
    """A run's config for grading on plant `xml`: the neck and arm servos the run knows nothing of
    (a legs-only run, held_joints empty, put on an armed plant) are held at HOLD_DEG. A run that
    records its own holds keeps them, and on a plant without neck and arms nothing is added: cfg
    comes back as it is.

    A held servo gets the stiffness factor of the run's own hip yaw: both are STS3215s at the
    factory P, and every preset gives them one factor (walker_env.SERVO_KP_PRESETS)."""
    if cfg.get("held_joints"):
        return cfg
    held = {n: HOLD_DEG[_role(n)] for n in actuated_joints(xml) if _role(n) in HOLD_DEG}
    if not held:
        return cfg
    cfg = dict(cfg, held_joints=held)
    kp = cfg.get("servo_kp_scale")
    if isinstance(kp, dict):
        yaw = kp.get("L_hip_yaw", kp.get("hip_yaw", 1.0))
        cfg["servo_kp_scale"] = {**{n: yaw for n in held}, **kp}
    return cfg


def is_robot_model(m):
    """The robot's plant, told apart from every prototype plant by what it
    has: the ankle-roll joints (the 6-DOF leg) and a mounted IMU, plus -- on
    the plants that have a head -- the camera site. The legs-only as-built
    plant (ROBOT_LEGS_XML) has no head; every v6 plant has the `imu` site. The
    referee keys its per-plant conditions on this, not on a file name."""
    names = {m.joint(j).name for j in range(m.njnt)}
    sites = {m.site(i).name for i in range(m.nsite)}
    has_head = "neck_yaw" in names
    return ({"L_ankle_roll", "R_ankle_roll"} <= names and "imu" in sites
            and ("camera" in sites or not has_head))


def robot_env_kwargs(xml=None):
    """Env kwargs for the robot plant, resolved against the plant's own
    actuators: held_joints lists only the neck/arm servos it has, and the
    stiffness map is explicit per actuator (what config.json records)."""
    sim_dir = os.path.normpath(os.path.join(HERE, ".."))
    if sim_dir not in sys.path:
        sys.path.insert(0, sim_dir)
    from walker_env import servo_kp_scale_vector   # jax-free copy
    path = robot_xml_path(xml)
    m = mujoco.MjModel.from_xml_path(path)
    names = [m.joint(int(j)).name for j in m.actuator_trnid[:, 0]]
    held = {n: HOLD_DEG[_role(n)] for n in names if _role(n) in HOLD_DEG}
    scale = servo_kp_scale_vector(names, KP_SCALE)
    kp_map = {n: float(s) for n, s in zip(names, scale) if s != 1.0}
    # the robot as built (DESIGN.md section 4): STS3250 at the hip rolls --
    # their stall/speed envelope, not just the stiffness credit (2026-10-10)
    types = {n: SERVO_TYPES_ROBOT[_role(n)] for n in names if _role(n) in SERVO_TYPES_ROBOT}
    return dict(xml_path=path, held_joints=held, servo_kp_scale=kp_map, servo_types=types,
                hip_flex_deg=HIP_FLEX_DEG, payload_mass=0.0,
                mimic_sole_level=True)
