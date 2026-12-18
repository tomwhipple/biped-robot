"""Leg odometry: the planar pose (x, y, yaw) from the joint angles, the IMU and the hip servos' load (#88).

The robot has no sensor for its own position. While a foot stands still on the floor, the leg above it
measures the torso's motion: the sole is fixed in the world, the joint angles say where the torso is
relative to the sole, and the IMU says how the torso is turned.

    odo = LegOdom()
    x, y, yaw = odo.step(q, quat, load)     # once per control tick; q (rad) and load (share of the servo's
                                            # full torque, joint frame) in LEG order, quat (w, x, y, z)
    GoalSource(goal, odo.pose)              # link/sources.py: pose_fn -> (x, y, yaw)

One tick:

  1. The hip roll link is not where its encoder says: the play and flex between servo and link give way with
     the torque, several degrees at the stance hip, and a leg's length below that is centimetres sideways. The
     servo's load register (its position controller's output) says which way and how much:
     link = encoder + HIP_ROLL_FLEX * load. The factor holds for the hips and servo gains it was fitted on.
  2. Each sole's position from the torso (leg_fk, the as-built leg), turned by the IMU's roll and pitch into
     the heading frame: x forward, y left, z up, yaw taken out.
  3. Which foot is loaded, from measured evidence only: where the torso stands between the two soles (0 over
     the right one, 1 over the left), and the soles' heights from the same kinematics: a foot more than
     LIFT[1] above the other carries nothing. No gait phase and no command is read.
  4. The torso moves by minus the motion of the loaded sole as seen from the torso, in the world frame given
     by the yaw. In double support both soles say so and are averaged by their share of the weight.
  5. The yaw is the IMU's fused yaw (firmware/components/imu/fusion.cpp, the gyro integrated at its own rate),
     relative to the first tick.

Assumptions, and what breaks them: the loaded sole does not slide on the floor (a slip is invisible here); the
floor is level; the other joints' play is not modelled; the IMU's yaw drifts with its gyro bias, since nothing
here corrects it. How good it is, against the overhead tag tracker: docs/design-v6/2026-12-18-leg-odometry.md.

The firmware's twin is firmware/components/legodom (header only, float32); firmware/host/test_legodom.cpp holds
it to golden() below, and tests/test_leg_odom.py holds that test's table to this file.
"""
from __future__ import annotations

import math

# The joint order of `q` and `load`: the bus order of the legs' 12 joints (firmware obs/bus_map.h).
LEG = ("R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle", "L_hip_roll", "L_hip_pitch", "L_knee", "L_ankle",
       "R_hip_yaw", "L_hip_yaw", "R_ankle_roll", "L_ankle_roll")
_IL = (9, 4, 5, 6, 7, 11)       # yaw, roll, pitch, knee, ankle, ankle roll of the left leg in LEG order
_IR = (8, 0, 1, 2, 3, 10)

# The as-built leg, m (build/v6/sim/bimo_biped_v6legs_meas_sole.xml; tests/test_leg_odom.py holds them to it).
HIP_Y = 0.042                   # torso origin -> hip yaw axis, outboard
YAW_ROLL = 0.04511              # down the chain: yaw axis -> roll axis -> pitch axis -> knee -> ankle -> ankle roll
ROLL_PITCH = 0.050
THIGH = 0.110
SHIN = 0.110
ANKLE_ROLL = 0.058
SOLE = (0.010, 0.0185, -0.01836)    # ankle roll axis -> centre of the sole's contact face (y outboard)

HIP_ROLL_FLEX = 0.67            # rad at the hip roll link per full servo load (fitted: the record, "The fit")
BAND = (0.25, 0.75)             # the weight moves over this part of the way from the right sole to the left
LIFT = (0.006, 0.012)           # m: a sole this much higher than the other is leaving the floor .. is off it
                                # (lower goes wrong fast, higher does not: the record, "The lift heights")
MIN_SPAN = 0.02                 # m: soles closer together than this (sideways) do not say where the weight is


def _rx(a, p):
    c, s = math.cos(a), math.sin(a)
    return p[0], c * p[1] - s * p[2], s * p[1] + c * p[2]


def _ry(a, p):
    c, s = math.cos(a), math.sin(a)
    return c * p[0] + s * p[2], p[1], -s * p[0] + c * p[2]


def _rz(a, p):
    c, s = math.cos(a), math.sin(a)
    return c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]


def leg_fk(yaw, roll, pitch, knee, ankle, ankle_roll, side):
    """The centre of the sole's contact face in the torso frame, m. side: +1 left, -1 right."""
    p = _rx(ankle_roll, (SOLE[0], SOLE[1] * side, SOLE[2]))
    p = _ry(ankle, (p[0], p[1], p[2] - ANKLE_ROLL))
    p = _ry(-knee, (p[0], p[1], p[2] - SHIN))
    p = _ry(pitch, (p[0], p[1], p[2] - THIGH))
    p = _rx(roll, (p[0], p[1], p[2] - ROLL_PITCH))
    p = _rz(yaw, (p[0], p[1], p[2] - YAW_ROLL))
    return p[0], p[1] + HIP_Y * side, p[2]


def yaw_of(quat):
    w, x, y, z = quat
    return math.atan2(2.0 * (x * y + w * z), 1.0 - 2.0 * (y * y + z * z))


def to_heading(quat, yaw, p):
    """A torso-frame vector in the heading frame: turned by the attitude quat (w, x, y, z), its yaw taken out."""
    w, x, y, z = quat
    v = ((1.0 - 2.0 * (y * y + z * z)) * p[0] + 2.0 * (x * y - w * z) * p[1] + 2.0 * (x * z + w * y) * p[2],
         2.0 * (x * y + w * z) * p[0] + (1.0 - 2.0 * (x * x + z * z)) * p[1] + 2.0 * (y * z - w * x) * p[2],
         2.0 * (x * z - w * y) * p[0] + 2.0 * (y * z + w * x) * p[1] + (1.0 - 2.0 * (x * x + y * y)) * p[2])
    return _rz(-yaw, v)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def ramp(x, lo, hi):
    """0 at and below lo, 1 at and above hi, linear between."""
    return min(1.0, max(0.0, (x - lo) / (hi - lo)))


class LegOdom:
    """The estimator; see the module doc. `share` is the left foot's share of the weight at the last tick."""

    def __init__(self, flex=HIP_ROLL_FLEX, band=BAND, lift=LIFT):
        self.flex, self.band, self.lift = flex, band, lift
        self.reset()

    def reset(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw
        self.share = 0.5
        self._feet = None           # the soles at the last tick, heading frame: (left, right)
        self._imu_yaw = 0.0

    def pose(self):
        return self.x, self.y, self.yaw

    def _share(self, left, right):
        span = left[1] - right[1]
        s = ramp(-right[1] / span, *self.band) if span > MIN_SPAN else 0.5
        dz = left[2] - right[2]
        s *= 1.0 - ramp(dz, *self.lift)                     # the left sole is in the air
        return s + (1.0 - s) * ramp(-dz, *self.lift)        # the right one is

    def soles(self, q, quat, load):
        """Both soles in the heading frame (left, right), and the IMU's yaw."""
        yaw = yaw_of(quat)
        out = []
        for ix, side in ((_IL, 1.0), (_IR, -1.0)):
            a = [q[i] for i in ix]
            a[1] += self.flex * load[ix[1]]
            out.append(to_heading(quat, yaw, leg_fk(*a, side)))
        return out, yaw

    def step(self, q, quat, load):
        # A joint, attitude or hip load that is not a number: hold the pose for this tick. The soles of the last good
        # tick stay, so the next good one takes up the motion in between.
        if not all(math.isfinite(v) for v in (*q, *quat, load[_IL[1]], load[_IR[1]])):
            return self.pose()
        feet, imu_yaw = self.soles(q, quat, load)
        share = self._share(feet[0], feet[1])
        if self._feet is not None:
            yaw1 = self.yaw + wrap(imu_yaw - self._imu_yaw)
            c0, s0, c1, s1 = math.cos(self.yaw), math.sin(self.yaw), math.cos(yaw1), math.sin(yaw1)
            w = 0.5 * (share + self.share)
            for a, b, k in ((self._feet[0], feet[0], w), (self._feet[1], feet[1], 1.0 - w)):
                self.x += k * ((c0 * a[0] - s0 * a[1]) - (c1 * b[0] - s1 * b[1]))
                self.y += k * ((s0 * a[0] + c0 * a[1]) - (s1 * b[0] + c1 * b[1]))
            self.yaw = yaw1
        self._feet, self._imu_yaw, self.share = feet, imu_yaw, share
        return self.x, self.y, self.yaw


def golden_inputs(n=100):
    """A made-up walk: both feet, a lift on each side, turning through +-pi, tilted, loaded. Not in it: soles too
    close together and readings that are not numbers; both sides test those on their own."""
    out = []
    for k in range(n):
        p = 2.0 * math.pi * k / 50.0
        s, c = math.sin(p), math.cos(p)
        left, right = max(0.0, s), max(0.0, -s)             # the foot in the air
        q = [0.10 * s + 0.02, -0.35 - 0.30 * right + 0.08 * c, -0.70 - 0.60 * right, -0.35 - 0.30 * right - 0.08 * c,
             0.10 * s - 0.02, -0.35 - 0.30 * left - 0.08 * c, -0.70 - 0.60 * left, -0.35 - 0.30 * left + 0.08 * c,
             0.05 * c, -0.04 * c, -0.10 * s, -0.09 * s]
        roll, pitch, yaw = 0.04 * s, 0.03 * c, 3.0 + 0.008 * k          # the yaw goes through +-pi
        a, b, d = 0.5 * roll, 0.5 * pitch, 0.5 * yaw
        cr, sr, cp, sp, cy, sy = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(d), math.sin(d)
        quat = (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy)
        load = [0.0] * 12
        load[0], load[4] = -0.2 * left, 0.2 * right
        out.append((q, quat, load))
    return out


def golden(n=100):
    """(x, y, yaw, share) after every tick of golden_inputs: what firmware/host/test_legodom.cpp must reproduce."""
    o = LegOdom()
    return [(*o.step(*a), o.share) for a in golden_inputs(n)]
