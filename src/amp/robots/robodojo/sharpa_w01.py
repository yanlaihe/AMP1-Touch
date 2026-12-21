# W01 joint limits and taxel centers adapted for AMP1-Touch from Sharpa Group assets.
# See NOTICE.md for Apache-2.0 attribution and changes.
"""RoboDojo dual X5A with left/right Sharpa W01 hands, in TacMap action order."""

from dataclasses import replace
from math import cos, radians, sin

from amp.contracts.embodiment import (
    ActionSegment, EmbodimentSpec, EndEffectorSpec, HandSpec, TactileSpec,
)
from amp.robots.robodojo import embodiment as x5

NAME = "robodojo_dual_x5_sharpa"

# P0, composed position-mode *_with_flange.usda on both sides. Suffix, lower/upper
# (rad), physxJoint:maxJointVelocity (rad/s), converted from degrees.
_FOUR_JOINTS = (("MCP_FE", radians(-10), 1.570799922, 16.076926127),
                ("MCP_AA", -0.349099972, 0.349099972, 16.076926127),
                ("PIP", 0., 1.745299957, 11.618316159),
                ("DIP", 0., 1.396299887, 14.665947163))
_DIGITS = {
    "thumb": (("CMC_FE", -0.174500002, 1.919899861, 11.840767874),
              ("CMC_AA", -0.349099972, 0.349099972, 11.840767874),
              ("MCP_FE", -0.523599941, 1.396299887, 16.076926127),
              ("MCP_AA", -0.349099972, 0.349099972, 16.076926127),
              ("IP", 0., radians(100), 11.618315094)),
    "index": _FOUR_JOINTS,
    "middle": _FOUR_JOINTS,
    "ring": _FOUR_JOINTS,
    "pinky": (("CMC", 0., 0.261799970, 35.074161788),) + _FOUR_JOINTS,
}
FINGERS = {side: {finger: tuple(f"{side}_{finger}_{row[0]}" for row in rows)
                  for finger, rows in _DIGITS.items()} for side in x5.SIDES}
JOINTS = {side: tuple(j for group in fingers.values() for j in group)
          for side, fingers in FINGERS.items()}
LOWER = tuple(lo for rows in _DIGITS.values() for _, lo, _, _ in rows)
UPPER = tuple(hi for rows in _DIGITS.values() for _, _, hi, _ in rows)
VEL_LIMIT = tuple(vel for rows in _DIGITS.values() for _, _, _, vel in rows)
# W01_firmware_joint_limits/joint_soft_limits.py, radians, in the same action order.
# The firmware's rounded -0.174533 is just below the USD -10 degree MCP_FE stop.
# Intersect the independent limits here. Preset calibration also checks the coupled FE/AA lookup tables.
_FIRMWARE_LOWER = ((-0.087266, -0.314159, -0.436332, -0.314159, 0.)
                   + (-0.174533, -0.314159, 0., 0.) * 3
                   + (0., -0.174533, -0.314159, 0., 0.))
SOFT_LOWER = tuple(max(hard, soft) for hard, soft in zip(LOWER, _FIRMWARE_LOWER, strict=True))
SOFT_UPPER = ((1.832596, 0.314159, 1.308997, 0.314159, 1.658063)
              + (1.466077, 0.314159, 1.658063, 1.308997) * 3
              + (0.261799, 1.466077, 0.314159, 1.658063, 1.308997))
TIPS = {side: {f: (f"{side}_{f}_fingertip", f"{side}_{f}_elastomer") for f in _DIGITS}
        for side in x5.SIDES}
PALM_LINK = {s: f"{s}_hand_C_MC" for s in x5.SIDES}

# General postures in radians. Opposition uses centre taxels and outward normals at
# [120,120] on the W01 pads. For three digits the thumb opposes the index/middle midpoint.
_STRAIGHT = (0., 0., 0., 0.)
_CURLED = (1.05, 0., 1.2, 0.8)
_TRIPOD_FLEX = (0.65, 0.22, 0.6175, 0.3575)
PRESETS = {
    "open": (0.,) * 22,
    "power": (1.04, 0., 0.55, 0., 0.63) + (0.90, 0., 0.70, 0.68) + _CURLED * 2 + (0.10,) + _CURLED,
    "pinch2": ((1.823805, 0.132627, -0.386929, 0.3141, 1e-05)
               + (1.062876, 0.086434, 0.482678, 1e-05) + _STRAIGHT * 2 + (0.,) + _STRAIGHT),
    "pinch3": ((1.832586, 0.122112, -0.325145, 0.3141, 1e-05)
               + (1.276592, -0.058491, 1e-05, 1e-05)
               + (0.892256, 0.106651, 0.805186, 1e-05) + _STRAIGHT + (0.,) + _STRAIGHT),
    "tripod": ((1.82898, 0.126429, -0.357111, 0.3141, 1e-05)
               + (1.294714, -0.050216, 1e-05, 1e-05)
               + (0.821653, 0.096071, 0.840096, 0.051324) + _TRIPOD_FLEX + (0.05,) + _TRIPOD_FLEX),
    "point": (1.10, 0., 0.65, 0., 0.8) + _STRAIGHT + _CURLED * 2 + (0.16,) + _CURLED,
}

# P0 simulation mount: T_link6,F (Ry(+pi/2)) times T_F,palm (29.5 mm along +Z_F).
T_FLANGE_EE = (0., 0., 1., 0.116070,
               0., 1., 0., -0.000002,
               -1., 0., 0., -0.00024363,
               0., 0., 0., 1.)
# TCP in each palm (hand_C_MC) frame. Origin: the midpoint of the thumb and index wave_01 pad-centre
# taxels [120,120] at the pinch2 calibration posture. Axes are the measured pad geometry at that
# posture: +x approach (the palm normal, made orthogonal to y), +y the pad-opposition (closing) axis,
# +z completes the frame. The left thumb pad lies on the -y side, the right one on the +y side
# (thumb_axis_sign -1 / +1). Derived by tools/derive_tcp_frame.py from the composed URDF FK.
T_EE_TCP = {
    "left": (0.992134669772, -0.125175065553, -0.0, 0.09426776638,
             0.011436500862, 0.090645440898, -0.995817558839, -0.023569581243,
             0.124651528206, 0.987985124892, 0.091364049316, 0.112345527471,
             0., 0., 0., 1.),
    "right": (0.993028454869, 0.117874882058, 0.0, 0.094303055971,
              -0.016079270551, 0.135458656774, 0.990652516962, 0.023518593217,
              0.116773048597, -0.983746138231, 0.136409642754, 0.112336330708,
              0., 0., 0., 1.),
}
# Centre taxel [120,120] and outward normal of each pad in its elastomer link frame, from the
# wave_01 tactileSensor_map_{TH,4F}_{point,normal}.npy files (the thumb has its own map; the other
# four fingers share one). The left and right hands share these maps.
_PAD_TH = ((7.958e-05, -0.022784796, -0.00494245), (0.021710094, -0.441562456, -0.89696782))
_PAD_4F = ((2.0932e-05, -0.01985961, -0.005856417), (0.025300484, -0.088901693, -0.995719024))
PADS = {"thumb": _PAD_TH, **{f: _PAD_4F for f in ("index", "middle", "ring", "pinky")}}
DESCRIPTION_SHA256 = 'f97557cc02c0106ef412db64600e961c7cabb1ce40767f12e36d6de9867340eb'

_SAMPLES_PER_STEP = 10
_CHANNELS = {
    # TacMap emits blurred depth codes. Physical depth is sampled before quantization and blur.
    "tacmap": {"shape": (240, 240), "dtype": "uint8", "unit": "code", "frame": "elastomer_normal"},
    "depth": {"shape": (240, 240), "dtype": "float32", "unit": "mm", "frame": "elastomer_normal"},
    "force": {"shape": (3,), "dtype": "float32", "unit": "N", "frame": "elastomer", "temporal": True},
    "contact_pos": {"shape": (3,), "dtype": "float32", "unit": "m", "frame": "elastomer", "temporal": True},
    "in_contact": {"shape": (), "dtype": "float32", "unit": "0/1", "frame": "elastomer", "temporal": True},
    "pose": {"shape": (7,), "dtype": "float32", "unit": "m,m,m,1,1,1,1", "frame": "world_xyz_wxyz"},
}


def robodojo_dual_x5_sharpa(description_sha256: str = DESCRIPTION_SHA256, *,
                           tactile: bool = False) -> EmbodimentSpec:
    """X5 arms, drive, workspace and camera identities from the existing RoboDojo declaration."""
    base = x5.robodojo_dual_x5(description_sha256)
    ees, action, pads = [], [], []
    for arm in base.arms:
        side = arm.name
        hand = HandSpec(side=side, joints=JOINTS[side], lower=LOWER, upper=UPPER,
                        soft_lower=SOFT_LOWER, soft_upper=SOFT_UPPER,
                        thumb_axis_sign=1 if side == "right" else -1,
                        vel_limit=VEL_LIMIT, fingers=FINGERS[side], tips=TIPS[side], presets=PRESETS,
                        pads=PADS)
        # EE axes name unsigned TCP coordinates. thumb_axis_sign orients closing_axis.
        ee = EndEffectorSpec(name=f"{side}_hand", arm=side, ee_link=PALM_LINK[side], hand=hand,
                             T_flange_ee=T_FLANGE_EE, T_ee_tcp=T_EE_TCP[side],
                             closing_axis="y", approach_axis="x")
        ees.append(ee)
        action.extend((ActionSegment("joint_pos_abs", side, len(arm.joints)),
                       ActionSegment("hand_joint_pos_abs", ee.name, len(hand.joints))))
        if tactile:
            pads.extend(TactileSpec(f"{ee.name}.{finger}", ee.name, elastomer, grid=(240, 240),
                                    samples_per_step=_SAMPLES_PER_STEP, channels=_CHANNELS)
                        for finger, (_, elastomer) in hand.tips.items())
    wrist_mounts = {x5.WRIST_CAMERAS[s]: x5.EE_LINK[s] for s in x5.SIDES}
    cameras = tuple(replace(c, mount=wrist_mounts[c.name]) if c.name in wrist_mounts else c
                    for c in base.cameras)
    return replace(base, name=NAME, end_effectors=tuple(ees), cameras=cameras,
                   action=tuple(action), tactile=tuple(pads))


FRANKA_SHA256 = "cb44d9d92a42495d578571f31e55775372a1a1352eec3dc2caf6675fe5219e55"


def robodojo_franka_sharpa(description_sha256: str = FRANKA_SHA256, *, tactile: bool = False) -> EmbodimentSpec:
    """Single Panda, left W01 and C4 optics in the shared RoboDojo tabletop frame."""
    base = robodojo_dual_x5_sharpa(description_sha256, tactile=tactile)
    arm = replace(base.arms[0], joints=tuple(f"panda_joint{i}" for i in range(1, 8)),
                  q_min=(-2.8973,-1.7628,-2.8973,-3.0718,-2.8973,-.0175,-2.8973),
                  q_max=(2.8973,1.7628,2.8973,-.0698,2.8973,3.7525,2.8973),
                  q_home=(0.5214065246, -0.9839285623, -0.5012136097, -2.5770829391, -1.4869510638, 2.2288891293, -1.5662061086), qd_max=(2.175,)*4+(2.61,)*3,
                  base_link="panda_link0", flange_link="panda_link8")
    angle = radians(-15)
    c, s = cos(angle), sin(angle)
    ee = replace(base.end_effectors[0], T_flange_ee=(
        c, -s, 0., 0., s, c, 0., 0., 0., 0., 1., .020 + .0295, 0., 0., 0., 1.),
        # The model commands this hand by joint vectors; the named postures stay operator-side.
        hand=replace(base.end_effectors[0].hand, named_postures=False))
    wrist = next(cam for cam in base.cameras if cam.name == "cam_left_wrist")
    return replace(base, name="robodojo_franka_sharpa", arms=(arm,), end_effectors=(ee,),
                   cameras=(base.cameras[0], replace(wrist, mount="panda_link8")),
                   action=(ActionSegment("joint_pos_abs", arm.name, 7), base.action[1]),
                   tactile=tuple(p for p in base.tactile if p.end_effector == ee.name))


FRANKA_RIGHT_SHA256 = "d0e587ebc5cc172d0b3b514f9f908874d22c3412e8f808c8ebf6214781fc6af2"


def robodojo_franka_sharpa_right(description_sha256: str = FRANKA_RIGHT_SHA256, *,
                                tactile: bool = False) -> EmbodimentSpec:
    """Coffee-station Panda with a right W01, in the shared tabletop root frame."""
    base = robodojo_dual_x5_sharpa(description_sha256, tactile=tactile)
    panda = robodojo_franka_sharpa(description_sha256)
    arm = replace(panda.arms[0], name="right",
                  q_home=(0., .115, 0., -1.974, 0., 3.66, -1.832596))
    c, s = cos(radians(15)), sin(radians(15))
    ee = replace(base.end_effectors[1], T_flange_ee=(
        c, -s, 0., 0., s, c, 0., 0., 0., 0., 1., .0495, 0., 0., 0., 1.),
        hand=replace(base.end_effectors[1].hand, named_postures=False))
    wrist = next(cam for cam in base.cameras if cam.name == "cam_right_wrist")
    return replace(base, name="robodojo_franka_sharpa_right", arms=(arm,), end_effectors=(ee,),
                   cameras=(base.cameras[0], replace(wrist, mount="panda_link8")),
                   action=(ActionSegment("joint_pos_abs", arm.name, 7), base.action[3]),
                   tactile=tuple(replace(p, channels={**p.channels,
                       "loaded": {"shape": (), "dtype": "float32", "unit": "0/1", "frame": "elastomer", "temporal": True},
                       "force_tcp": {"shape": (3,), "dtype": "float32", "unit": "N", "frame": "tcp", "temporal": True},
                   }) for p in base.tactile if p.end_effector == ee.name))
