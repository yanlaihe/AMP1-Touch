"""Regenerate the Sharpa hand and TacMap prompt tables from the embodiment.

Run from the checkout with PYTHONPATH=src python tools/generate_sharpa_references.py.
"""

from pathlib import Path

from amp.harnesses.overlays import ROOT
from amp.robots.robodojo.sharpa_w01 import robodojo_dual_x5_sharpa, robodojo_franka_sharpa


def vector_hand_reference(spec) -> str:
    """The hand of a robot whose agent commands joint vectors only (no named postures)."""
    ee = spec.end_effectors[0]
    hand = ee.hand
    R = [[ee.T_ee_tcp[4 * i + j] for j in range(3)] for i in range(3)]
    offset = ", ".join(f"{v:g}" for v in ee.T_ee_tcp[3:12:4])
    side = hand.side
    lines = [
        "## Sharpa W01 hand control", "",
        f"One Franka Panda arm has {len(spec.arms[0].joints)} joints and one {spec.arms[0].name} W01 hand "
        f"with {len(hand.joints)} joints.", "",
        "The hand is commanded by joint angles in radians, in the order of the table below. There are no",
        "named postures, and `gripper()` does not apply to it; `home()` moves the arm only and leaves the",
        "hand command as it is.", "",
        "Bind a hand with `h = ep.ee(ee)`. `h.hand(q, duration=...)` moves all the joints to `q` over",
        "`duration` seconds and waits for the execution chunk; joints beyond their soft limits are limited",
        "and listed in `clipped`. `h.hand(fingers={finger: angles}, duration=...)` changes only the named",
        "fingers, with angles in the order below; the other fingers keep their commanded angles.", "",
        "`h.hand_state()` returns measured `q` and commanded `cmd` in hand joint order, also available in",
        "`ep.observe()[\"robot\"][\"hands\"][ee]`. `ep.observe()[\"held\"]` is None or contains an `object`",
        "and a `reason`.", "",
        "With every joint at 0 the index, middle, ring and little fingers are straight and point along the",
        "palm's +z axis. For those four fingers, positive MCP_FE, PIP and DIP angles curl the finger",
        "toward the palm side (+x) and positive MCP_AA angles move the fingertip toward +y (away from the",
        "thumb). The thumb is on the palm's -y side.", "",
        "`h.pad_frames(q)` returns, for hand joint angles `q` (default: the measured ones), each finger's",
        "tactile pad: its centre and its outward unit normal in the TCP frame, and the joints that `q` was",
        "limited at. It is forward kinematics only and does not move the robot. The pad centres are the",
        "centre taxels of the tactile pads. Where the pads lie relative to the TCP changes with the hand",
        "joint angles.", "",
        "`h.pose_from_axes(pos, approach, closing)` aligns the TCP's declared positive axes to the supplied",
        "directions after orthogonalization. Multiply the positive closing direction by `thumb_axis_sign`",
        "for the thumb side. At zero yaw `h.top_down(pos)` points approach down and positive closing",
        "along root −X. Yaw rotates it about root +Z. `h.finger_yaw(pose7)` reports the closing-axis",
        "azimuth modulo 180°.", "",
        "A waypoint accepts `hand={ee: q}`. Omitting it preserves the hand command.",
        "`h.move_to(pose7, duration, hand=q)` sets the hand target for that TCP waypoint.",
        "`ep.robot(q, hand=q_hand)` queries geometry at the proposed hand posture.", "",
        f"### `{ee.name}`", "",
        f"Palm link `{ee.ee_link}`. TCP origin in palm coordinates (m) is ({offset}).",
        "The TCP is a fixed point and frame in the palm. Its origin is the midpoint of the thumb and index",
        "pad centres when the two pads face each other with a gap of a few millimetres. Its axes, in palm",
        "coordinates, are the columns of",
        "`[" + ", ".join("[" + ", ".join(f"{v:.4f}" for v in row) + "]" for row in R) + "]`:",
        f"+x is the approach axis, +y the pad-opposition (closing) axis, and the thumb side is "
        f"{'+' if hand.thumb_axis_sign == 1 else '-'}y.", "",
        "| q index | Finger | Joint | Hard range (rad) | Command range (rad) |",
        "|---:|---|---|---:|---:|",
    ]
    groups = {joint: finger for finger, joints in hand.fingers.items() for joint in joints}
    for i, j in enumerate(hand.joints):
        lines.append(f"| {i} | {groups[j]} | `{j}` | {hand.lower[i]:.6f} … {hand.upper[i]:.6f} "
                     f"| {hand.soft_lower[i]:.6f} … {hand.soft_upper[i]:.6f} |")
    lines.append("")
    return "\n".join(lines)


def hand_reference(spec) -> str:
    if not spec.end_effectors[0].hand.named_postures:
        return vector_hand_reference(spec)
    lines = [
        "## Sharpa W01 hand control", "",
        "An end effector with a `hand` block accepts joint commands.",
        "Each hand has its own TCP. Bind a hand with `h = ep.ee(ee)`.",
        "`h.hand(preset=name)` or `h.hand(q)` moves it over `duration` seconds and waits for the",
        "execution chunk. The response lists soft-limited joints in `clipped`. To move only",
        "one finger, use `h.hand(fingers={finger: angles})` in the order below. Unlisted fingers",
        "keep their commanded angles. All joint angles are radians.", "",
        "`h.hand_presets()` returns the complete named vectors. `h.hand_state()` returns",
        "measured `q` and commanded `cmd` in hand joint order, also available in",
        "`ep.observe()[\"robot\"][\"hands\"][ee]`. `ep.observe()[\"held\"]` is None or",
        "contains the held object's `object` and `reason`, plus `ees` on a multi-arm robot.", "",
        "For a named hand, `h.pose_from_axes(pos, approach, closing)` aligns its declared positive",
        "axes to the supplied directions after orthogonalization. Multiply the positive closing",
        "direction by `thumb_axis_sign` for the thumb side. At zero yaw `h.top_down(pos)`",
        "points approach down and positive closing along root −X. Yaw rotates it about root +Z.",
        "`h.finger_yaw(pose7)` reports the closing-axis azimuth modulo 180°.", "",
        "At `pinch2` the thumb and index pads oppose one another and the other fingers are open.",
        "At `pinch3` and `tripod` the thumb opposes the midpoint of the index and middle pads.",
        "The ring and little fingers are extended in `pinch3` and flexed in `tripod`.", "",
        "A waypoint accepts `hand={ee: preset_or_vector}`. Omitting it preserves the hand command.",
        "`h.move_to(pose7, duration, hand=target)` sets the hand target for that TCP waypoint.",
        "`ep.move_both(poses, duration, hand=targets)` coordinates both arms. For stationary TCPs",
        "use `ep.hand_both(targets)` or `ep.hand_both(preset=name)`.",
        "`ep.robot(q, hand=targets)` queries geometry at the proposed hand posture.", "",
        "`h.gripper(True)` selects `power` and `h.gripper(False)` selects `open`.",
        "`ep.gripper_both(closed)` applies the same choice to both hands. The RoboDojo release",
        "scoring condition requires the hands to be open.", "",
    ]
    if len(spec.arms) == 1:
        start = next(i for i, line in enumerate(lines) if "`ep.move_both" in line)
        del lines[start:start+2]
        start = next(i for i, line in enumerate(lines) if "`ep.gripper_both" in line)
        lines[start:start+2] = [f"The release condition uses the measured openness of the {spec.arms[0].name} hand."]
        lines[2:2] = [f"One Franka Panda arm has {len(spec.arms[0].joints)} joints and one {spec.arms[0].name} W01 hand with {len(spec.end_effectors[0].hand.joints)} joints.", ""]
    for ee in spec.end_effectors:
        hand = ee.hand
        sign = "+" if hand.thumb_axis_sign == 1 else "-"
        offset = ", ".join(f"{v:g}" for v in ee.T_ee_tcp[3:12:4])
        lines.extend([
            f"### `{ee.name}`", "",
            f"Palm link `{ee.ee_link}`. TCP origin in palm coordinates (m) is ({offset}).",
            f"Approach points along +{ee.approach_axis.upper()} and the thumb side is "
            f"{sign}{ee.closing_axis.upper()} in the TCP frame.",
            "The fixed TCP origin is the midpoint of the thumb and index pad centers (wave_01 taxels",
            "[120,120]) at `pinch2`, computed from this hand's URDF. Its axes match the palm axes.", "",
            f"Presets: {', '.join(f'`{p}`' for p in hand.presets)}. Default: `{hand.default_preset}`.", "",
            "| q index | Finger | Joint | Hard range (rad) | Command range (rad) |",
            "|---:|---|---|---:|---:|",
        ])
        groups = {joint: finger for finger, joints in hand.fingers.items() for joint in joints}
        for i, j in enumerate(hand.joints):
            lines.append(f"| {i} | {groups[j]} | `{j}` | {hand.lower[i]:.6f} … {hand.upper[i]:.6f} "
                         f"| {hand.soft_lower[i]:.6f} … {hand.soft_upper[i]:.6f} |")
        lines.append("")
    return "\n".join(lines)


def tactile_reference(spec) -> str:
    count = {5: "five", 10: "ten"}[len(spec.tactile)]
    lines = [
        "## TacMap fingertip sensing", "",
        "Call `ep.tactile()` for the current frame. Select an EE or one pad with `pad=name`.",
        f"The default selects all {count} pads. An EE selects five pads, and a fully qualified pad name",
        "selects one. The two spatial arrays use 288,000 bytes per pad. Only explicit output",
        "such as `show()` displays an image.", "",
        "| Pad | End effector | Elastomer link |", "|---|---|---|",
    ]
    for pad in spec.tactile:
        lines.append(f"| `{pad.name}` | `{pad.end_effector}` | `{pad.link}` |")
    pad = spec.tactile[0]
    if any(p.channels != pad.channels for p in spec.tactile):
        raise ValueError("a shared TacMap table requires the same channels on every pad")
    lines.extend([
        "", "P counts selected pads in `pads` order. N counts physics samples in a window",
        f"(nominally {pad.samples_per_step} per control step at {pad.sample_hz:g} Hz).", "",
        "| SDK array | Shape | Type | Unit | Frame | Available in |", "|---|---|---|---|---|---|",
    ])
    for name, ch in pad.channels.items():
        temporal = ch.get("temporal", False)
        dims = (("N", "P") if temporal else ("P",)) + tuple(map(str, ch["shape"]))
        lines.append(f"| `{name}` | ({', '.join(dims)}) | {ch['dtype']} | {ch['unit']} | "
                     f"{ch['frame']} | {'current and history' if temporal else 'current'} |")
    lines.extend([
        "", "`tacmap` is the sensor's quantized and spatially blurred code image. Its pixels",
        "cannot be converted individually to physical millimetres. Read `depth` for physical",
        "penetration before quantization and blur. Position components in",
        "`pose` are robot-root xyz followed by the wxyz quaternion, the frame of `ep.objects()`",
        "and `tcp_pose`.", "",
        "Use `ep.tactile(history_s=0.4)` for recent physics samples, or",
        "`ep.tactile(chunk=\"last\")` for the complete last action. An integer chunk ID selects",
        "a specific action. Use one selector per call. Top-level arrays are current and",
        "`history` lists temporal windows with `t_rel_s` relative to the current frame.",
        "Check the `valid` masks before interpreting samples.", "",
        "`pad_to_tcp` (P,4,4) maps each elastomer frame to its hand TCP. The per-pad",
        "observation metadata give seq, format, available, reason and T_tcp_pad.", "",
        "`hand_force[:, h, :]` (N,H,3) sums the selected fingertip forces in newtons after",
        "rotation to the TCP frame of `hand_force_ees[h]`. An incomplete sum has a false",
        "validity mask. Individual forces and contact positions use the local elastomer frame.", "",
        "Facts about the readings:",
        "- A pad senses only the task's own objects. Contact with the table, the other fingers or",
        "  the palm reads zero.",
        "- `force` is the force on the pad, in newtons, in the elastomer frame. The elastomer frame",
        "  is that of the sensor map: the outward surface normal at the centre taxel is about",
        "  (0.03, -0.09, -1.00) on the index, middle, ring and little pads and about",
        "  (0.02, -0.44, -0.90) on the thumb pad.",
        "- `tacmap` and `depth` are one snapshot per control step. `force`, `contact_pos` and",
        "  `in_contact` carry every physics sample of the step. The first frame after reset has no",
        "  samples. `in_contact` can be 1 at a force near zero.",
        "- `tacmap` codes 0–99 step 0.005 mm from 0 mm, codes 100–254 step 0.03 mm from 0.5 mm,",
        "  and code 255 means 5.15 mm or more. The code is blurred, so it is not exact per pixel.", "",
    ])
    return "\n".join(lines)


def generate(destination: Path = ROOT) -> None:
    single = robodojo_franka_sharpa(tactile=True)
    spec = robodojo_dual_x5_sharpa(tactile=True)
    for name, doc in (("hand_sharpa", hand_reference(spec)),
                      ("touch_tacmap", tactile_reference(spec)),
                      ("hand_franka_sharpa", hand_reference(single)),
                      ("touch_tacmap_left", tactile_reference(single))):
        path = destination / name / "reference.md"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(doc, encoding="utf-8")


if __name__ == "__main__":
    generate()
