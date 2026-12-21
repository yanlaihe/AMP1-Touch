## Perception

**No depth.** Every camera's depth is dropped, whatever the text below says: `depth()`, `pick()`
and `object_at_pixel()` fail, `cloud()` and `object_points()` return no points, and no objects are
perceived from depth.

**No camera calibration.** Observations name each camera and give its image size (`width`,
`height`), but no intrinsics or extrinsics (`K`, `K_depth`, `T_world_cam`), whatever the rest
of this reference says, the paragraphs above included. `camera(cam)` and its `.ray(u, v)`,
`annotate()` and renders of a real camera's view fail: a pixel cannot be turned into a ray or a
3D point, so nothing can be triangulated across cameras either. What remains is the images
(where you see them), the robot's state, its model and kinematics (`fk()`, `ik()`) and
collision checks.

**The instruction carries a task recipe.** `observe()["instruction"]` may end with a
`TASK RECIPE:` block: RoboDojo's own public text for this task, its capability dimension,
description and process-score ladder (the rows are partial credit, not success). The live
instruction above it stays authoritative for anything instance-specific.

**The task recipe may carry strategy notes.** For some tasks the `TASK RECIPE:` block ends with a
`## Notes` section: hand-written notes on how that task goes, from the entry this harness matches,
not from RoboDojo's wiki. Treat them as advice; the instruction and what you see still decide.

## Sharpa W01 hand control

One Franka Panda arm has 7 joints and one left W01 hand with 22 joints.

The hand is commanded by joint angles in radians, in the order of the table below. There are no
named postures, and `gripper()` does not apply to it; `home()` moves the arm only and leaves the
hand command as it is.

Bind a hand with `h = ep.ee(ee)`. `h.hand(q, duration=...)` moves all the joints to `q` over
`duration` seconds and waits for the execution chunk; joints beyond their soft limits are limited
and listed in `clipped`. `h.hand(fingers={finger: angles}, duration=...)` changes only the named
fingers, with angles in the order below; the other fingers keep their commanded angles.

`h.hand_state()` returns measured `q` and commanded `cmd` in hand joint order, also available in
`ep.observe()["robot"]["hands"][ee]`. `ep.observe()["held"]` is None or contains an `object`
and a `reason`.

With every joint at 0 the index, middle, ring and little fingers are straight and point along the
palm's +z axis. For those four fingers, positive MCP_FE, PIP and DIP angles curl the finger
toward the palm side (+x) and positive MCP_AA angles move the fingertip toward +y (away from the
thumb). The thumb is on the palm's -y side.

`h.pad_frames(q)` returns, for hand joint angles `q` (default: the measured ones), each finger's
tactile pad: its centre and its outward unit normal in the TCP frame, and the joints that `q` was
limited at. It is forward kinematics only and does not move the robot. The pad centres are the
centre taxels of the tactile pads. Where the pads lie relative to the TCP changes with the hand
joint angles.

`h.pose_from_axes(pos, approach, closing)` aligns the TCP's declared positive axes to the supplied
directions after orthogonalization. Multiply the positive closing direction by `thumb_axis_sign`
for the thumb side. At zero yaw `h.top_down(pos)` points approach down and positive closing
along root −X. Yaw rotates it about root +Z. `h.finger_yaw(pose7)` reports the closing-axis
azimuth modulo 180°.

A waypoint accepts `hand={ee: q}`. Omitting it preserves the hand command.
`h.move_to(pose7, duration, hand=q)` sets the hand target for that TCP waypoint.
`ep.robot(q, hand=q_hand)` queries geometry at the proposed hand posture.

### `left_hand`

Palm link `left_hand_C_MC`. TCP origin in palm coordinates (m) is (0.0942678, -0.0235696, 0.112346).
The TCP is a fixed point and frame in the palm. Its origin is the midpoint of the thumb and index
pad centres when the two pads face each other with a gap of a few millimetres. Its axes, in palm
coordinates, are the columns of
`[[0.9921, -0.1252, 0.0000], [0.0114, 0.0906, -0.9958], [0.1247, 0.9880, 0.0914]]`:
+x is the approach axis, +y the pad-opposition (closing) axis, and the thumb side is -y.

| q index | Finger | Joint | Hard range (rad) | Command range (rad) |
|---:|---|---|---:|---:|
| 0 | thumb | `left_thumb_CMC_FE` | -0.174500 … 1.919900 | -0.087266 … 1.832596 |
| 1 | thumb | `left_thumb_CMC_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 2 | thumb | `left_thumb_MCP_FE` | -0.523600 … 1.396300 | -0.436332 … 1.308997 |
| 3 | thumb | `left_thumb_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 4 | thumb | `left_thumb_IP` | 0.000000 … 1.745329 | 0.000000 … 1.658063 |
| 5 | index | `left_index_MCP_FE` | -0.174533 … 1.570800 | -0.174533 … 1.466077 |
| 6 | index | `left_index_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 7 | index | `left_index_PIP` | 0.000000 … 1.745300 | 0.000000 … 1.658063 |
| 8 | index | `left_index_DIP` | 0.000000 … 1.396300 | 0.000000 … 1.308997 |
| 9 | middle | `left_middle_MCP_FE` | -0.174533 … 1.570800 | -0.174533 … 1.466077 |
| 10 | middle | `left_middle_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 11 | middle | `left_middle_PIP` | 0.000000 … 1.745300 | 0.000000 … 1.658063 |
| 12 | middle | `left_middle_DIP` | 0.000000 … 1.396300 | 0.000000 … 1.308997 |
| 13 | ring | `left_ring_MCP_FE` | -0.174533 … 1.570800 | -0.174533 … 1.466077 |
| 14 | ring | `left_ring_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 15 | ring | `left_ring_PIP` | 0.000000 … 1.745300 | 0.000000 … 1.658063 |
| 16 | ring | `left_ring_DIP` | 0.000000 … 1.396300 | 0.000000 … 1.308997 |
| 17 | pinky | `left_pinky_CMC` | 0.000000 … 0.261800 | 0.000000 … 0.261799 |
| 18 | pinky | `left_pinky_MCP_FE` | -0.174533 … 1.570800 | -0.174533 … 1.466077 |
| 19 | pinky | `left_pinky_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 20 | pinky | `left_pinky_PIP` | 0.000000 … 1.745300 | 0.000000 … 1.658063 |
| 21 | pinky | `left_pinky_DIP` | 0.000000 … 1.396300 | 0.000000 … 1.308997 |

## TacMap fingertip sensing

Call `ep.tactile()` for the current frame. Select an EE or one pad with `pad=name`.
The default selects all five pads. An EE selects five pads, and a fully qualified pad name
selects one. The two spatial arrays use 288,000 bytes per pad. Only explicit output
such as `show()` displays an image.

| Pad | End effector | Elastomer link |
|---|---|---|
| `left_hand.thumb` | `left_hand` | `left_thumb_elastomer` |
| `left_hand.index` | `left_hand` | `left_index_elastomer` |
| `left_hand.middle` | `left_hand` | `left_middle_elastomer` |
| `left_hand.ring` | `left_hand` | `left_ring_elastomer` |
| `left_hand.pinky` | `left_hand` | `left_pinky_elastomer` |

P counts selected pads in `pads` order. N counts physics samples in a window
(nominally 10 per control step at 250 Hz).

| SDK array | Shape | Type | Unit | Frame | Available in |
|---|---|---|---|---|---|
| `tacmap` | (P, 240, 240) | uint8 | code | elastomer_normal | current |
| `depth` | (P, 240, 240) | float32 | mm | elastomer_normal | current |
| `force` | (N, P, 3) | float32 | N | elastomer | current and history |
| `contact_pos` | (N, P, 3) | float32 | m | elastomer | current and history |
| `in_contact` | (N, P) | float32 | 0/1 | elastomer | current and history |
| `pose` | (P, 7) | float32 | m,m,m,1,1,1,1 | world_xyz_wxyz | current |

`tacmap` is the sensor's quantized and spatially blurred code image. Its pixels
cannot be converted individually to physical millimetres. Read `depth` for physical
penetration before quantization and blur. Position components in
`pose` are robot-root xyz followed by the wxyz quaternion, the frame of `ep.objects()`
and `tcp_pose`.

Use `ep.tactile(history_s=0.4)` for recent physics samples, or
`ep.tactile(chunk="last")` for the complete last action. An integer chunk ID selects
a specific action. Use one selector per call. Top-level arrays are current and
`history` lists temporal windows with `t_rel_s` relative to the current frame.
Check the `valid` masks before interpreting samples.

`pad_to_tcp` (P,4,4) maps each elastomer frame to its hand TCP. The per-pad
observation metadata give seq, format, available, reason and T_tcp_pad.

`hand_force[:, h, :]` (N,H,3) sums the selected fingertip forces in newtons after
rotation to the TCP frame of `hand_force_ees[h]`. An incomplete sum has a false
validity mask. Individual forces and contact positions use the local elastomer frame.

Facts about the readings:
- A pad senses only the task's own objects. Contact with the table, the other fingers or
  the palm reads zero.
- `force` is the force on the pad, in newtons, in the elastomer frame. The elastomer frame
  is that of the sensor map: the outward surface normal at the centre taxel is about
  (0.03, -0.09, -1.00) on the index, middle, ring and little pads and about
  (0.02, -0.44, -0.90) on the thumb pad.
- `tacmap` and `depth` are one snapshot per control step. `force`, `contact_pos` and
  `in_contact` carry every physics sample of the step. The first frame after reset has no
  samples. `in_contact` can be 1 at a force near zero.
- `tacmap` codes 0–99 step 0.005 mm from 0 mm, codes 100–254 step 0.03 mm from 0.5 mm,
  and code 255 means 5.15 mm or more. The code is blurred, so it is not exact per pixel.
