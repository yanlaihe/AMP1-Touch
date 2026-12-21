## Sharpa W01 hand control

One Franka Panda arm has 7 joints and one right W01 hand with 22 joints.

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
toward the palm side (+x) and positive MCP_AA angles move the fingertip toward -y (away from the
thumb). The thumb is on the palm's +y side.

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

### `right_hand`

Palm link `right_hand_C_MC`. TCP origin in palm coordinates (m) is (0.0943031, 0.0235186, 0.112336).
The TCP is a fixed point and frame in the palm. Its origin is the midpoint of the thumb and index
pad centres when the two pads face each other with a gap of a few millimetres. Its axes, in palm
coordinates, are the columns of
`[[0.9930, 0.1179, 0.0000], [-0.0161, 0.1355, 0.9907], [0.1168, -0.9837, 0.1364]]`:
+x is the approach axis, +y the pad-opposition (closing) axis, and the thumb side is +y.

| q index | Finger | Joint | Hard range (rad) | Command range (rad) |
|---:|---|---|---:|---:|
| 0 | thumb | `right_thumb_CMC_FE` | -0.174500 … 1.919900 | -0.087266 … 1.832596 |
| 1 | thumb | `right_thumb_CMC_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 2 | thumb | `right_thumb_MCP_FE` | -0.523600 … 1.396300 | -0.436332 … 1.308997 |
| 3 | thumb | `right_thumb_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 4 | thumb | `right_thumb_IP` | 0.000000 … 1.745329 | 0.000000 … 1.658063 |
| 5 | index | `right_index_MCP_FE` | -0.174533 … 1.570800 | -0.174533 … 1.466077 |
| 6 | index | `right_index_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 7 | index | `right_index_PIP` | 0.000000 … 1.745300 | 0.000000 … 1.658063 |
| 8 | index | `right_index_DIP` | 0.000000 … 1.396300 | 0.000000 … 1.308997 |
| 9 | middle | `right_middle_MCP_FE` | -0.174533 … 1.570800 | -0.174533 … 1.466077 |
| 10 | middle | `right_middle_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 11 | middle | `right_middle_PIP` | 0.000000 … 1.745300 | 0.000000 … 1.658063 |
| 12 | middle | `right_middle_DIP` | 0.000000 … 1.396300 | 0.000000 … 1.308997 |
| 13 | ring | `right_ring_MCP_FE` | -0.174533 … 1.570800 | -0.174533 … 1.466077 |
| 14 | ring | `right_ring_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 15 | ring | `right_ring_PIP` | 0.000000 … 1.745300 | 0.000000 … 1.658063 |
| 16 | ring | `right_ring_DIP` | 0.000000 … 1.396300 | 0.000000 … 1.308997 |
| 17 | pinky | `right_pinky_CMC` | 0.000000 … 0.261800 | 0.000000 … 0.261799 |
| 18 | pinky | `right_pinky_MCP_FE` | -0.174533 … 1.570800 | -0.174533 … 1.466077 |
| 19 | pinky | `right_pinky_MCP_AA` | -0.349100 … 0.349100 | -0.314159 … 0.314159 |
| 20 | pinky | `right_pinky_PIP` | 0.000000 … 1.745300 | 0.000000 … 1.658063 |
| 21 | pinky | `right_pinky_DIP` | 0.000000 … 1.396300 | 0.000000 … 1.308997 |

The initial hand posture is slightly
flexed. Read the measured angles from hand_state().

### Cameras and root frame

`cam_right_wrist` is mounted on `panda_link8`, upstream of the hand adapter, and moves
with the wrist. It looks obliquely into the thumb–index web from the thumb side;
its view includes the fingers and nearby objects and can be occluded by them.
`cam_head` is fixed at the front right of the coffee machine at world (0.443, −0.201, 1.27) m,
looking toward (0.070526145, 0.063543432, 1.097) m. Its view contains the
coffee machine, the cup stacks and the arm. Both images are 640 × 480 RGB-D.
The robot-root convention is unchanged: root +X = world +Y, root +Y = world −X,
and root +Z = world +Z, with root origin at world (0, −0.45, 0.765) m.
The Panda base is at root (−0.19215, −0.087, −0.16195) m, with zero yaw in that frame.
