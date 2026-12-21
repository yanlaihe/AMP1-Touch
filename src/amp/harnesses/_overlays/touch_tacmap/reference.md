## TacMap fingertip sensing

Call `ep.tactile()` for the current frame. Select an EE or one pad with `pad=name`.
The default selects all ten pads. An EE selects five pads, and a fully qualified pad name
selects one. The two spatial arrays use 288,000 bytes per pad. Only explicit output
such as `show()` displays an image.

| Pad | End effector | Elastomer link |
|---|---|---|
| `left_hand.thumb` | `left_hand` | `left_thumb_elastomer` |
| `left_hand.index` | `left_hand` | `left_index_elastomer` |
| `left_hand.middle` | `left_hand` | `left_middle_elastomer` |
| `left_hand.ring` | `left_hand` | `left_ring_elastomer` |
| `left_hand.pinky` | `left_hand` | `left_pinky_elastomer` |
| `right_hand.thumb` | `right_hand` | `right_thumb_elastomer` |
| `right_hand.index` | `right_hand` | `right_index_elastomer` |
| `right_hand.middle` | `right_hand` | `right_middle_elastomer` |
| `right_hand.ring` | `right_hand` | `right_ring_elastomer` |
| `right_hand.pinky` | `right_hand` | `right_pinky_elastomer` |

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
