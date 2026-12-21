**Fingertip touch.** These raw sensor inputs are additional to those listed in the prompt's Information policy.

| discovery / call | returns |
|---|---|
| `ep.observe()["embodiment"]["tactile"]` | pad declarations: `name`, `end_effector`, `link`, `grid`, `markers`, `max_contacts`, `sample_hz`, `samples_per_step`, `channels` (shape, SI unit and coordinate frame) |
| `ep.observe()["tactile"][pad]` | `seq` (camera frame sequence), `available`, `reason`, `T_tcp_pad` (4×4 TCP-from-pad transform, metres; the pad's own hand's TCP), or null transform if unavailable |
| `ep.tactile(history_s=0., pad=None)` | dict: `frame_seq`, `step`, `sim_time`, `available`, `pads`, arrays below, `valid`, `reason`, `history`; no simulation steps; `pad` selects an exact pad name or an end effector such as `right_hand`; omitted selects all |
| `ep.tactile(history_s=0., pad=None, chunk=None)` / `GET api/agent/tactile?chunk=<id\|last>` | `chunk`: integer id or `"last"` (latest completed chunk); mutually exclusive with HTTP `history_s` (400), or nonzero SDK `history_s`. With touch enabled, `last_chunk` adds inclusive `frame_seq_range: [first, last]` and `sim_time_range_s: [t0, t1]`, from the first action's observed frame through the last; no observed actions: `[null, null]`. Chunk replies add `chunk_id` and both ranges; top-level arrays remain current, `history` is the same list of flat numpy temporal windows with `frame_seq`, all physics samples, `valid` and `reason`; `t_rel_s` is relative to the current frame. Retention is 132 s; ordinary `history_s` remains capped at 10 s. Unknown id/no completed chunk: 404; executing id/final observation pending: 409; any chunk samples evicted: 410, no partial reply. Preserve these raw data unchanged. |
| `t_rel_s` | float32 (N,), each physics sample's time relative to the current frame's `sim_time`, seconds ≤ 0; normally N=10 at 250 Hz |
| `wrench_pad` | float32 (N,P,6), pad u/v/n force (N), then moment (N·m) |
| `wrist_wrench_tcp` | float32 (N,6), the first selected hand's pad-pair sum, x/y/z force (N), then moment (N·m), about that hand's TCP; all pads selects the left hand; `pad="right_hand"` selects the right pair |
| `contact_count` | float32 (N,P), number of contact points, dimensionless |
| `pressure`, `shear_field` | float32 (P,18,12), (P,18,12,2), N/cell; pad normal pressure and u/v shear |
| `indentation`, `marker_disp` | float32 (P,18,12), (P,7,5,2), m; pad normal indentation and u/v marker displacement |
| `contact_points` | float32 (P,32,9): pad u/v/n position (m), u/v/n force (N), separation (m), on-face flag, friction-anchor flag |
| `contact_truncated`, `off_face_force` | float32 (P,), (P,3); excess point count (dimensionless), pad u/v/n force (N) |
| `pad_to_tcp` | float32 (P,4,4), same transforms as `T_tcp_pad`, each relative to its own hand |
| `valid`, `reason` | channel → bool mask: (N,P) for temporal pad channels, (N,) for wrist wrench, (P,) for spatial channels; pad → string or None |
| `sample_steps`, `sample_dt_s`, `physics_step`, `control_step` | diagnostic int64 (N,) episode physics indices, float32 (N,) seconds, final physics index and control index |

| pad name | end effector | robot link |
|---|---|---|
| `left_hand.link7` | `left_hand` | `left_link7` |
| `left_hand.link8` | `left_hand` | `left_link8` |
| `right_hand.link7` | `right_hand` | `right_link7` |
| `right_hand.link8` | `right_hand` | `right_link8` |

P is the number of selected pads (all: 4). Pad origins are active-face centers; u is distal, n points into the grasp gap, v=n×u. Normal force is compression-positive; moments are right-handed. Spatial arrays are the final sample, computed from contact reports with the configured pad model. Missing readings are NaN with `valid=False`; unused contact-point slots are NaN even for a valid channel. An empty delivered contact report gives valid zero force; an absent callback is unavailable. Reasons also report approximations such as `anchor_position_approximated`. Before the first physics sample, arrays have N=0 and masks are false.

Unlike camera reads, `history` retains temporal physics samples for the last requested seconds (at most 10 s / 250 windows); offsets always remain relative to the current frame.

The pads add thickness to the fingers: closed on nothing, a hand's two pads press on each other, so each reports normal force (about 25 N) and contact points, and the pair's forces cancel in `wrist_wrench_tcp`. The gripper `closed_empty` and `held_below` in `emb["end_effectors"]` already account for the pads.

Fingertip tactile data is available; please use touch during manipulation, especially when cameras are occluded.
