**Optical fingertip touch.** `ep.observe()["embodiment"]["tactile"]` declares each pad's channels, exact shape, dtype, unit and coordinate frame. `ep.observe()["tactile"]` gives availability and frame sequence. `ep.tactile(pad=None)` reads arrays without advancing simulation; `frame_seq` matches the current camera observation. `pad` selects `left_tactile` or `right_tactile`; omit it for both pads. The first array axis P follows `pads`.

| channel | array and meaning |
|---|---|
| rgb, rgb_marker | uint8 (P,240,320,3), RGB intensities 0–255; optical image and image with markers |
| depth | float32 (P,240,320), sensor-camera distance in millimetres |
| press_depth | float32 (P,240,320), positive gel indentation in millimetres, zero without press |
| marker | float32 (P,2,63,2), reference/current marker image coordinates (u,v) in pixels |
| marker_disp | float32 (P,63,2), current minus reference image coordinates in pixels |
| pose | float32 (P,7), attachment frame world position in metres then quaternion w,x,y,z |

Image coordinates have u right and v down. Marker slots follow the native sensor output; sampling and repeated padding may change their identity between frames. `valid[channel]` has shape (P,); invalid uint8 readings use zero and must be interpreted using the mask. `reason` is a pad mapping. `T_tcp_pad` is null unless a transform is available. No force, pressure or contact labels are inferred from these arrays. `sample_steps`, `sample_dt_s`, `physics_step`, `control_step` and `sim_time` identify the sensor time. Images retain only the latest aligned frame; `history_s>0` and `chunk` are unsupported for image tactile. Full physical-step arrays are recorded separately for offline evaluation.

Fingertip tactile data is available; please use touch during manipulation, especially when cameras are occluded.
