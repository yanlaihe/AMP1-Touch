"""GelSight Mini native optical outputs; never reinterpret depth as force."""
import numpy as np
from amp.contracts.tactile import parse_frame

PADS = ('left_tactile', 'right_tactile')

def array(value):
    return value.detach().cpu().numpy() if hasattr(value, 'detach') else np.asarray(value)


def channel_layout(height=240, width=320, markers=63):
    fields = {'rgb': ((height, width, 3), 'uint8', '0..255', 'image_uv'),
              'rgb_marker': ((height, width, 3), 'uint8', '0..255', 'image_uv'),
              'depth': ((height, width), 'float32', 'mm', 'sensor_camera_distance'),
              'press_depth': ((height, width), 'float32', 'mm', 'gel_positive_indentation'),
              'marker': ((2, markers, 2), 'float32', 'pixel', 'image_uv_reference_current'),
              'marker_disp': ((markers, 2), 'float32', 'pixel', 'image_uv_current_minus_reference'),
              'pose': ((7,), 'float32', 'm,m,m,1,1,1,1', 'world_xyz_wxyz_attachment')}
    return {k: dict(shape=s, dtype=d, unit=u, frame=f) for k, (s, d, u, f) in fields.items()}


def frames(observation, specs, *, physics_step, dt=1/120):
    result = {}
    for spec in specs:
        raw = observation.get(spec.name, {})
        arrays = {k: array(v) for k, v in raw.items() if k in spec.channels}
        if 'marker' in arrays:
            arrays['marker_disp'] = arrays['marker'][1] - arrays['marker'][0]
        for key in arrays:
            arrays[key] = arrays[key].astype(spec.channels[key]['dtype'], copy=False)
        valid = {k: np.asarray(True) for k in arrays}
        arrays.update(t_rel_s=np.array([0.], np.float32), sample_steps=np.array([physics_step], np.int64),
                      sample_dt_s=np.array([dt], np.float32))
        result[spec.name] = parse_frame(spec.name, {'available': bool(raw),
            'reason': None if raw else 'no_tactile_data', 'format': 'image'}, arrays, valid, spec)
    return result
