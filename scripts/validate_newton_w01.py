"""GPU regression through the actual AMP1 worker against the Newton W01 recording."""
import argparse
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import newton
import newton.examples.sensors.example_sensor_tactile as example
import numpy as np

repo = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(repo/"src/amp/robots/robodojo"))
from newton_touch import NewtonTouch, encode

parser = argparse.ArgumentParser()
parser.add_argument("--root", type=Path, default=repo/"external/newton-w01")
parser.add_argument("--output", type=Path, default=repo/"runs/newton-check")
args = parser.parse_args()
assets = (args.root / "flexiv_rizon4s_sharpa_wave").resolve()
args.output.mkdir(parents=True, exist_ok=True)
viewer = SimpleNamespace(set_model=lambda *a: None, set_camera=lambda **k: None)
ref = example.Example(viewer, SimpleNamespace(asset_dir=assets))
peg = example.load_object(assets/"objects/peg.usd")
sensor = NewtonTouch(args.root)
try:
    peaks, centers, frames = [], [], []
    for i in range(ref.frame_count):
        ref.frame = i
        ref.read_tactile()
        poses = ref.state.body_q.numpy()[[ref.peg_body, *ref.pad_body]]
        depth, status = sensor.read(poses[1:], [(poses[0], peg.vertices, peg.indices, range(5))])
        np.testing.assert_array_equal(depth, ref.depth_mm)
        assert np.isfinite(depth).all() and not depth[~sensor.mask].any()
        peaks.append(depth.max(axis=(1,2)))
        centers.append(example.map_centroids(depth))
        frames.append(depth)
    ref.test_final()
    peak = np.array(peaks)
    pressed = ref.recorded_peak_mm > example.CONTACT_MM
    assert pressed.any(axis=0).all()
    error = abs(peak - ref.recorded_peak_mm).max()
    shift = abs(np.asarray(centers) - ref.recorded_centroid_px)[pressed].max()
    assert error < example.PEAK_TOLERANCE_MM and shift < example.CENTROID_TOLERANCE_PX
    # Independence and release under identical input poses.
    released = poses[0].copy()
    released[2] += 1
    clear, _ = sensor.read(poses[1:], [(released, peg.vertices, peg.indices, range(5))])
    assert not clear.any()
    top = np.array(frames)[peak.argmax(axis=0),np.arange(5)]
    code = np.stack([encode(d,m) for d,m in zip(top,sensor.mask,strict=True)])
    assert code.max(axis=(1,2)).all() and not code[~sensor.mask].any()
    np.savez_compressed(args.output/"depth.npz", depth_mm=frames, mask=sensor.mask)
    result = dict(frames=len(peak), digits=example.DIGITS, max_mm=peak.max(0).tolist(),
                  peak_error_mm=float(error), centroid_error_px=float(shift), released=True)
    print(json.dumps(result))
    (args.output/"check.json").write_text(json.dumps(result,indent=2)+"\n")
finally:
    sensor.close()
