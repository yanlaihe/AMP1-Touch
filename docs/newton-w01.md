# Isaac Sim bridge for Newton tactile maps

For a standalone Newton environment with physics, cameras and Agent control, use the [native Newton worker](newton.md).

The single right Panda/W01 simulation path runs [Newton SensorTactile](https://newton-physics.github.io/newton/stable/api/_generated/newton.sensors.SensorTactile.html) on live poses. Isaac Sim remains responsible for robot dynamics, physical collisions, friction, and the 250 Hz force and contact samples. This is a one-way measurement bridge. Newton does not feed forces back into PhysX. The CPU spring tutorial and historical left/dual X5 adapters have separate backends.

## Installation

Use a separate environment on Linux x86-64 with an NVIDIA GPU. The example below uses the CUDA 12 build of Warp for driver 570. Use a matching Warp wheel for your driver. Keep Isaac's Python environment unchanged.

```bash
export AMP_SHARPA_EXTERNAL="$PWD/external"
root="$AMP_SHARPA_EXTERNAL/newton-w01"
python3.11 -m venv "$root/venv"
"$root/venv/bin/python" -m pip install 'https://github.com/NVIDIA/warp/releases/download/v1.20.1/warp_lang-1.20.1%2Bcu12-py3-none-manylinux_2_28_x86_64.whl' 'newton[importers]==1.9.0' pillow scipy
python3 scripts/fetch_newton_assets.py "$root"
"$root/venv/bin/python" scripts/validate_newton_w01.py --root "$root"
```

The download checks 23 file hashes for [the pinned asset folder](https://github.com/newton-physics/newton-assets/tree/aec0b5b63528862ffb39235b5c6784d0d2f66ef4/flexiv_rizon4s_sharpa_wave). Keep its LICENSE, NOTICE, README and object license. The runtime needs only the five pad files. The regression also loads the official reference arm and peg recording. This does not change the experiment arm. When using a separate installation, set AMP_NEWTON_ROOT in the simulator process. The default is `$AMP_SHARPA_EXTERNAL/newton-w01`.

## Measurement contract

- Use the right W01 rig with AMP_TACTILE=1 and AMP_ROBODOJO_EMBODIMENT=franka_sharpa_right. Five pads are ordered thumb, index, middle, ring, pinky. Only the current five tip maps and the existing sensor contract cross the Agent boundary.
- [Worker](../src/amp/robots/robodojo/newton_worker.py) uses the installed [official sensor](https://github.com/newton-physics/newton/blob/v1.9.0/newton/_src/sensors/sensor_tactile.py), the supplied thumb/4f signed distance fields (SDFs), meshes, masks, layout points in metres and outward normals. The two layouts have 45,670 and 46,119 valid taxels. There is no interpolation across the unused border.
- At each 25 Hz boundary, the [adapter](../src/amp/robots/robodojo/coffee_touch.py) uses the last PhysX contact set without task labels or force thresholds. It sends the current shape geometry and xyzw poses over a local pipe. For moving objects the rigid transform is updated every boundary. Cup wall scale is applied before building the SDF. The worker caches up to eight geometry-specific scenes. Each shape is read separately and the largest resolved deformation per taxel is retained. This differs from solving one coupled physical system.
- Settings follow the [Newton example](https://github.com/newton-physics/newton/blob/v1.9.0/newton/examples/sensors/example_sensor_tactile.py). Pad and object kh are 1e9 Pa/m, gap 1 mm, reference search 2 mm. Object SDF resolution is 64 with a ±5 mm narrow band. These are example parameters without real-world calibration. Very small features, thin walls, non-watertight meshes, and differences between authored USD surfaces and PhysX cooked colliders can cause discrepancies. A load need not produce a resolved depth pixel. Reset has no force history and an empty contact set.
- `depth` is normal deformation in mm, float32 240×240. `tacmap` is a backward-compatible uint8 display encoding. Obscured or unresolved readings follow Newton's example and are zeroed. The recorder archives `newton_status` flags alongside the observations for inspection. Missing CUDA, missing assets and invalid references fail explicitly. No alternative sensor is selected on error.
- The regression drives the actual worker from the official 209 frames. It compares raw maps with the upstream example, checks peak and centroid tolerances against recorded data, and checks that a translated-away peg gives zero readings. See `runs/newton-check/check.json` and `depth.npz`.
