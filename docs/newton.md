# Connect AMP1 to a Newton environment

The native worker owns the Newton model, collision pipeline, solver, cameras and sensors. The AMP robot server and agent use the existing Link protocol. They can run in separate interpreters. The reference worker imports shared robot description and packet helpers from the existing AMP package. It does not start Isaac Sim, import a benchmark environment or accept streamed body poses.

## Install

Use Linux, a compatible NVIDIA GPU and a separate Python 3.11 virtual environment. The following setup matches the CUDA 12 Warp build used for the GPU test. Set `AMP_NEWTON_ROOT` to use a different installation directory.

```bash
export AMP_NEWTON_ROOT="$PWD/external/newton-w01"
python3.11 -m venv "$AMP_NEWTON_ROOT/venv"
"$AMP_NEWTON_ROOT/venv/bin/python" -m pip install \
  'https://github.com/NVIDIA/warp/releases/download/v1.20.1/warp_lang-1.20.1%2Bcu12-py3-none-manylinux_2_28_x86_64.whl' \
  'newton[importers]==1.9.0' 'mujoco-core~=4.1.0' 'mujoco-warp~=4.1.0' \
  scipy pillow opencv-python-headless pyyaml
python3 scripts/fetch_newton_assets.py "$AMP_NEWTON_ROOT"
```

The reference arm uses a separately supplied Panda + right W01 URDF. Point `AMP_NEWTON_ROBOT` at the directory containing `robot.urdf` and `meshes/`. It defaults to `$AMP_NEWTON_ROOT/Robots/franka_sharpa_right`. Keep the sibling `x5_sharpa_right/meshes/` directory referenced by the URDF. The official [Newton asset set](https://github.com/newton-physics/newton-assets/tree/aec0b5b63528862ffb39235b5c6784d0d2f66ef4/flexiv_rizon4s_sharpa_wave) supplies the elastomer meshes, SDFs, rigid distal cores and taxel layouts. It contains a different arm. Neither the Panda assembly nor a benchmark dataset is distributed by this installer.

## Verify locally

Install ffmpeg with libx264 and ffprobe on the worker. Prepare the robot-only SDK bundle again after changing the URDF or pad assets. The agent launcher uses `AMP_NEWTON_GEOMETRY` or the default path below. The bundle carries the official pad coordinates and normals, estimated taxel areas and per-link convex approximations for SDK distance queries. It contains no task objects.

```bash
scripts/amp-newton.sh --prepare "$AMP_NEWTON_ROOT/sdk/w01.npz"
scripts/amp-newton.sh --list
scripts/amp-newton.sh --validate /tmp/amp-newton-check
```

The verification starts a temporary AMP robot server, Gateway, recovery relay, Newton worker and an SDK controller on loopback. It makes no model requests. On a cold Warp cache, compilation can take several minutes. Five 7 mm radius free spheres start with nominal 3 mm gaps. Gravity is zero in this fixture. The controller independently reverses each approaching finger after its measured pad force exceeds 3 mN. It receives no sphere positions. The operator test checks the two RGB-D views, all five maps, force clocks, measured motion, separation, displacement and saved episode result. Each panel of `depth.png` shows that finger's peak frame, with a common 0–0.2 mm scale. `signals.npz` preserves all control frames and the force samples. Simulated clock rates do not imply real-time throughput.

## Serve an existing AMP slot

```bash
scripts/amp-newton.sh --server http://127.0.0.1:8000 --serve /tmp/newton-results
```

Use the actual robot server URL. The worker publishes its task catalog, waits for jobs and writes standard AMP result rows. Select a server that accepts the declared embodiment and enables tactile input. For this reference use the right W01 touch harness, with task notes disabled for the probe. For the existing C feedback SDK set `AMP_C1=1 AMP_C2=1 AMP_CV1=1 AMP_CV11=1 AMP_CONTROL_TASK=w01_reach` on the worker, server and agent launcher before startup. Use the official Gateway cell lifecycle and the action recovery relay. The validator is a runnable example. For a simple direct SDK test without C feedback use `--task w01_reach` instead of `--serve`.

## Add another environment

Pass `--factory my_package.scene:make_adapter` with a trusted module on the worker's Python path. An existing Newton environment can expose its own robot by returning `NewtonAdapter(spec, robot_description, tasks)`. Each `Task` defines an instruction, horizon, substep duration, substep count and a builder taking the episode index. The returned scene implements these methods.

- `validate(target)` checks limits before integration.
- `advance(target, i, substeps, dt)` executes one Newton substep. A partial failure invalidates the scene.
- `observe()` returns an AMP `Frame` without advancing time. Use optical Z in metres, OpenCV camera axes, root-relative poses and wxyz quaternions on the wire.
- `success()` returns a boolean and a normalized score without advancing time. `close()` releases resources.

For the existing W01, subclass `W01Scene`, implement `populate(builder, body_q, episode)` and `success()`, then return `w01_adapter([("task_name", instruction, horizon, MyScene)])`. Append objects after the robot. Use hydroelastic collision shapes with SDFs for tactile surfaces. Startup rejects pad collision pairs that the sensor cannot read. Exclusions in the collision pipeline are respected. Override `camera_type` for another calibrated rig. The base class uses Earth gravity. See `ProbeScene` for a complete example. For C feedback, set `backend="newton"`, use an empty external recorder and register the task contract in `amp.contracts.feedback.TASKS` and match the robot, clocks, horizon and camera names on both sides. The agent receives neither scene state nor diagnostic metrics.

## Physics and scope

The [Newton Panda hydro example](https://github.com/newton-physics/newton/blob/main/newton/examples/robot/example_robot_panda_hydro.py) illustrates the separation between collision generation and integration. Newton generates hydroelastic contacts. Newton's SolverMuJoCo integrates them via MuJoCo Warp with `use_mujoco_contacts=False`. The force channel comes from solved CONTACT_F rows. [SensorTactile](https://newton-physics.github.io/newton/stable/api/_generated/newton.sensors.SensorTactile.html) reads the same model and collision pipeline at the resulting control boundary. Force samples describe the ten preceding 4 ms integrations. Depth is the final 240×240 deformation in mm. The uint8 tacmap channel is a compatibility encoding. No depth is inferred from net force.

The example keeps the 7+22 joint order and legacy robot identifier for SDK compatibility. Its gains, friction, stiffness and cameras are engineering settings. Robot self-collision is disabled in this fixture. The local URDF required Newton inertia corrections for panda_link0, panda_link3 and five fingertip frame links. Verify these and calibrate the physical setup before real-world comparisons. This check establishes connectivity and simulated response only.

### Small-force verification

MuJoCo Warp 4.1 clamps the imported solver tolerance to a minimum of 1e-6 for float32. This worker explicitly sets its device tolerance to 1e-10 after construction, with a 50-iteration cap. The extra iterations may affect throughput. Check the actual option again after updating Newton or MuJoCo Warp.

For each sphere the validator transforms the SDK's pad forces into world coordinates at every physics sample. It compares the time integral of the opposite force to the sphere's final linear momentum. The relative vector error must stay below 2% per finger. This check relies on zero initial velocity, zero gravity and a single isolated pad per sphere. It does not measure agreement with real silicone, force calibration or grasp success.

## Reading contacts and recordings

- Each 4 ms sample reports geometric contact at nonpositive surface separation. A solver candidate inside the detection gap alone leaves `in_contact` and `contact_pos_valid` false. `loaded` independently indicates net pad force above 0.01 N.
- When requesting depth or tacmap, inspect `taxel_status` alongside the validity flags. 255 is outside the pad, 0 is clear and 1 is a hit. Warning bits include 4 (unresolved), 64 (geometric miss) and 128 (depth limit). Any warning on the pad invalidates that finger's map for the frame. Force validity is independent.
- The validator also checks a 1 mm gap, rejects a box without hydroelastic support, pushes a free hydroelastic box with one finger and compares SDK observations with recordings.
- Keep the results directory outside the agent sandbox. Each episode under `RESULTS/recordings/<task>/<episode>-<uuid>/` includes a manifest, initial and per-step NPZ files, a dispatch and receipt log, and on normal completion an operation video and end record. An unmatched dispatch leaves the action outcome unknown. Do not replay it automatically.

## Tabletop cube grasp

Run from the repository root with the same assets, SDK and video dependencies as the probe. Use a fresh output directory.

```bash
scripts/amp-newton.sh --grasp-cube /tmp/newton-cube-check
```

This runs a local reference controller through the SDK, Gateway, robot server and native Newton worker without calling a language model. The fixed 42 cm square tabletop and free 50 mm cube have hydroelastic SDFs. The cube has a mass of 50 g. Gravity is 9.81 m/s². Robot links receive ideal gravity compensation. The cube receives no compensation, attachment or pose updates. Material parameters are engineering assumptions. The reference robot still has self-collisions disabled.

The hand starts open above the cube. The example in `scripts/grasp_newton_cube.py` estimates its center from the main RGB-D cloud, checks lateral alignment against the SDK hand geometry and sets descent depth. It uses a precomputed vertical arm path and a three-finger reference posture. It filters measured fingertip forces, adjusts finger targets every 40 ms and waits for load before lifting. The controller is deliberately limited to an aligned, fixed scene. The script never supplies these references to a separate agent.

At the end the lowest corner must have been at least 50 mm above the table with at least two distinct pads carrying more than 0.01 N each against the cube for the last 250 consecutive physics intervals. Dropping the cube resets the hold duration. The diagnostic also checks all three intended pads during the final second, settling before grasp and nonconstant feedback corrections. `physics.csv` is evaluator-only. `feedback.csv` contains controller inputs and offsets. The operation video includes the initial frame.

To serve the task to an independent AMP agent, set `AMP_CONTROL_TASK=w01_cube` instead of `w01_reach` on all three processes, with the other feedback flags above. Use the cube factory, which declares a task-specific arm home and 200-step horizon.

```bash
scripts/amp-newton.sh --factory amp.robots.newton.cube:make_adapter --list
scripts/amp-newton.sh --factory amp.robots.newton.cube:make_adapter --server http://127.0.0.1:8000 --serve /tmp/newton-cube-results
```

## Optional coffee task

See the [five-cup station setup](newton-coffee5.md) for the separate solver and scene dependencies.
