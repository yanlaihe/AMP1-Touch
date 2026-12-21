# Newton coffee station with five mobile cups

The coffee task requires the separate scene/newton-cup5 checkout at commit `ee5b44582ebb5e2f8457e03aafaf8cb65436c9e2`. Access to that checkout is required only for this task. Follow the [Newton worker setup](newton.md) first, including the Panda/W01 robot files. From the AMP1-Touch root, with the scene checkout in a sibling directory, run

```bash
export AMP_CUP5_ROOT="$(realpath ../newton-cup5)"
export AMP_CONTROL_TASK=w01_coffee5
export PYTHONPATH="$PWD/src:$AMP_CUP5_ROOT/newton_cup5${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source "$AMP_NEWTON_ROOT/venv/bin/activate"
python -m pip install pybind11==3.1.0 cmeel-eigen==3.4.1 trimesh
(cd "$AMP_CUP5_ROOT/newton_cup5" && bash build.sh)
scripts/amp-newton.sh --factory amp.robots.newton.coffee5:make_adapter --list
```

The factory uses the asset paths in AMP_NEWTON_ASSETS and AMP_NEWTON_ROBOT. AMP_CUP5_ROOT points at the checkout containing mjcoffee/scene and newton_cup5. Include $AMP_CUP5_ROOT/newton_cup5 in the simulator's Python path only. The simulator uses Newton 1.9, Warp, scipy, trimesh, PyYAML and the standalone cup dependencies. The native extension requires pybind11, cmeel-eigen and a C++17 compiler.

## Physics and observations

- Geometry and camera extrinsics come from mjcoffee/scene/shell-v2.xml. The front static pedestal gains 15 pitches of 5.7 mm. The rear stack remains fixed. Front cups 56 through 60 have independent poses and 56 deformation coordinates each. Cup 55 provides the fixed boundary. The original fixture actuators and infinite support plane are disabled.
- The W01 and station use Newton with its GPU SolverMuJoCo backend and Newton hydroelastic contacts. The five official SensorTactile sensors sample every 4 ms of simulated time. Each control window contains ten samples. Both head and wrist cameras return RGB and depth.
- Contact forces and moments drive the Newton CPU cup solver. Loads are projected onto shell modes through the four nearest nodes. Sixteen 0.25 ms steps advance the cups per exchange. The deformed shell updates the GPU collision patches. Nested cup interfaces use the shell solver. Separated groups use general collision detection.
- The agent has no scoring state or cup poses. The operator archive contains per-step measurements, video and separate scoring records. Final verification holds the last command for 13 more control windows outside the action budget. The video ends at the last agent observation. Scoring uses a single best attempt. The normalized server result equals points divided by 100.
- This is a partitioned approximation. Finite patch widths, switching between contact representations and the 4 ms coupling interval can affect sliding, narrow gaps and peak forces. The pad force field used by the scorer is the peak resultant on the target per control window. Real cup withdrawal forces and material parameters have not been measured here.
