# From an observation to a confirmed command

The agent inspects a scene, chooses a policy and writes a Python object with an `update(o)` method. The episode kernel calls that method locally. The controller can retain state, consult the previous windows in `o.history`, propose absolute arm and hand targets, or return `Stop(reason)`. The next callback receives a fresh observation after the server confirms the command.

| Boundary | Code | Behavior |
| --- | --- | --- |
| Agent | [Pi bridge](../src/amp/agents/pi.py) · [runtime](../tools/pi-runtime) | Select `--agent-runtime pi` for a configured AMP1 image agent. The [model file](../amp-models.example.yaml) names credential environment variables. |
| Session | [Agent bootstrap](../src/amp/agents/run.py) · [task binding](../src/amp/contracts/feedback.py) | The integrated controller requires a sandboxed official session with a compatible task, harness, action receipts and feedback server. |
| Sensors | [Contact adapter](../src/amp/robots/robodojo/coffee_touch.py) · [frame packing](../src/amp/robots/robodojo/tacmap.py) | Only the five fingertips report touch. Contacts can come from any surface. Sensor data carries no cup count, object identity or task score. |
| Controller | [SDK](../src/amp/harnesses/_sdk_amp1_basic/robolab_harness/control.py) · [observation utilities](../src/amp/harnesses/_sdk_amp1_basic/robolab_harness/w01.py) | Inspect recorded rows, try a policy on historical inputs, execute within a step bound and check sent versus measured joints. |
| Verification | [Tests](../tests/test_feedback.py) | Exercise stale or missing receipts, callback failures, rejected commands, history and isolated preview. |

## Inside an enabled notebook

```python
rows = ep.sensor_page(count=3, fields=("joints", "tactile_force", "tacmap"))
last = rows[-1]
print(last.step, last.fingers, last.count, last.mean, last.peak)
show(w01.maps(rows))
```

The current coffee binding stores up to 250 control steps, with at most 16 rows per page. The image order is `map_fingers`. Use the named masks and counts. A reset window is empty. At 250 Hz ten force samples precede each 25 Hz endpoint. A brief contact can disappear before a map is captured. TacMap values are blurred codes. Depth is in millimeters. Force vectors in pad and TCP frames are in newtons. Compare vectors in a common frame.

For a policy with no preset trajectory, try `ep.preview_controller(policy, rows)` on a fresh controller first. Preview holds later observations fixed. It can check proposals but cannot predict what moving differently would do. Live execution uses `ep.run_controller(policy, fields=..., max_steps=N)`. Read the result reason and confirmed steps. If a command outcome is unknown, inspect the session before attempting any further motion. Never blindly repeat it.

## Connecting a simulation

The CPU example exercises the robot server, link, gateway, relay and SDK on loopback. Its joint tree is a topology fixture. Its cameras are placeholders. Do not connect that fixture to hardware. The example controller is hand-written, isolated from agent prompts, and uses force for regulation. Spatial maps are recorded and checked independently.

A full agent session additionally needs a compatible backend. The existing binding is for `coffee_station` and the single Panda with a right W01. The public source includes the adapter, [configuration](../tools/coffee/cv11/calibration.json) and [agent reference](../src/amp/agents/coffee_control.py). The original Isaac Sim scene, evaluation runner and exact R3 environment are outside this release.

1. Supply a compatible RoboDojo checkout through `AMP_ROBODOJO_ROOT`, its simulator Python through `AMP_ROBODOJO_PYTHON`, and the XPolicyLab interpreter through `AMP_ROBODOJO_XPL_PYTHON`. See [upstream setup](https://github.com/apple-aiml-research/ml-amp/blob/d887c5f2accb258a633cd6d3db308adc677a7a27/docs/robodojo.md). The stock checkout alone lacks the coffee task.
2. Provide the matching robot descriptions, sensor assets and any TacMap backend dependencies. The CPU download contains only reference URDFs and sensor data. For compatible robot.usdc and robot.urdf files, [build_w01_geometry.py](../scripts/build_w01_geometry.py) takes the robot directory, wave_01 sensor directory and output NPZ path, in that order. It requires USD Python bindings. Set `AMP_W01_GEOMETRY` to the result for the sandboxed hand geometry utilities.
3. Configure Pi and the tactile harness named in the binding. The trusted launcher must coordinate the server and agent feature flags `AMP_C1`, `AMP_C2`, `AMP_CV1`, `AMP_CV11` and the matching task. These flags do not establish a session. Verify camera frames, sample order, step receipts and stop behavior before granting execution.
4. To port to a new task, supply its own binding, recorder and observation source. Verify that the controller receives only supported sensing. Scoring and privileged scene state belong outside the controller.

Use a disposable, isolated Linux environment for agent-generated code. No physical hand, latency or force calibration has been validated here.
