# AMP1-Touch

[简体中文](README.zh-CN.md) · [Quick start](#quick-start) · [Controller guide](docs/integration.md) · [Experiment video](#coffee-station-experiment)

**An AMP1 agent can write a Python controller that adjusts a dexterous grasp using fingertip feedback.** The agent chooses what to measure and how to respond. During motion, the controller runs locally every 40 ms of simulation time, without calling the model at each step.

AMP1-Touch is an independent, unofficial extension of [Apple’s AMP1](https://github.com/apple-aiml-research/ml-amp/tree/d887c5f2accb258a633cd6d3db308adc677a7a27) from [*On Agentic Manipulation Policies*](https://apple-aiml-research.github.io/ml-amp/).

![The AMP1 agent writes a stateful Python controller. It sends joint targets to the Sharpa W01 at 25 Hz and receives fingertip force samples at 250 Hz and TacMap images at 25 Hz.](docs/media/architecture.svg)

**One control step.** Each of the five fingertips returns ten 3D force samples and one 240 × 240 TacMap image. The force samples cover the entire interval, while the image describes the final instant. A brief touch can leave a force trace even when the image is blank.

The [native Newton worker](docs/newton.md) runs a Panda and Sharpa W01 with hydroelastic contacts, five SensorTactile maps and two RGB-D cameras. It also accepts custom Newton environment plugins. The [Isaac bridge](docs/newton-w01.md) and CPU spring tutorial are separate execution paths.

## Quick start

Try the feedback loop on a CPU. You need Linux x86-64, Git, Python 3.11, internet access for setup and permission to open local sockets. The example needs no GPU, simulator installation or API key.

The [asset script](scripts/fetch_assets.py) verifies [pinned checksums](scripts/assets.json) for Sharpa reference files and two AMP1 planner assets. The planner assets are subject to [CC BY-NC-SA 4.0](NOTICE.md).

```bash
git clone https://github.com/yanlaihe/AMP1-Touch.git
cd AMP1-Touch
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -e . pytest
python scripts/fetch_assets.py
python -m examples.coffee.feedback
```

### What to look for

The [example controller](examples/coffee/feedback.py) presses five virtual springs with a target of 0.6 N per finger. It sees the measured forces but has no access to the stiffness. When stiffness doubles, the index finger flexes less and reaches nearly the same load.

| Virtual stiffness | Final index joint target | Final load per finger | Center depth |
| --- | ---: | ---: | ---: |
| 1 N/mm | 0.1732 rad | 0.593 N | 0.593 mm |
| 2 N/mm | 0.1000 rad | 0.600 N | 0.300 mm |

Open `runs/tacmap-1.png` and `runs/tacmap-2.png` to compare the contact patches. The example also replays 12 recorded observation windows through a fresh controller and checks that it proposes the same actions without moving the hand.

This CPU exercise uses a hand-written regulator, Sharpa taxel geometry and a simplified spring model. Each force value stays constant within a step. The 0.6 N target is specific to this test.

## What AMP1-Touch adds to AMP1

[Upstream AMP1 at `d887c5f`](https://github.com/apple-aiml-research/ml-amp/tree/d887c5f2accb258a633cd6d3db308adc677a7a27) already lets an agent write Python and inspect camera views. This project extends that workflow from observing a grasp to adjusting it during execution.

| Extension | What it enables |
| --- | --- |
| [Sharpa W01 adapter](src/amp/robots/robodojo/sharpa_w01.py) | Command 7 Franka arm joints and 22 right-hand joints in the coffee configuration. Only the five fingertips report touch. |
| [TacMap and force sensing](src/amp/robots/robodojo/coffee_touch.py) | Read contact locations, force vectors, tactile codes and separate indentation depths in millimeters. |
| [Sensor history](src/amp/harnesses/_sdk_amp1_basic/robolab_harness/w01.py) | Align observations by step, check validity masks and compare recent contact patterns. |
| [Controller SDK](src/amp/harnesses/_sdk_amp1_basic/robolab_harness/control.py) | Preview a controller on recorded inputs, run it for a bounded number of steps and compare commanded and measured motion. |
| [Optional Pi runtime](src/amp/agents/pi.py) | Select Pi for model and tool calls with `--agent-runtime pi`. The default AMP1 clients remain available. |

For a live agent session, follow the [integration guide](docs/integration.md) and [model setup](docs/models.md). The guide explains the required simulator adapter, episode kernel and command confirmations.

<details>
<summary>Run the Python and Pi tests</summary>

After the quick start, run the following from the repository root. Both suites use local fixtures.

```bash
AMP_SHARPA_EXTERNAL="$PWD/external" python -m pytest -q tests
# Optional Pi runtime and local transport tests, Node.js 24+
npm ci --prefix tools/pi-runtime --ignore-scripts
node --test tools/pi-runtime/*.test.mjs
```

</details>

## Coffee station experiment

[![R3 in Isaac Sim, shown from the main, wrist and auxiliary cameras](docs/media/coffee-r3.webp)](docs/media/coffee-r3-horizontal.mp4)

[Watch R3](docs/media/coffee-r3-horizontal.mp4) · [Download the original MP4](https://raw.githubusercontent.com/yanlaihe/AMP1-Touch/main/docs/media/coffee-r3-horizontal.mp4) · 20 seconds · Isaac Sim · Three views

The task was to separate one inverted cup, turn it upright and place it under the spout. After an initial slip, the hand recovered and completed the placement. The wrist view around 14 seconds shows **two nested cups**. Under the original single-cup rule, the run scored zero.

R3 predates the current controller interface. The release includes the recording and framework. Reproducing the full experiment requires a separate Isaac Sim scene and evaluation environment. Hardware performance remains unverified.

## Attribution and licensing

See the [upstream citation](docs/AMP1.cff), [source comparison](docs/upstream-files.tsv) and [contributing guide](CONTRIBUTING.md). Original AMP1-Touch contributions use [MIT](LICENSE-MIT). [Apple’s license](LICENSE) covers upstream code. [NOTICE](NOTICE.md) details separate terms for third-party assets and media.
