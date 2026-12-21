# AMP1-Touch

[简体中文](README.zh-CN.md) · [Quick start](#quick-start) · [Controller guide](docs/integration.md) · [Full video](docs/media/coffee-r3-horizontal.mp4) · [Licenses](NOTICE.md)

**Let an AMP1 agent write the feedback loop for a dexterous hand.** AMP1-Touch extends [Apple’s AMP1](https://github.com/apple-aiml-research/ml-amp) with the Sharpa W01, five TacMap fingertips and an optional Pi agent runtime. The agent can inspect vision and touch, write a stateful Python controller, then adjust motion every 40 ms of simulation time without another model call.

[![A W01 hand loses its grip, grasps again and places the cups on a coffee machine’s tray. Three synchronized views.](docs/media/coffee-r3.webp)](docs/media/coffee-r3-horizontal.mp4)

[**Watch R3 in full**](docs/media/coffee-r3-horizontal.mp4) · [Download MP4](https://raw.githubusercontent.com/yanlaihe/AMP1-Touch/main/docs/media/coffee-r3-horizontal.mp4) · Isaac Sim · 20.04 s · 1920 × 480 · 25 fps

The first grasp slips. The hand tries again, turns the cups upright and releases them on the drip tray. Look at the wrist camera around 14 seconds. **Two cups came out together**, so the original single-cup task scored zero. R3 records an early experiment before the current controller interface. The rightmost camera is for replay.

<details>
<summary>What did the fingertips measure during R3?</summary>

![Five fingertip forces and cup tilt during R3](docs/media/r3-forces.png)

Around 8 s the first grip fades. During the later turn, thumb force also falls, but the index and middle fingers stay loaded. The wrist image helps distinguish the two events. Each row has its own scale. The chart averages force magnitudes over 40 ms. Cup tilt is an offline diagnostic unavailable through the tactile interface.

</details>

## How it works

| Component | Role |
| --- | --- |
| [AMP1 + Pi](src/amp/agents/pi.py) | The agent examines observations, proposes a policy in Python and inspects the outcome. |
| [Sharpa W01](src/amp/robots/robodojo/sharpa_w01.py) | The right-hand setup exposes 7 Franka arm joints and 22 finger joints. Only the fingertips sense touch. |
| [TacMap](src/amp/robots/robodojo/coffee_touch.py) | Each pad provides a 240 × 240 code image, indentation depth, contact location and 3D force samples. |
| [Controller SDK](src/amp/harnesses/_sdk_amp1_basic/robolab_harness/control.py) | Preview a policy on recorded inputs, run it within a step budget and compare proposed, sent and measured motion. |

The coffee setup samples force at 250 Hz and runs the controller at 25 Hz. Ten force samples describe an interval. A tactile image describes its endpoint. A brief touch can therefore leave a force trace and a blank image.

## Quick start

Run a **CPU-only closed-loop exercise** on Linux x86-64 with Git and Python 3.11. Allow local sockets and outbound access for installation. No GPU, Isaac Sim, hardware or API key is needed. The default AMP1 planner requires two external research assets licensed [CC BY-NC-SA 4.0](NOTICE.md). The download script verifies each file against [pinned checksums](scripts/assets.json).

```bash
git clone https://github.com/yanlaihe/AMP1-Touch.git
cd AMP1-Touch
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -e . pytest
python scripts/fetch_assets.py
python -m examples.coffee.feedback
```

The [example](examples/coffee/feedback.py) connects the AMP1 server, gateway, relay and controller SDK to five independent virtual springs. It uses Sharpa’s taxel geometry and a hand-written force regulator. Each spring’s force is held constant within a control step. The exercise checks feedback and replay without modeling a coffee station or invoking an agent.

| Virtual stiffness | Final index joint target | Final load per finger | Center depth |
| --- | ---: | ---: | ---: |
| 1 N/mm | 0.1732 rad | 0.593 N | 0.593 mm |
| 2 N/mm | 0.1000 rad | 0.600 N | 0.300 mm |

The controller gets the same 0.6 N target in both runs and never sees the stiffness. It flexes less against the firmer contact. The target is an exercise parameter with no calibration for paper cups or real hardware.

![TacMap output at steps 1, 3 and 12 in the softer spring exercise](docs/media/w01-springs.png)

The program writes both five-finger views to `runs/tacmap-1.png` and `runs/tacmap-2.png`. It verifies that a fresh controller reproduces all 12 proposals from recorded inputs without advancing the episode.

## Tests and Pi runtime

```bash
AMP_SHARPA_EXTERNAL="$PWD/external" python -m pytest -q tests
# Optional Pi runtime and local transport tests, Node.js 24+
npm ci --prefix tools/pi-runtime --ignore-scripts
node --test tools/pi-runtime/*.test.mjs
```

For an existing image-agent evaluation, select `--agent-runtime pi`. See [model configuration](docs/models.md), [the setup template](amp-models.example.yaml) and [the integration guide](docs/integration.md). Model calls require a configured provider. The tests use local fixtures.

## Scope and attribution

This independent research release includes the framework, W01 and TacMap adapters, controller SDK, Pi bridge and offline example. The full Isaac Sim coffee scene and R3 evaluation environment are outside this release. Real-world control and sensor calibration remain unverified.

Original AMP1-Touch contributions use the [MIT license](LICENSE-MIT). Apple AMP1, external geometry and media have separate terms in [NOTICE](NOTICE.md). See [On Agentic Manipulation Policies](https://apple-aiml-research.github.io/ml-amp/), the [upstream citation](docs/AMP1.cff) and [contributing guide](CONTRIBUTING.md).
