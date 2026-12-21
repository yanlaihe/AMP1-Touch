# Distribution and attribution

AMP1-Touch is an independent research project. No endorsement by Apple, Sharpa or NVIDIA is implied.

| Material | Terms and provenance |
| --- | --- |
| Original AMP1 code, documentation and upstream examples | [Apple ml-amp at d887c5f](https://github.com/apple-aiml-research/ml-amp/tree/d887c5f2accb258a633cd6d3db308adc677a7a27). The original [Apple license](LICENSE), [acknowledgements](ACKNOWLEDGEMENTS) and [citation](docs/AMP1.cff) are retained. |
| Original contributions by AMP1-Touch contributors | [MIT](LICENSE-MIT) applies to the authors’ own additions, including the example controller, integration code and documentation. Upstream portions of modified files retain their original terms. See [source inventory](docs/upstream-files.tsv) for the comparison against that snapshot. |
| Sharpa Wave 01 | Copyright 2025 Sharpa Group. Joint order, limits and central taxel geometry were adapted into the simulator declarations in [sharpa_w01.py](src/amp/robots/robodojo/sharpa_w01.py). Reference files are fetched separately from [robot descriptions](https://github.com/sharpa-robotics/sharpa-urdf-usd-xml/tree/87de65dc893569ea638a69853ef6340008898eb1) and [tactile assets](https://github.com/sharpa-robotics/sharpa-tactile-sensor-assets/tree/e628d93b03ac15aa8b7b89769e05ac3528b86451). [License](docs/licenses/LICENSE.txt) · [Notices](docs/licenses/NOTICE.txt) · [Apache 2.0 and sensor attribution](docs/licenses/Sharpa-sensors.txt). |
| TacMap | See [Sharpa TacMap](https://github.com/sharpa-robotics/sharpa-tacmap). The coffee adapter computes simulated indentation and blurred codes. The standalone example uses this adapter and Sharpa taxel positions. |
| Pi | [Node dependencies](tools/pi-runtime/package.json) are installed separately. Their own licenses apply. |
| AMP1 planner geometry | The two separately downloaded files are NVIDIA RoboLab derivatives from Apple AMP1 under [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). See the [original notice](src/amp/geometry/assets/NOTICE). The default server initializes this planner even in the offline exercise. These files are excluded from this Git repository. |
| Demo media | R3 video, preview, force plot and virtual contact visualization in docs/media are provided by the project for demonstration. The MIT grant excludes media. Underlying third-party rights remain with their owners. |

The source tree omits the original project website and its robot.js mesh, private experiment histories, simulator scenes and machine-specific launchers. External benchmarks and simulator packages each have separate terms. Do not package downloaded geometry into a redistribution without reviewing those terms.
