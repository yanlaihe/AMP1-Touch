# AMP1-Touch

[English](README.md) · [快速开始](#快速开始) · [控制器接入指南](docs/integration.md) · [实验录像](#咖啡台实验)

**让 AMP1 自主编写 Python 控制器，根据指尖触觉在抓握过程中调整动作。** 模型决定观察哪些信号、如何判断接触状态、怎样调整关节目标。动作执行期间，控制器在本地每 40 毫秒仿真时间运行一次，无需每步调用大模型。

AMP1-Touch 是基于 [Apple AMP1](https://github.com/apple-aiml-research/ml-amp/tree/d887c5f2accb258a633cd6d3db308adc677a7a27) 独立开发的非官方扩展。原框架来自论文 [*On Agentic Manipulation Policies*](https://apple-aiml-research.github.io/ml-amp/)。

![AMP1 模型编写有状态的 Python 控制器。控制器以 25 Hz 向 Sharpa W01 下发关节目标，接收 250 Hz 的指尖力样本和 25 Hz 的 TacMap 图像。](docs/media/architecture.svg)

**一个控制步里发生了什么？** 五个指尖各返回 10 个三维力样本和一张 240 × 240 的 TacMap 图。力样本覆盖整个控制步，触觉图记录步末的接触状态。一次短暂接触可能留下受力记录，步末图像却是空白。

[Newton 原生接入](docs/newton.md)支持自定义仿真环境。参考场景使用 Panda 和 Sharpa W01，提供水弹性接触、五指 SensorTactile 深度图和两路 RGB-D。[Isaac 桥接](docs/newton-w01.md)和下方的 CPU 弹簧示例可单独运行。

## 快速开始

用 CPU 即可体验触觉闭环。需要 Linux x86-64、Git 和 Python 3.11。安装时需要联网，运行时需要允许本地套接字通信。示例无需 GPU、仿真器或模型密钥。

[资产下载脚本](scripts/fetch_assets.py)会按照[固定版本及校验值](scripts/assets.json)核对 Sharpa 参考文件和两份 AMP1 规划器资产。规划器资产适用 [CC BY-NC-SA 4.0](NOTICE.md) 许可。

```bash
git clone https://github.com/yanlaihe/AMP1-Touch.git
cd AMP1-Touch
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -e . pytest
python scripts/fetch_assets.py
python -m examples.coffee.feedback
```

### 如何判断反馈起了作用

[示例控制器](examples/coffee/feedback.py)控制五指分别按压五个虚拟弹簧，每指目标受力为 0.6 N。控制器能读到力，看不到弹簧刚度。当刚度增大一倍时，食指弯曲角度减小，最终受力仍接近同一目标。

| 虚拟刚度 | 食指末关节目标 | 每指最终受力 | 中心压入深度 |
| --- | ---: | ---: | ---: |
| 1 N/mm | 0.1732 rad | 0.593 N | 0.593 mm |
| 2 N/mm | 0.1000 rad | 0.600 N | 0.300 mm |

打开 `runs/tacmap-1.png` 和 `runs/tacmap-2.png` 可以比较两组指尖接触区域。程序还会将 12 步历史观测输入一个全新的控制器，在不移动手指的情况下核对它是否提出相同的动作。

这个 CPU 示例使用手写调节器、Sharpa 指尖测点几何和简化的弹簧模型。每个控制步内的力保持恒定。0.6 N 仅用于这项测试。

## 相比 AMP1 新增了什么

[上游 AMP1 版本 `d887c5f`](https://github.com/apple-aiml-research/ml-amp/tree/d887c5f2accb258a633cd6d3db308adc677a7a27) 已支持模型编写 Python 和查看相机画面。AMP1-Touch 进一步让模型编写的程序在动作执行过程中读取触觉并调整抓握。

| 扩展 | 用途 |
| --- | --- |
| [Sharpa W01 适配](src/amp/robots/robodojo/sharpa_w01.py) | 咖啡台配置可控制 Franka 机械臂的 7 个关节和右手的 22 个关节。只有五个指尖提供触觉。 |
| [TacMap 与力传感](src/amp/robots/robodojo/coffee_touch.py) | 读取接触位置、三维力、触觉编码图，以及单独以毫米表示的压入深度图。 |
| [传感器历史](src/amp/harnesses/_sdk_amp1_basic/robolab_harness/w01.py) | 按控制步对齐数据，判断样本是否有效，比较连续几步的接触变化。 |
| [闭环控制 SDK](src/amp/harnesses/_sdk_amp1_basic/robolab_harness/control.py) | 用历史输入预览控制器，限定执行步数，核对下发指令与实测关节运动。 |
| [可选 Pi 运行时](src/amp/agents/pi.py) | 通过 `--agent-runtime pi` 选择 Pi 处理模型与工具调用，也可沿用 AMP1 默认客户端。 |

接入模型实验时，请参阅[控制器接入指南](docs/integration.md)、[模型配置](docs/models.md)和 [Pi 运行说明](docs/pi-runtime-zh.md)。接入指南介绍了仿真适配、实验内核和指令确认机制。

<details>
<summary>运行 Python 与 Pi 测试</summary>

完成快速开始后，在仓库根目录执行以下命令。两组测试均使用本地测试环境。

```bash
AMP_SHARPA_EXTERNAL="$PWD/external" python -m pytest -q tests
# 可选的 Pi 运行时和本地通信测试，需要 Node.js 24 或更高版本
npm ci --prefix tools/pi-runtime --ignore-scripts
node --test tools/pi-runtime/*.test.mjs
```

</details>

## 咖啡台实验

[![R3 操作动态预览，从左到右为主视角、腕部视角和辅助视角](docs/media/coffee-r3.webp)](docs/media/coffee-r3-horizontal.mp4)

[观看 R3 完整录像](docs/media/coffee-r3-horizontal.mp4) · [下载原始 MP4](https://raw.githubusercontent.com/yanlaihe/AMP1-Touch/main/docs/media/coffee-r3-horizontal.mp4) · 20 秒 · Isaac Sim · 三视角

任务要求从倒放的纸杯中单独取出一只，翻正后放在咖啡机出水口下方。第一次抓握滑脱后，灵巧手重新抓取并完成放置。注意第 14 秒左右的腕部画面，手里有**两只套叠杯**。按当时的单杯任务规则，本轮得分为零。

R3 早于当前闭环接口。仓库提供录像和框架代码，完整复现实验还需另行准备 Isaac Sim 场景和评测环境。真机表现尚未验证。

## 来源与许可

参阅[上游论文引用](docs/AMP1.cff)、[源文件对照表](docs/upstream-files.tsv)及[贡献指南](CONTRIBUTING.md)。原创扩展代码采用 [MIT 许可](LICENSE-MIT)，上游代码保留 [Apple 原许可](LICENSE)。第三方资产和媒体的适用条款见[许可说明](NOTICE.md)。
