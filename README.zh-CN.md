# AMP1-Touch

[English](README.md) · [快速开始](#快速开始) · [控制器接入](docs/integration.md) · [完整视频](docs/media/coffee-r3-horizontal.mp4) · [许可说明](NOTICE.md)

**AMP1-Touch 是基于 [Apple AMP1](https://github.com/apple-aiml-research/ml-amp) 独立开发的非官方扩展。** 原框架来自论文 [*On Agentic Manipulation Policies*](https://apple-aiml-research.github.io/ml-amp/)。

模型可以结合相机画面和 Sharpa W01 灵巧手的五指 TacMap 触觉，自主编写有状态的 Python 闭环控制器。动作执行期间，控制器每 40 毫秒仿真时间可调整一次关节目标，无需每步调用大模型。

[![R3 主视角、腕部视角与辅助回放视角](docs/media/coffee-r3.webp)](docs/media/coffee-r3-horizontal.mp4)

[**观看完整 R3 操作录像**](docs/media/coffee-r3-horizontal.mp4) · [下载 MP4](https://raw.githubusercontent.com/yanlaihe/AMP1-Touch/main/docs/media/coffee-r3-horizontal.mp4) · Isaac Sim · 20.04 秒 · 1920 × 480 · 25 帧/秒

第一次抓握滑脱后，灵巧手重新抓住纸杯，翻正并放到接水盘上。注意第 14 秒左右的腕部画面，手里有**两只套叠杯**。按当时的单杯规则，本轮得分为零。R3 是当前闭环接口开发前的早期实验，最右侧视角仅供回看。

<details>
<summary>这轮实验中，五个指尖测到了什么？</summary>

![五指受力和杯子倾角](docs/media/r3-forces.png)

约第 8 秒，第一次抓握的受力迅速消失。后来翻杯时，拇指受力也在减小，但食指和中指仍在承载。结合腕部画面可以区分这两种情况。每行独立缩放，力曲线取每 40 毫秒内合力模长的平均值。杯子倾角仅用于离线复盘，触觉接口不提供该信息。

</details>

## 相比 AMP1 新增了什么

以下对比以开发时采用的 [Apple AMP1 版本 `d887c5f`](https://github.com/apple-aiml-research/ml-amp/tree/d887c5f2accb258a633cd6d3db308adc677a7a27) 为准。保留和修改的上游文件见[逐文件对照表](docs/upstream-files.tsv)。

| 能力 | 上游 AMP1 | AMP1-Touch |
| --- | --- | --- |
| 自主编程与视觉 | 模型编写 Python、查看相机画面并检查动作结果。 | 保留原有流程，加入指尖触觉观测。 |
| [Sharpa W01](src/amp/robots/robodojo/sharpa_w01.py) | 未集成 W01 | 咖啡台右手配置可控制 Franka 机械臂的 7 个关节和灵巧手的 22 个关节。 |
| [TacMap](src/amp/robots/robodojo/coffee_touch.py) | 未提供 TacMap 接口 | 五个指尖分别提供 240 × 240 触觉编码图、压入深度图、接触位置与三维力。 |
| [触觉历史](src/amp/harnesses/_sdk_amp1_basic/robolab_harness/w01.py) | 未提供指尖触觉历史接口 | 读取当前及历史样本，核对时间戳和数据有效性。 |
| [闭环控制](src/amp/harnesses/_sdk_amp1_basic/robolab_harness/control.py) | 未提供 W01 逐步反馈回调 | 可在历史输入上预览模型编写的控制器，再以 25 Hz 在仿真中执行，核对动作提议、下发指令与关节测量值。 |
| [Pi 运行时](src/amp/agents/pi.py) | 使用内置模型客户端 | 保留默认客户端，图像智能体可选用 Pi。 |

咖啡台按 250 Hz 采集力，按 25 Hz 执行控制。每个完整控制步包含 10 个力样本，触觉图只记录步末几何状态。短暂接触可能留下受力记录，步末图像却是空白。

## 快速开始

Linux x86-64 环境需安装 Git 和 Python 3.11，允许本地套接字通信，安装时需要联网。离线示例只用 CPU，无需显卡、Isaac Sim、真机或 API 密钥。AMP1 默认规划器依赖两份采用 [CC BY-NC-SA 4.0](NOTICE.md) 的外部研究资产。下载脚本会按[固定版本和校验值](scripts/assets.json)逐个验证文件。

```bash
git clone https://github.com/yanlaihe/AMP1-Touch.git
cd AMP1-Touch
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -e . pytest
python scripts/fetch_assets.py
python -m examples.coffee.feedback
```

[示例程序](examples/coffee/feedback.py)将 AMP1 的机器人服务、网关、转发层和控制 SDK 接到五个独立虚拟弹簧上。它使用 Sharpa 指尖测点几何和手写的力调节器。每步内弹簧力保持恒定。示例验证反馈链路和历史预览，不运行大模型或完整咖啡台。

| 虚拟刚度 | 食指末关节目标 | 每指最终受力 | 中心压入深度 |
| --- | ---: | ---: | ---: |
| 1 N/mm | 0.1732 rad | 0.593 N | 0.593 mm |
| 2 N/mm | 0.1000 rad | 0.600 N | 0.300 mm |

两次运行都设定 0.6 N 的示例目标，控制器看不到弹簧刚度。接触变硬后，控制器减小弯曲角度，最终受力仍然接近目标值。这个数值只用于接口测试，没有经过纸杯或真机标定。

![较软弹簧下第 1、3 和 12 步的五指触觉图](docs/media/w01-springs.png)

两组五指图分别保存到 `runs/tacmap-1.png` 和 `runs/tacmap-2.png`。程序还会使用新的控制器，在不推进实验的情况下核对全部 12 步的动作提议。

## 测试与 Pi 运行时

```bash
AMP_SHARPA_EXTERNAL="$PWD/external" python -m pytest -q tests
# 可选的 Pi 运行时和本地通信测试，需要 Node.js 24 或更高版本
npm ci --prefix tools/pi-runtime --ignore-scripts
node --test tools/pi-runtime/*.test.mjs
```

在已有的图像智能体实验中通过 `--agent-runtime pi` 选择 Pi。详见 [Pi 配置](docs/pi-runtime-zh.md)、[模型配置模板](amp-models.example.yaml)和[控制器接入指南](docs/integration.md)。正式调用需要自行配置模型服务，本地测试无需模型密钥。

## 发布范围与许可

当前发布包含框架、W01 与 TacMap 适配、闭环控制 SDK、Pi 运行时和离线示例。完整 Isaac Sim 咖啡台场景与 R3 评测环境暂未发布。真机控制和传感器标定仍待验证。

原创扩展代码采用 [MIT 许可](LICENSE-MIT)。Apple AMP1、外部几何模型及媒体文件的许可范围见[第三方说明](NOTICE.md)。另见[上游论文](https://apple-aiml-research.github.io/ml-amp/)、[原始引用](docs/AMP1.cff)和[贡献指南](CONTRIBUTING.md)。
