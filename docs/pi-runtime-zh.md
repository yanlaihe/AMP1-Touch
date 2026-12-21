# Pi 运行时

Pi 负责模型和工具交互。控制器回调在 AMP1 实验内核执行。单独启用 Pi 不会自动打开五指触觉或创建咖啡台场景。

准备 Node.js 24，进入项目根目录，激活 README 中的 Python 环境。

```bash
npm ci --prefix tools/pi-runtime --ignore-scripts
node --test tools/pi-runtime/*.test.mjs
amp eval robodojo --help
```

测试使用本地模拟服务，不会请求付费模型。实际图像智能体使用 `--agent-runtime pi`，模型接入参考[配置说明](models.md)。复制 [amp-models.example.yaml](../amp-models.example.yaml) 为本地的 `amp-models.yaml`，将 `AMP_MODELS_FILE` 指向该文件。凭据仅通过环境变量提供，切勿提交。

可在已配置好的 RoboDojo 环境中按[上游指南](https://github.com/apple-aiml-research/ml-amp/blob/d887c5f2accb258a633cd6d3db308adc677a7a27/docs/robodojo.md)选择任务，再为评测命令添加 Pi 选项。自定义 W01 任务还需要相应的机器人、场景及传感器适配。详见[接入说明](integration.md)。
