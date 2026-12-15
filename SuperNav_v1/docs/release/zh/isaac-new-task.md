# 发布 Isaac Sim 新任务

本文说明如何在 SuperNav v1 中使用一个新的 Isaac Sim/USD 场景发布导航任务。

## 1. 准备场景

准备一个 USD 场景，例如：

```text
/home/ubuntu/scene/three/three.usd
```

场景至少需要满足：

- USD 文件可以被 Isaac Sim 打开；
- 有用于碰撞检测的 mesh；
- 有可查询或烘焙的 NavMesh；
- 起点附近存在可行走区域；
- Gaussian 外观和碰撞 mesh 的坐标对齐。

建议先用 Isaac Sim 官方界面打开场景，确认外观、碰撞和 NavMesh 都正常。

## 2. 复制实验配置

不要直接覆盖已有实验。复制一个基础配置：

```bash
cd /home/ubuntu/SuperNav/SuperNav_v1
cp configs/experiments/isaac-three-step5-chat.json \
   configs/experiments/isaac-my-task.json
```

然后编辑新文件：

```text
configs/experiments/isaac-my-task.json
```

## 3. 修改场景路径

将 `scene` 改成新 USD 文件：

```json
{
  "extends": "isaac-three-step5-chat.json",
  "scene": "/home/ubuntu/scene/my_scene/my_scene.usd",
  "output_dir": "data/runs/isaac-my-task"
}
```

如果新场景不是 `three`，建议显式填写自己的起点，不要依赖默认起点。

## 4. 修改起点和朝向

在配置中添加：

```json
"spawn": {
  "position": [-49.0, -1.3, -20.0],
  "yaw": 0
}
```

`position` 使用 SuperNav 坐标约定：

```text
SuperNav [x, y, z]  ->  Isaac [x, -z, y]
Isaac [x, y, z]     ->  SuperNav [x, z, -y]
```

通过 SuperNav 任务配置运行时，`spawn.yaw` 是水平朝向，单位为弧度（90° = 1.57079632679）；任务初始化会将它转换为 `[x, y, z, w]` 四元数。不要将底层 Isaac runtime 的度数接口直接套用到任务 JSON。也可使用 `spawn.start_rotation` 明确填写四元数，它优先于 `yaw`。起点应位于 NavMesh 上或距离 NavMesh 很近，否则初始化可能失败。

底层自定义调用 payload 支持 `isaac_position`；统一任务清单中的 `spawn.position` / `spawn.start_position` 应使用上述 SuperNav 坐标，初始化转换不会直接透传 `spawn.isaac_position`。

## 5. 编写任务内容

任务通过命令行的 `--instruction` 传入，不需要为每个任务编写 Python 文件。

建议任务描述包含四部分：

1. 要寻找或完成的目标；
2. 用什么视觉证据确认；
3. 需要如何移动和重新观察；
4. 什么条件下结束。

例如：

```text
在当前场景中寻找麦当劳（McDonald's / McDonalds）。
根据实际图像中的店名、金色拱门或明确店铺标识确认目标。
先探索可行走区域，看到疑似店铺后靠近到可读距离，并获取新图像复核。
不要仅凭红黄色招牌判断。
确认找到后描述视觉证据并结束；如果遍历可达区域后仍无法确认，也要如实报告并结束。
```

任务不需要描述每一步具体坐标。坐标点选择、深度反投影、NavMesh 吸附和路径跟随由导航工具完成。

## 6. 先做配置检查

正式运行前先执行 `--dry-run`：

```bash
PYTHONPATH=src \
/home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav run-one \
  --config configs/experiments/isaac-my-task.json \
  --arm default \
  --slug config-check \
  --instruction '观察当前场景，选择前方可行走区域移动一次，然后结束。' \
  --dry-run
```

检查场景路径、起点、模型配置、输出目录和 instruction 是否正确。

## 7. 启动 SuperNav Web Viewer

终端一执行：

```bash
cd /home/ubuntu/SuperNav/SuperNav_v1

export SUPERNAV_LIVE_DIR=/home/ubuntu/SuperNav/SuperNav_v1/data/nav_artifacts/live
export SUPERNAV_LIVE_FPS=5

PYTHONPATH=src \
/home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav web \
  --live-dir "$SUPERNAV_LIVE_DIR" \
  --runs-root /home/ubuntu/SuperNav/SuperNav_v1/data/runs
```

浏览器打开：

```text
http://127.0.0.1:8765
```

## 8. 启动 Isaac 官方窗口并运行任务

终端二执行：

```bash
cd /home/ubuntu/SuperNav/SuperNav_v1

export SUPERNAV_LIVE_DIR=/home/ubuntu/SuperNav/SuperNav_v1/data/nav_artifacts/live
export SUPERNAV_ISAAC_HEADLESS=0

PYTHONPATH=src \
/home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav run-one \
  --config configs/experiments/isaac-my-task.json \
  --arm default \
  --slug my-task-01 \
  --instruction '在当前场景中寻找目标，并根据明确视觉证据确认；疑似目标需要靠近后重新观察。'
```

也可以把固定任务封装成脚本，例如 `scripts/find_mcdonalds.sh`，这样以后只需要执行脚本即可。

两个终端必须使用同一个 `SUPERNAV_LIVE_DIR`，否则 Web Viewer 看不到实时运行数据。

## 9. 运行时应观察什么

Isaac Sim 官方窗口用于观察：

- Gaussian 场景外观；
- 当前虚拟 agent 的相机位置；
- agent 移动后视角是否同步变化。

SuperNav Web Viewer 用于观察：

- front/right/back/left 四方向图像；
- Agent 选取的图像点；
- NavMesh 导航轨迹；
- Agent 的工具调用和文字输出；
- 当前任务是否结束。

## 10. 检查运行结果

运行结果位于配置的 `output_dir` 下，例如：

```text
data/runs/isaac-my-task/my-task-01/
```

重点查看：

```text
run.json       # 场景、起点、任务、模型和运行状态
raw.jsonl      # Agent 原始消息、工具调用和结果
metrics.json   # 会话结束状态和运行指标（若已生成）
stderr.log     # Agent 或 bridge 错误
```

需要区分两件事：

- `session_closed` 或流程成功：表示 Agent 正常完成了导航会话；
- 任务目标成功：表示 Agent 有明确视觉证据确认了目标。

后者不能只看路径长度或移动次数判断。对于“找麦当劳”这类任务，应检查 Agent 是否描述了店名、金色拱门或其他明确招牌证据。

## 11. 常见问题

### 起点无法初始化

检查起点是否在 NavMesh 附近，以及坐标是否误用了 Isaac 原生坐标。可以先把起点放在已知可行走区域，再逐步调整。

### 官方窗口有天空，但四向图像没有

官方 viewport 和 Replicator render product 可能使用不同的环境背景。天空如果是 viewport 环境、DomeLight 或特殊背景层，需要在 Isaac runtime 中将对应环境同步到 Replicator 相机。

### 任务移动了但没有完成

增加目标识别证据、靠近目标后重新观察，并明确规定“无法确认时如实结束”。不要只写“找麦当劳”，否则 Agent 可能在疑似招牌附近反复探索。

### 运行中断后重新运行

使用新的 `--slug`，例如：

```bash
--slug my-task-02
```

不要复用一个已经产生结果的 run 目录，除非明确使用项目支持的 overwrite 机制。

