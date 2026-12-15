# Isaac Sim 适配层

SuperNav v1 的上层导航工具通过 `habitat_contract.navigation` 定义的协议工作。Isaac 适配层保留这些工具和 MCP 名称，将场景操作交给 Isaac Sim 运行时驱动。

## 内置真实驱动：three 默认场景

已提供 `supernav.backends.isaac.scene_runtime`，使用本机 Isaac Sim 6、原生
NavMesh 查询和 Gaussian RGB 渲染。深度与遮挡通过同一场景的三角形碰撞网格
进行 CUDA 射线查询，深度为相机前向距离（不是沿射线的距离）。

这是 **NavMesh 约束的运动学导航主体**，用于验证 SuperNav 的几何执行器；
不包含 Go2 关节动力学或运动策略。只加载静态 `three.usd`，不启动人群组合。
源场景和资产不会保存修改；NavMesh Include 扩展与相机均只写入会话层。
启动时视口使用空白加载相机；NavMesh 烘焙结束后隐藏碰撞 mesh，再切换至前向
导航相机。因此正常画面只显示 Gaussian 外观，碰撞几何仍用于 NavMesh 和深度查询。

在 `SuperNav_v1` 中运行不调用模型的真实场景测试：

```bash
PYTHONPATH=src /home/ubuntu/miniconda3/envs/isaacsim6/bin/python scripts/smoke_isaac_three.py
```

输出为 `data/runs/isaac-three-smoke/report.json` 和会话子目录中的四向图像。
测试经过实际 RGB、深度、NavMesh 和共享视觉点执行器，不使用假 runtime。

模型实验配置为 `configs/experiments/isaac-three.json`，已指定本机解释器、驱动、
默认场景与起点。示例（实际运行会调用已配置的模型）：

```bash
PYTHONPATH=src /home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav run-one \
  --config configs/experiments/isaac-three.json \
  --arm default --slug three-explore \
  --instruction '观察四周，选择前方可行走地面移动一次，再结束任务。'
```

可以先追加 `--dry-run` 检查实验输入。首次 Kit 启动、加载场景、烘焙和着色器编译
较慢，该配置把初始化 HTTP 超时设为 600 秒、Codex MCP 工具超时设为 660 秒。

**坐标约定：** Isaac `(x,y,z)` → SuperNav `(x,z,-y)`，输入四元数为 SuperNav
坐标下的 xyzw；`yaw` 为度，0 朝 Isaac +Y，正值向右。默认地面起点
SuperNav `[-49,-1.3,-20]` 对应 Isaac `[-49,20,-1.3]`，初始化时投影到 NavMesh。
自定义驱动直接调用时也支持 `spawn.isaac_position`，不必手动转换位置。

内置驱动支持默认实验所需的初始化、四向观察、转向、视觉点导航、路径查询、
位姿重设和会话指标。尚未提供语义真值场景图、顶视栅格导出、视频导出和
完整 benchmark 独立评分；不支持的动作会明确报错。动态障碍不在静态
NavMesh 约束范围内。

## 运行时驱动接口

### HCNSEC 中转站与 step-5-preview

本机 SuperNav v1 的四个基础实验配方现在统一继承
`configs/agents/default.json`：默认 OpenCode + HCNSEC Chat Completions +
`step-5-preview`。`isaac-three.json` 和麦当劳等继承配置也会使用该默认值。
显式指定其他 agent/provider 的配置仍按其自身设置执行。

本机 Key 保存于源码目录之外的 `~/.config/supernav/hcnsec.key`，文件权限 600、
目录权限 700。启动 agent 和 Skill 检查时自动读取，只注入子进程；Key 不写入
运行配置，不需要每次在终端输入。已有 `SUPERNAV_RELAY_API_KEY` 环境变量时，
环境变量优先。更换 Key 时替换该私有文件并保持权限 600。

因此正常运行只需要：

```bash
PYTHONPATH=src /home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav run-one \
  --config configs/experiments/isaac-three.json --arm default --slug my-task \
  --instruction '观察四周，选择前方可行走地面移动一次，检查新图像后结束任务。'
```

已使用实际账号验证：`step-5-preview` 的 `/v1/responses` 返回 404，
`/v1/chat/completions` 返回 200。该路由应使用 **OpenCode Chat 配置**：

```bash
read -rsp "中转站 API Key: " SUPERNAV_RELAY_API_KEY
echo
export SUPERNAV_RELAY_API_KEY
PYTHONPATH=src /home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav run-one \
  --config configs/experiments/isaac-three-step5-chat.json \
  --arm default --slug step5-chat-check-01 \
  --instruction '观察四周，选择前方可行走地面移动一次，检查新图像后结束任务。'
```

本机已安装 OpenCode 1.19.6 到 `.cache/opencode/`，配置使用
`@ai-sdk/openai-compatible`，明确走 Chat Completions。换机器后需重新安装，或
在本机配置中覆盖 `agents.opencode.command`。模型、场景、导航工具和两项原生
导航 Skills 保持不变，Key 仍只通过环境变量读取。

以下 Codex 配置仅适用于确认能成功处理 Responses 的中转路由，不适用于上述
已返回 404 的 `step-5-preview` 路由：

实验配置 `configs/experiments/isaac-three-step5.json` 使用
`https://api.hcnsec.cn/v1`、Responses 接口和 `step-5-preview`。
Key 仅从环境变量读取，不要写进 JSON 或提交到源码：

```bash
read -rsp "中转站 API Key: " SUPERNAV_RELAY_API_KEY
echo
export SUPERNAV_RELAY_API_KEY
PYTHONPATH=src /home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav run-one \
  --config configs/experiments/isaac-three-step5.json \
  --arm default --slug step5-check-01 \
  --instruction '观察四周，选择前方可行走地面移动一次，检查新图像后结束任务。'
```

`provider_mode=experiment` 使用该中转站与 Key，避免复用用户 ChatGPT 认证。
`model_catalog_file` 提供第三方模型的显式 Codex 客户端描述，解决模型 ID 不在
OpenAI 目录中的问题；客户端上下文预算保守限制为 128k，并关闭 Responses Lite、
GPT 专用推理摘要与 verbosity。此文件是本地能力配置，不证明中转路由实际能力；
Responses 流式、图片和工具调用仍需用实际 Key 验证。普通 `--model` 换名时，
还需对应调整目录中的模型 ID，不能把未知模型自动当成 step-5-preview。

Isaac Sim 进程需要提供一个 Python 模块，并设置：

```bash
export SUPERNAV_ISAAC_PYTHON=/home/ubuntu/miniconda3/envs/isaacsim6/bin/python
export SUPERNAV_ISAAC_RUNTIME_MODULE=my_scene.supernav_runtime
```

模块默认导出 `create_runtime(config)`。返回对象必须实现：

```python
class Runtime:
    def open_scene(self, payload) -> dict: ...
    def handle(self, action, payload, session) -> dict: ...
    def close_scene(self, session) -> None: ...

def create_runtime(config):
    return Runtime()
```

`open_scene` 负责加载 USD/Gaussian 场景、创建相机和导航主体，并返回初始位姿以及可选的 `panorama_images`。`handle` 负责把 SuperNav 动作映射到现有相机、NavMesh、射线和控制器接口。动作返回值应至少在导航或观察后包含 `agent_state`、`step_count` 和图像列表。

驱动返回的图像项应包含 `path`、`width`、`height`、`hfov`、二维 NumPy
`depth`、`camera_position`、`camera_forward`、`camera_right`、`camera_up`。
共享视觉点执行器根据 `hfov` 与图像尺寸计算居中、方形像素的内参，当前不会
读取自定义 `fx/fy/cx/cy`。完整深度和相机基向量保存在 bridge 内的图像注册表，
不发送给模型；公开图像项保留方向、路径、图像引用和尺寸。

## 启动

先用 dry-run 检查任务和模型配置：

```bash
cd /home/ubuntu/SuperNav/SuperNav_v1
PYTHONPATH=src python -m supernav run-one \
  --config configs/experiments/isaac-geo-based-executor.json \
  --arm default --slug smoke \
  --scene /home/ubuntu/scene/three/three.usd \
  --spawn '{"position":[0,0,0],"yaw":0}' \
  --instruction '找到场景中的目标' \
  --dry-run
```

去掉 `--dry-run` 后，SuperNav 会使用 `SUPERNAV_ISAAC_PYTHON` 启动 `isaac-bridge`，再通过 MCP 调用同一组导航工具。桥接器默认监听 `127.0.0.1:18912`。

## 驱动实现要求

Isaac 运行时需要明确统一世界坐标、四元数顺序和单位；SuperNav 使用米、世界坐标 `[x,y,z]`，旋转输入使用 xyzw 四元数。`find_shortest_path` 应返回 `points` 和 `geodesic_distance`，`snap_point`、`is_navigable`、`cast_ray` 用于图像点导航的可达性检查。路径执行必须返回实际位姿和是否发生碰撞，不能只返回计划路径。
