# Isaac 任务清单

以后在本项目创建的 Isaac 导航任务统一登记到 `isaac-tasks.json`，通过统一启动器选择任务。清单沿用官方 `instructions` / `includes` 格式，不将文档示例自动加入可运行列表。

当前任务：

| task_id | 内容 | 独立几何评分 |
| --- | --- | --- |
| `three-mcdonalds-cake` | 麦当劳 → 环岛 → 三与叁山 | 已关联路线标注 |
| `three-sanyusanshan` | 从现有起点寻找三与叁山，停在入口前约 1 米并确认店名 | 暂未配置 |
| `sigema-count-yellow-bikes` | 沿当前巷子检查两侧，去重统计黄色共享单车 | 未配置，计数依据视觉证据 |
| `sigema-find-locksmith-scooter` | 寻找后备箱写着“开锁换锁”的电动车，靠近核实文字与所属车辆 | 未配置，依据视觉证据确认 |
| `traffic-cross-two-roads` | 沿两处斑马线依次完整穿过两条不同马路，最终停在人行道上 | 未配置，按两阶段视觉证据记录 |
| `<场景ID>-inspect` | 观察、短距离移动、重新观察后结束；每个场景一条 | 未配置，属于接入巡检 |

`three-sanyusanshan` 的场景、起点、朝向和相机高度显式记录在 `isaac-three-sanyusanshan.json`。它沿用“最多一次最终靠近”的限制，使用单目标导航 Skill。

`sigema-count-yellow-bikes` 沿用已通过真实导航检查的 sigema 起点和相机高度，统计起点所在巷子及两侧停车区域内的黄色共享单车。分段观察、跨视角去重，疑似车辆单列；仅在完整覆盖且无影响总数的未核实区域时报告总数并成功结束，否则报告“已确认至少 N 辆”及未完成原因。该任务按覆盖和计数完成度验收，不要求逐辆到达约 1 米。目前未设置人工计数真值或自动计数评分，Agent 声明成功不等于独立核验计数正确。

```bash
# 创建后的配置检查；去掉 --dry-run 即正式执行计数。
bash /home/ubuntu/SuperNav/SuperNav_v1/scripts/run_isaac_task.sh \
  --scene sigema --task-id sigema-count-yellow-bikes --dry-run
```

## 查看与运行

`traffic-cross-two-roads` 沿用已验证的 traffic 起点，使用两个有序目标分别记录完整过街。若初始位置在车行道内，先到达人行道建立起点，此准备段不计数。每次都需沿斑马线从一侧走到对侧人行道；原路返回同一条斑马线、仅到分隔岛或接近路缘不算第二条马路。两项目标完成后才结束。当前没有独立过街区域标注或轨迹评分，模型报告和目标标记不构成路径始终位于斑马线内的独立验证。

```bash
bash /home/ubuntu/SuperNav/SuperNav_v1/scripts/run_isaac_task.sh \
  --scene traffic --task-id traffic-cross-two-roads
```

`sigema-find-locksmith-scooter` 沿用已验证的 sigema 起点、朝向、相机高度和碰撞配置。成功需要在最新图像中读清尾箱上的“开锁”和“换锁”，并确认尾箱属于同一辆电动车；附近店铺或墙上的广告不算。任务限制对同一候选的反复靠近，无法核实时如实结束。尚未设置独立目标位置标注或文字识别评分。

```bash
bash /home/ubuntu/SuperNav/SuperNav_v1/scripts/run_isaac_task.sh \
  --scene sigema --task-id sigema-find-locksmith-scooter
```

```bash
# 查看任务；不带参数也只显示列表，不会启动导航。
bash /home/ubuntu/SuperNav/SuperNav_v1/scripts/run_isaac_task.sh --list

# 检查指定任务。
bash /home/ubuntu/SuperNav/SuperNav_v1/scripts/run_isaac_task.sh \
  --task-id three-mcdonalds-cake --dry-run

# 正式运行指定任务。
bash /home/ubuntu/SuperNav/SuperNav_v1/scripts/run_isaac_task.sh \
  --task-id three-mcdonalds-cake
```

统一启动器默认读取 `configs/experiments/isaac-tasks-codex.json`，结果放到 `data/runs/isaac-tasks/`，每次使用新的运行名称。原来的 `scripts/find_mcdonalds.sh` 保留为现有路线的快捷入口，输出目录仍为 `data/runs/isaac-three-mcdonalds-codex/`。

## 场景切换与批量运行

`isaac-scene-inspections.json` 登记了以下 8 个场景。每条巡检任务显式保存 USD、地面起点、朝向、相机高度和碰撞网格路径；`spawn_source` 记录起点来源。新场景的初始位置取自已有路线/标注，并在加载时吸附到 NavMesh。

| 场景ID | USD 文件（相对于 `/home/ubuntu/scene`） | 碰撞网格 |
| --- | --- | --- |
| `three` | `three/three.usd` | `/World/collision/CollisionMesh` |
| `company` | `company/company.usd` | `/World/collision/CollisionMesh` |
| `jingzhang_new` | `jingzhang_new/jingzhang_new.usd` | `/World/collision_static_collider/collision_mesh/mesh` |
| `park` | `park/park.usd` | `/World/collision/CollisionMesh` |
| `school` | `school/school.usda` | `/World/collision/CollisionMesh` |
| `sigema` | `sigema/sigema.usd` | `/World/collision/CollisionMesh` |
| `three_floor` | `three_floor/three_floor.usd` | `/World/CollisionMesh` |
| `traffic` | `traffic/traffic.usd` | `/World/collision/CollisionMesh` |

```bash
cd /home/ubuntu/SuperNav/SuperNav_v1

# 只查看场景或某场景的任务。
bash scripts/run_isaac_task.sh --list-scenes
bash scripts/run_isaac_task.sh --scene park --list

# 切换到 park，默认运行 park-inspect；去掉 --dry-run 正式运行。
bash scripts/run_isaac_task.sh --scene park --dry-run

# 每个场景各运行一次巡检；去掉 --dry-run 正式运行。
bash scripts/run_isaac_task.sh --batch --scenes all --dry-run

# 选择部分场景，或明确选择一组任务。
bash scripts/run_isaac_task.sh --batch --scenes park,school,traffic
bash scripts/run_isaac_task.sh --batch --task-ids three-sanyusanshan,park-inspect

# 每个场景重复 3 次，放入独立结果目录。
bash scripts/run_isaac_task.sh --batch --scenes all --reps 3 \
  --output-dir data/runs/isaac-multiscene
```

`--scene` 是场景 ID，选择该场景的巡检任务；配合 `--task-id` 可选该场景内的其他任务。不会将 three 的找店任务直接搬到另一个场景。`--batch --scenes all` 只选每个场景的巡检；单独 `--batch` 则运行清单内全部任务，包括找店和计数任务。批次串行执行，自动添加唯一 `--run-tag`，可显式指定标签以复用官方跳过已有运行的机制。批次选项 `--reps`、`--output-dir`、`--model` 等传给官方 `supernav run`，结果按任务分别保存，`_sweeps/` 保存批次选择和配置。

`door` 目前只有 PLY 资源，没有 USD 入口；`dynbench_easy_0` 只有人群配置。它们未列入可运行场景。此清单加载静态 USD，不会自动加载 `crowd_composition.toml` 中的行人或 Go2 动力学。

### 真实场景检查（无需模型调用）

```bash
cd /home/ubuntu/SuperNav/SuperNav_v1
PYTHONPATH=src /home/ubuntu/miniconda3/envs/supernav/bin/python \
  scripts/smoke_isaac_scenes.py --scenes all
```

该检查逐场景启动独立、无窗口 Isaac 进程，验证四向 RGB、碰撞深度、NavMesh 起点吸附、图像选点移动、转向和关闭会话。默认每个场景超时 600 秒，失败后继续检查后续场景。可用 `--scenes park,school` 选择子集、`--output-dir` 指定一个新的结果目录、`--isaac-python` 更换 Isaac Python。结果包含 `summary.json` 和每场景的 `report.json`、`runtime.log`、图像与轨迹。它证明底层接入和短程移动，不代表已经完成场景内的语义寻路任务。

2026-12-13 接入验证：8/8 场景通过真实检查，每场景移动约 1.9–3.1 米；全场景批量 dry-run 通过；48 项 Isaac 相关回归测试通过。检查结果位于 `data/runs/isaac-scenes-smoke/scene-integration-20261213/summary.json`，同目录的 `scene-contact-sheet.jpg` 汇总了每场景初始四向画面。dry-run 产物位于 `data/runs/isaac-scenes-dry-run/`。

## 创建任务

可以直接向 `isaac-tasks.json` 的 `instructions` 数组追加任务对象。任务较长时，建议每条任务单独建一个 JSON 文件，顶层仍为 `{"instructions": [...]}`，然后把文件名登记到统一清单的 `includes`。`includes` 路径相对于清单所在目录解析；同一任务只登记一次，`task_id` 必须唯一。

每条任务需要 `task_id`、`slug`、`text`。`task_id` 使用小写字母、数字、短横线或下划线。默认场景、起点继承 three 场景配置，也可以按任务填写绝对路径 `scene` 和 `spawn`。

当前默认场景为 `/home/ubuntu/scene/three/three.usd`，默认起点为 SuperNav `[-5.0, -1.3, -10.0]`，默认 `yaw` 为 0。任务内填写的 `scene` 和 `spawn` 优先于实验配置；`spawn` 整段替换继承值，修改时应同时填写位置、朝向及需要的相机高度。

例如下面这些字段放在同一个任务对象中，数值使用现有起点：

```json
"scene": "/home/ubuntu/scene/three/three.usd",
"spawn": {
  "position": [-5.0, -1.3, -10.0],
  "yaw": 0.0,
  "sensor_height": 1.5
}
```

位置以米为单位，采用 SuperNav `[x, y-up, z]`，表示地面上的代理位置；`sensor_height` 是相机相对该位置的高度。Isaac `[x, y, z]` 转为 SuperNav `[x, z, -y]`，反向则为 Isaac `[x, -z, y]`。任务 JSON 的 `yaw` 使用弧度，90° 填 `1.57079632679`，不要直接填 `90`。也可使用 `[x, y, z, w]` 顺序的 `start_rotation` 四元数替代 `yaw`。

选择新场景时，当前驱动要求米制、Z-up USD，具有可见外观、可用碰撞三角网格和能够成功烘焙的 NavMesh；默认碰撞 mesh 路径为 `/World/collision/CollisionMesh`。起点应位于可行走区域附近。更换 USD 路径后，dry-run 只检查配置流程，不证明该新场景能够加载或行走。

新任务应填写 `scene_id` 便于场景筛选；碰撞路径不同的场景需要填写 `isaac_collision_mesh`（绝对 USD prim 路径），例如 `three_floor` 的 `/World/CollisionMesh`。该字段由每任务 bridge 传给运行时，不依赖模型填写。也可在实验配置中指定默认值；任务内显式 `null` 恢复标准碰撞路径。新增任务可复制对应巡检行的场景字段，再替换任务 ID、描述和评分标注。

除场景和起始位姿，还需要在 `text` 中写清目标、确认依据、到达条件、必经区域及重试/停止规则。例：看到招牌算找到，还是必须到入口外约 1 米，是否允许重新靠近，无法完成时以 `blocked` 结束。普通运行的完成状态依据 Agent 声明；若需按真实位置独立验收，再关联下述评分标注。

单目标任务可以不写 `targets`。需要分阶段记录的任务填写 `targets`（序号从 1 连续递增）和布尔值 `ordered`，同时保持 `text` 与目标列表一致。统一配置会自动选用单目标或多目标提示、几何导航 Skill 和工具白名单。它使用当前的 Isaac 几何移动接口；新增操作类任务仍需相应工具支持。

评分标注通过每条任务的 `isaac_evaluation_file` 关联，路径相对于项目根目录。例如现有路线关联 `configs/local/isaac-three-mcdonalds-cake.regions.json`。未填写或为 `null` 的任务只记录常规运行指标，不会套用其他任务的几何评分。修改任务身份或目标后，标注必须与相应的任务 ID、场景和评分规则一致。

当前标注页面和几何评分器支持“两处入口＋两个有序通行区域”这种路线结构。其他目标数量或规则可以登记、运行，但独立评分需要另外适配；不要直接复制现有路线的标注文件。

无需为每个新任务创建 shell 脚本。可追加 `--config`、`--output-dir`、`--model` 等正常运行选项，或用 `--task-file` 临时读取另一个兼容清单。

也可通过官方批量入口读取同一清单：

```bash
cd /home/ubuntu/SuperNav/SuperNav_v1
PYTHONPATH=src /home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav run \
  --config configs/experiments/isaac-tasks-codex.json \
  --task-ids three-mcdonalds-cake --dry-run
```

正式批量运行时去掉 `--dry-run`；`--task-ids` 可以用逗号列出多个任务，不传则运行所有符合条件的任务。官方批量入口默认跳过已有同名运行目录，需要重复实验时使用新输出目录或 `--run-tag`。
