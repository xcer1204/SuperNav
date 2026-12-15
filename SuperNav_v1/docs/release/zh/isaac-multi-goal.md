# 麦当劳 → 环岛 → 三与叁山：任务与标注

这条任务先到麦当劳门口，确认并标记目标 1，再穿过环岛通行区域，找到三与叁山蛋糕店、确认并标记目标 2，最后结束会话。原来的视觉确认、每个目标最多一次最终靠近、无法完成时以 `blocked` 结束、中文输出等要求仍保留。

## 启动标注页面

```bash
bash /home/ubuntu/SuperNav/SuperNav_v1/scripts/annotate_mcdonalds_route.sh
```

打开 <http://127.0.0.1:8766>。该工具使用现有俯视图，不启动 Isaac Sim，也不调用模型。终端按 Ctrl+C 停止服务；端口被占用时可加 `--port 8767`。

地图支持滚轮缩放、拖动平移和单击标点。按左侧列表依次选择八个位置：

1. 麦当劳入口左右两侧门框的地面位置，以及一个明确在门外的位置。
2. 三与叁山入口左右两侧门框的地面位置，以及一个明确在门外的位置。
3. 环岛通行道路的近端、远端各一点，顺序按从麦当劳去蛋糕店的方向。圆形范围必须互不重叠，并位于实际可行走道路，避开中央绿化。

门外方向点仅用于确定哪一侧是店外，不是停靠目标。实际合格区域是图上的门外色块：默认距入口平面 0.5–1.5 米、门框两侧各允许 0.5 米余量。近端、远端通行圆默认半径为 2 米，可按道路宽度调整。

“当前点地面高度”是 Isaac Z / SuperNav Y，单位米；初始 -1.3 来自任务起点，必须按标注处实际地面调整，不能填写相机高度。入口检查默认允许 0.75 米高度误差。若俯视图难以辨认店名或门框，请结合 Isaac 窗口或已有运行图像确认后再保存，勿用建筑中心代替入口。

保存至 `configs/local/isaac-three-mcdonalds-cake.regions.json`。未完成标注时，该文件保持 `needs_annotation`，评分会报告“待标注”，不会把模型的成功声明当成几何验证通过。

坐标约定为 SuperNav `[x, y-up, z]`：Isaac `[x, y, z]` 转为 SuperNav `[x, z, -y]`；反向转为 Isaac `[x, -z, y]`。工具根据俯视图相机标定自动换算。默认图像与相机参数分别是 `/home/ubuntu/scene/snapshots/three_top_down.png` 和同目录的 `three_top_down.json`；可用 `--image`、`--camera`、`--scene` 指定配套文件。

## 运行任务

先检查配置：

```bash
bash /home/ubuntu/SuperNav/SuperNav_v1/scripts/find_mcdonalds.sh --dry-run
```

正式运行：

```bash
bash /home/ubuntu/SuperNav/SuperNav_v1/scripts/find_mcdonalds.sh
```

任务文本与 `ordered: true`、两个 `targets` 位于 `configs/tasks/isaac-three-mcdonalds-cake.json`，由统一清单 `configs/tasks/isaac-tasks.json` 的 `includes` 登记。任务内的 `isaac_evaluation_file` 关联本路线标注。启动脚本会同时传递指令和目标元数据。Codex 配置使用官方多目标导航 Skill 及其两个依赖，开放 `hab_nav_goals`，逐阶段记录进度。当前任务拒绝在目标 1 之前标记目标 2，也拒绝在目标未全部标记时以 `achieved` 结束。进度标记仍是 Agent 的声明，几何评分在运行后独立执行。新增任务的登记和运行方法见 [任务清单说明](../../../configs/tasks/README.md)。

原有“最多一次最终靠近”的限制仍可能让 Agent 在第一家店未到门口时以 `blocked` 结束；新增多目标能力不会绕过该限制。

## 查看评分

运行目录在 `data/runs/isaac-three-mcdonalds-codex/` 下。新增文件包括：

| 文件或指标 | 含义 |
| --- | --- |
| `isaac_regions.json` | 本次运行开始时的标注快照，之后修改标注不会影响它 |
| `trajectory.json` | 完整运动轨迹、最终位置、两个目标标记及各自的轨迹边界 |
| `isaac_geometry_score.json` | 入口距离、门外方向、高度、环岛经过顺序与最终停靠结果 |
| `metrics.json` 中的 `success` | Agent 正常关闭会话并声明 `achieved`，沿用原含义 |
| `metrics.json` 中的 `independent_success` | 进程正常退出、Agent 声明成功且几何检查全部通过；待标注或证据不足时为 `null` |

几何检查要求在两次目标标记之间依次进入环岛近端、远端通行圆；提前经过、反向经过、第二次标记之后才经过都不算。两个入口均需在标记时满足门外区域条件，最终停止位置也必须仍在蛋糕店入口区域。缺少完整轨迹或无法定位标记的轨迹边界时，不推测成功。

`isaac_geometry_score.json` 的 `success` 只代表几何检查；店名、招牌等语义仍依靠 Agent 的视觉确认，并未增加自动 OCR 或语义裁判。“穿过环岛”在此由你标注的两个有序通行圆定义，不能据此验证所有交通规则。这是本场景的工程验收标准，不是官方 HabitatGS 的 SR/SPL。

要用新标注重新评分某个新格式运行目录：

```bash
cd /home/ubuntu/SuperNav/SuperNav_v1
PYTHONPATH=src /home/ubuntu/miniconda3/envs/supernav/bin/python \
  -m supernav.backends.isaac.evaluation /绝对路径/运行目录 \
  --regions configs/local/isaac-three-mcdonalds-cake.regions.json
```

该命令只更新该目录的 `isaac_geometry_score.json`，不重写原始 `metrics.json`。评分完成时退出码为 0（无论通过还是失败），待标注、证据不足或标注不匹配时退出码为 2。旧运行没有新记录的目标边界或场景哈希，可能无法追溯评分。

标注与运行会核对任务 ID、场景路径和 USD 文件 SHA256。这个哈希只覆盖主 USD 文件，不覆盖它引用的所有 Gaussian、mesh 或纹理资源；修改这些资源或重新生成地图后，应重新核对标注。
