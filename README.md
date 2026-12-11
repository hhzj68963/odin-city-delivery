# Odin City Delivery · 城市外卖配送机器人仿真

基于留行科技 **Odin-Nav-Stack2 (ONS2)** 的城市外卖配送仿真：

1. **直接调用 ONS2 官方原生 Web 控制台** —— 前端 `web_console/static/index.html` 原样取自 ONS2，Python 后端实现与其 `server.py` 一致的 HTTP API。
2. **真实城市场景 + 外卖配送业务** —— 街区路网、建筑、公园、商家与顾客；自动接单 → 到店取餐 → 城市配送 → 送达。
3. **Coco 风格配送小车 + 仅 Odin1 单传感器** —— 800×550×700mm 差速底盘；感知仅依赖 Odin1 一个 90° 前向深度相机（40 射线，0.2–8m），无激光雷达/GPS/环视相机。

> 教学与验证用途仿真复现。ONS2 官方仓库见 [ManifoldTechLtd/Odin-Nav-Stack2](https://github.com/ManifoldTechLtd/Odin-Nav-Stack2)（GPL-3.0），其原生控制台前端按许可证在此复用。

## 快速开始

```bash
# Python 3.8+，仅标准库，无需 pip
python sim_server.py --port 18090 --speed 3
```

- **ONS2 原生控制台**：<http://localhost:18090> —— 官方 UI：地图点选航点、任务队列、急停、遥控、规划器切换、地图与位姿显示。
- **配送调度看板**：<http://localhost:18090/delivery> —— 订单队列、当前任务、营收/里程、自动接单。

`--speed` 为仿真加速倍数。

## 操作

- **自动配送**：启动后机器人自动接单、取餐、送达；看板可观察业务流转，控制台可看实时位置与任务状态。
- **手动下发任务**：在原生控制台点选地图设航点 → 执行任务；机器人用 A* 规划并导航。
- **配送看板**：新订单 / 立即派单 / 自动接单开关。

## 与 ONS2 的对应关系

| 环节 | ONS2 真实栈 | 本仿真 |
|------|-------------|-----------|
| Web 控制台 | `web_console/` (`:18090`) | 官方前端原样复用 + 同 API 契约后端 |
| 全局规划 | `map_planner` A* | A* + 膨胀栅格 |
| 局部规划 | NeuPAN / SRU | 前向深度 pure-pursuit + 安全修正 |
| 任务管理 | `mission_manager` 多航点 | 航点状态机（取餐/送达点）|
| 感知 | Odin1 | Odin1 单目前向深度（40 射线）|
| 地图 | ROS PGM/YAML | 生成 `maps/city_block.pgm/.yaml` |
| 载体 | SW01/Go2/自定义 | Coco 800×550×700mm 差速小车 |

真实部署：把地图放入 ONS2 maps 目录，按 `robots/_template/robot.yaml` 建 profile（footprint 0.8×0.55m），即可用同一控制台跑真机。

## 结构

```
odin-city-delivery/
├── sim_server.py                 # 仿真后端（ONS2 Web Console API）
├── sim/{city,nav,world}.py       # 城市地图 / 导航 / 订单与任务
├── maps/city_block.{pgm,yaml}    # ROS 标准地图
└── vendor/web_console/static/
    ├── index.html                # ONS2 官方原生控制台（原样）
    └── delivery.html             # 配送业务看板（扩展）
```

## 验证

- 30 条商家→顾客路线矩形足迹通行验证全部通过。
- 自动配送长仿真连续完成多单，碰撞维持低位。
- 官方控制台所有 API 端点验证通过，无遗漏。
