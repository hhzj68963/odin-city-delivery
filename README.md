# Odin City Delivery · 城市外卖配送机器人仿真

一个基于留行科技（ManifoldTech）**Odin-Nav-Stack2 (ONS2)** 的城市外卖配送仿真项目。核心特点：

1. **直接调用 ONS2 官方原生 Web 控制台** —— 前端 `web_console/static/index.html` 原封不动取自 ONS2 仓库，本项目的 Python 后端实现与其 `server.py` **完全一致的 HTTP API**，因此你操作的就是 Odin-Nav-Stack2 自带的可视化网页工具本身。
2. **真实城市场景 + 外卖配送业务** —— 街区路网、建筑、公园、商家与顾客楼宇；机器人自动接单 → 到店取餐 → 城市道路配送 → 送达，订单流程映射为 ONS2 多航点任务。
3. **Coco 风格配送小车 + 仅 Odin1 单传感器** —— 800×550×700mm 小型轮式底盘（差速、不可侧移），感知**只依赖 Odin1 一个 90° 前向深度相机**（40 射线，0.2–8m），无激光雷达、无 GPS、无环视相机。

> 本项目为教学与验证用途的仿真复现。ONS2 官方仓库见 [ManifoldTechLtd/Odin-Nav-Stack2](https://github.com/ManifoldTechLtd/Odin-Nav-Stack2)（GPL-3.0）；其原生 Web 控制台前端按其许可证在此复用。

## 快速开始

```bash
# Python 3.8+，仅需标准库，无需 pip 安装任何依赖
python sim_server.py --port 18090 --speed 3
```

然后浏览器打开：

- **ONS2 原生控制台**：<http://localhost:18090> —— 官方 UI：地图点选航点、任务队列、暂停/继续/跳过/取消/返航、急停、W/A/S/D/Q/E 遥控、规划器切换（NeuPAN/SRU）、地图与位姿显示。
- **配送调度看板**：<http://localhost:18090/delivery> —— 订单队列、当前配送任务、营收/里程/完成数、自动接单开关。

`--speed` 控制仿真加速倍数（默认 1；用 3 可更快看到多单配送结果）。

## 操作方式

### 自动配送（默认）
启动后机器人自动从充电站出发，按生成的订单依次取餐、送达。打开配送看板可观察订单流转，打开原生控制台可实时看到机器人在城市地图上的位置与任务状态。

### 手动下发任务（ONS2 原生流程）
1. 在原生控制台左侧「点选航点」状态下，点击城市地图设置目标点（拖拽可设到达朝向）。
2. 点击「执行任务」，机器人即从当前位置规划 A* 路径并导航过去。
3. 可用暂停/继续/跳过/取消/返航按钮控制；急停按钮锁定底盘。

### 配送看板
- 「+ 新订单」随机生成订单；「立即派单」把待接订单下发；「自动接单」开关控制是否自动流转。

## 与 Odin-Nav-Stack2 的对应关系

| 环节 | ONS2 真实栈 | 本项目仿真 |
|------|-------------|-----------|
| Web 控制台 | `web_console/` (`:18090`) | 官方前端原样复用，后端同 API 契约 |
| 全局规划 | `map_planner` A* + 占据栅格 | `sim/nav.py` A* + 膨胀栅格 |
| 局部规划 | NeuPAN / SRU | 前向深度 pure-pursuit + 安全修正（ONS2 局部层等价物）|
| 任务管理 | `mission_manager` 多航点任务 | `sim/world.py` 航点状态机（取餐/送达点）|
| 感知 | Odin1（深度/点云/里程计） | Odin1 单目前向深度（40 射线）|
| 地图 | ROS `*.pgm` + `*.yaml` | 生成 ROS 标准 `maps/city_block.pgm/.yaml` |
| 载体 | SW01 / Go2 / 自定义 profile | Coco 风格 800×550×700mm 差速小车 |

真实部署时：把 `maps/city_block.pgm/.yaml` 放入 ONS2 的 maps 目录，按 `robots/_template/robot.yaml` 建立配送小车 profile（footprint length=0.8, width=0.55），即可用同一套 ONS2 控制台在真实机器人上运行。

## 项目结构

```
odin-city-delivery/
├── sim_server.py                 # 仿真后端：复刻 ONS2 Web Console API
├── sim/
│   ├── city.py                   # 城市占据栅格地图 + ROS PGM/YAML 导出
│   ├── nav.py                    # A* 全局 + Odin1 深度局部 + 差速运动学 + 矩形足迹
│   └── world.py                  # 订单生命周期 + ONS2 航点任务状态机
├── maps/
│   ├── city_block.pgm            # 生成的 ROS 标准地图
│   └── city_block.yaml
└── vendor/web_console/static/
    ├── index.html                # ONS2 官方原生控制台前端（原样）
    └── delivery.html             # 配送业务看板（本项目扩展）
```

## 传感器说明

仅使用 **Odin1 一个传感器**：前向深度相机，水平视场 90°，40 条射线，量程 0.2–8m。机器人**没有**激光雷达、GPS、IMU 以外的定位源或环视相机；车身后方不感知，倒车/脱困仅依赖记忆与前向深度。这符合"单 Odin1 传感器"的约束。

## 验证

- A* 对全部 5 商家 × 6 顾客 = 30 条路线均可通行（矩形足迹采样验证通过）。
- 自动配送长仿真：连续完成多单、营收随订单累积、碰撞维持在低位。
- Web API 全部端点（`/api/state`、`/api/map.png`、`/api/mission/start`、`/api/order` 等）验证通过。
