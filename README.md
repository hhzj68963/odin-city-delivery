# Odin City Delivery · 3D 城市 L4 配送机器人仿真

一个基于留行科技（ManifoldTech）**Odin-Nav-Stack2 (ONS2)** 与 **SRU-Odin** 的 3D 城市外卖配送仿真项目。核心特点：

1. **直接调用 ONS2 官方原生 Web 控制台** —— 前端 `vendor/web_console/static/index.html` 原封不动取自 ONS2 仓库，本项目的 Python 后端实现与其 `server.py` **完全一致的 HTTP API**，因此你操作的就是 Odin-Nav-Stack2 自带的可视化网页工具本身。
2. **3D 仿真城市 + 3D 配送机器人** —— 带高度的建筑体块、车道线、斑马线、16 个红绿灯、5 类静态障碍、动态行人与手推车；`/city3d` 用纯前端等轴投影渲染 3D 城市场景与 800×550×700mm 的 3D 配送小车，并绘制 Odin1 感知扇形。
3. **正常上路的 L4 智能车** —— 基于**有向右侧车道图**规划路线（而非自由栅格），机器人靠右行驶、路口按红绿灯相位停车、斑马线让行行人、按车道限速行驶，可在车道与人行辅路通行。
4. **单 Odin1 传感器 + 障碍类型识别** —— 感知**只依赖 Odin1 一个 90° 前向深度相机**（40 射线，0.2–8m），无激光雷达、无 GPS、无环视相机。通过同一组深度射线分类出建筑墙体、行人、手推车、交通锥、路障、停放滑板车、垃圾桶、地图边界，并据此自动避障与减速。
5. **坐标任务队列** —— 控制台支持地图点选或坐标输入下发位置任务，支持多任务排队，按提交时间依次执行；完成一个自动开始下一个。

> 本项目为教学与验证用途的仿真复现。ONS2 官方仓库见 [ManifoldTechLtd/Odin-Nav-Stack2](https://github.com/ManifoldTechLtd/Odin-Nav-Stack2)（GPL-3.0）；其原生 Web 控制台前端按其许可证在此复用。SRU-Odin 的 ONNX 权重未开源，`sim/sru_policy.py` 复现其推理数据流（张量契约一致）。

## 快速开始

```bash
# Python 3.8+，仅需标准库，无需 pip 安装任何依赖
python sim_server.py --port 18090 --speed 3
```

然后浏览器打开：

| 页面 | 说明 |
|------|------|
| <http://localhost:18090> | **ONS2 原生控制台**（官方 UI）：地图点选航点、任务队列、暂停/继续/跳过/取消/返航、急停、遥控、规划器切换（NeuPAN/SRU） |
| <http://localhost:18090/city3d> | **3D 城市控制台**：3D 建筑/车道/斑马线/红绿灯/障碍/机器人，点击地图下发坐标任务、多任务队列、Odin1 障碍识别结果、交通状态 |
| <http://localhost:18090/delivery> | **配送调度看板**：订单队列、当前配送任务、营收/里程/完成数、自动接单开关、Odin1 深度扇形与运行细节 |

`--speed` 控制仿真加速倍数（默认 1；用 3 可更快看到多单配送结果）。

> 页面必须由 `sim_server.py` 通过 HTTP 提供服务，不要用 `file://` 直接打开 `index.html`——ONS2 控制台依赖 HTTP API 与后端通信。

## 操作方式

### 下发坐标任务（推荐）
1. 打开 `/city3d`，在 3D 地图上**点击目标位置**，或在左侧输入 x/y 后点「下发」。
2. 可连续下发多个任务，右侧面板显示按提交时间排序的队列；机器人完成当前任务后自动执行下一个。
3. 「清空队列」可移除全部待执行任务，单个任务可单独删除。

### 手动下发任务（ONS2 原生流程）
1. 在原生控制台左侧「点选航点」状态下，点击城市地图设置目标点（拖拽可设到达朝向）。
2. 点击「执行任务」，机器人即从当前位置规划车道路径并导航过去。
3. 可用暂停/继续/跳过/取消/返航按钮控制；急停按钮锁定底盘。

### 自动配送
启动后机器人自动从充电站出发，按生成的订单依次取餐、送达。配送看板可观察订单流转，原生控制台可实时看到位姿与任务状态。自动接单可在看板中关闭，以便独占任务队列。

### 切换局部规划器
ONS2 原生控制台的规划器下拉框真正映射到两套局部控制器：
- **NeuPAN**：车道 lookahead + 前向深度安全修正（pure-pursuit 等价物）。
- **SRU**：`sim/sru_policy.py`，复现 SRU-Odin 的 2576 维观察（16 本体状态 + 2560 深度 latent）、512 维 LSTM-SRU 循环记忆、`tanh(raw) * policy_scale [0.6,0.3,0.6]` 动作头；40 条 Odin1 射线上采样到 64 列，策略输出的 best-gap 航向与车道目标按前方净空融合。

## 与 Odin-Nav-Stack2 的对应关系

| 环节 | ONS2 真实栈 | 本项目仿真 |
|------|-------------|-----------|
| Web 控制台 | `web_console/` (`:18090`) | 官方前端原样复用，后端同 API 契约 |
| 全局规划 | `map_planner` A* + 占据栅格 | `sim/traffic.py` 有向右侧车道图 + `sim/nav.py` A* 备用 |
| 交通规则 | 真实交通法规由运营层负责 | `TrafficController`：红绿灯相位、停止线、斑马线让行、限速门 |
| 局部规划 | NeuPAN / SRU | `LocalNavigator` / `SRUPolicy`（可切换） |
| 任务管理 | `mission_manager` 多航点任务 | `sim/world.py` 航点状态机 + 坐标任务队列 |
| 感知 | Odin1（深度/点云/里程计） | Odin1 单目前向深度（40 射线）+ 障碍类型分类 |
| 地图 | ROS `*.pgm` + `*.yaml` | 生成 ROS 标准 `maps/city_block.pgm/.yaml` + 3D 语义层 |
| 载体 | SW01 / Go2 / 自定义 profile | Coco 风格 800×550×700mm 差速小车 |

真实部署时：把 `maps/city_block.pgm/.yaml` 放入 ONS2 的 maps 目录，按 `robots/_template/robot.yaml` 建立配送小车 profile（footprint length=0.8, width=0.55），即可用同一套 ONS2 控制台在真实机器人上运行。

## 主要 HTTP 接口

官方 ONS2 契约（原生控制台消费）：`/api/state`、`/api/map.png`、`/api/stack/state`、`/api/stack/start`、`/api/stack/stop`、`/api/mission/start`、`/api/mission/pause|resume|cancel`、`/api/teleop`、`/api/estop`、`/api/nav/command` 等。

本项目扩展：

| 接口 | 说明 |
|------|------|
| `GET /api/city` | 3D 城市语义：建筑、车道、斑马线、红绿灯相位、静态障碍、地标、机器人尺寸 |
| `POST /api/task` | 任务队列：`add` / `list` / `remove` / `clear`；`add` 需 `x`,`y`，可选 `name`,`kind` |
| `POST /api/order` | 订单：`new` / `dispatch` / `auto_on` / `auto_off` / `auto_toggle` |

`/api/state` 额外返回 `navigation`（规划器、张量维度、交通原因、红绿灯相位、当前路径与游标）与 `sensing`（40 条深度、最小距离、动态参与者、静态障碍、`detections` 障碍类型列表、近似碰撞统计）。

## 项目结构

```
odin-city-delivery/
├── sim_server.py                 # 仿真后端：复刻 ONS2 Web Console API
├── sim/
│   ├── city.py                   # 城市占据栅格 + 3D 语义层 + ROS PGM/YAML 导出
│   ├── traffic.py                # 有向右侧车道图 + 红绿灯/斑马线/限速交通门
│   ├── nav.py                    # A* + Odin1 深度观测与障碍分类 + 差速运动学 + 矩形足迹
│   ├── sru_policy.py             # SRU-Odin 端到端策略接口（2576/512/tanh 缩放）
│   └── world.py                  # 订单生命周期 + 坐标任务队列 + ONS2 航点状态机
├── maps/
│   ├── city_block.pgm            # 生成的 ROS 标准地图
│   └── city_block.yaml
└── vendor/web_console/static/
    ├── index.html                # ONS2 官方原生控制台前端（原样）
    ├── city3d.html               # 3D 城市与机器人可视化控制台（本项目扩展）
    └── delivery.html             # 配送业务看板（本项目扩展）
```

## 传感器与载体约束

- **仅 Odin1 一个传感器**：前向深度相机，水平视场 90°，40 条射线，量程 0.2–8m。无激光雷达、GPS、环视相机；车身后方不感知，脱困仅依赖记忆与前向深度。
- **Coco 风格配送小车**：长宽高 800×550×700mm，差速底盘（不可侧移），矩形足迹四角碰撞检测，最大线速度 0.55 m/s、角速度 1.2 rad/s。
- **L4 合规**：右侧车道图保证靠右行驶；红灯在停止线前停车；斑马线遇行人/手推车让行（带超时防死锁）；交通门在局部控制器输出 `cmd_vel` 前统一施加限速。

## 验证

- 车道图规划覆盖全部地标，30 条商家→顾客路线通行验证通过。
- 自动配送与坐标任务长仿真：NeuPAN 与 SRU 均可完成单任务与多任务顺序执行；SRU 调优后在 3 任务序列中全部完成且碰撞数低于 NeuPAN。
- 障碍分类可识别建筑、行人、手推车、交通锥、路障、停放滑板车、垃圾桶、地图边界。
- 全部页面与 API 端点返回 200，`/api/state`、`/api/city`、`/api/task`、`/api/stack/state` 字段与前端消费一致。
