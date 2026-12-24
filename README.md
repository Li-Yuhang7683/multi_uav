# Multi-UAV Navigation

基于 Python、PyMAVLink 和 UDP 的多无人机导航与协同编队控制系统。

**2026-12-24 交接** · [项目进度与待办](docs/V1_PROJECT_HANDOVER.md) · [实飞验证记录](docs/V1_FLIGHT_VALIDATION_HANDOVER.md) · [WebUI 启动流程](WebUI启动流程.md) · [方案与参数恢复](archives/webui/README.md)

当前开发分支为 `feature/v1-dual-visual-yaw`。已部署的 WSL 环境在项目根目录运行 `./start_webui.sh`，然后在 Windows 浏览器打开[实机工作台](http://localhost:8080/)。仅查看页面不会连接设备。新电脑请先安装依赖、构建页面，按需恢复方案。

## 1. 项目目标

- 无人机单机自主导航
- 多无人机统一世界坐标系
- 基于外部动捕的室内定位
- PX4 Offboard 控制
- 多无人机协同轨迹规划
- 动态编队、队形切换与在线重规划
- 交互式任务控制与人工接管

## 2. 系统架构

地面计算机：WSL2 + Python + PyMAVLink
无线通信：ESP32-C5 + UDP
飞行控制：PX4
定位系统：外部光学动捕

项目采用 Python 直接连接 PX4 的方式，
不依赖 ROS 2 或 MAVROS。

## 3. 开发环境

- WSL2 Ubuntu 24.04，Conda 环境 `multi-uav`
- Python 3.10.12
- pymavlink 2.4.50
- fastcrc 0.5.0
- lxml 6.2.1

## 4. 工程结构

| 目录 | 功能 |
| --- | --- |
| communication/ | MAVLink 通信及多机连接管理 |
| config/ | 实机配置、坐标标定及 SITL 配置 |
| controller/ | 控制器、目标发送及导航控制 |
| formation/ | 编队规划、任务管理及交互控制 |
| planner/ | 位置与航向轨迹规划 |
| safety/ | 安全监测及飞行授权 |
| state/ | 状态管理及坐标变换 |
| scripts/ | 运行入口及测试脚本 |
| docs/ | 项目技术文档 |
| web/ | 实机工作台、方案管理与飞行会话 |
| vision/ | 视觉 SSE 数据、帧时效与闭环补偿 |
| archives/webui/ | 已核对的 WebUI 方案库与单方案存档 |
| tests/ | 测试目录 |

## 5. 环境部署

使用 [WebUI 首次部署步骤](WebUI启动流程.md#首次克隆或换电脑)准备 Conda、两份 Python 依赖和前端。日常启动无需重复安装，已运行的服务无需再次启动。

## 6. 配置文件

- config/vehicles.json：实机网络与车辆配置
- config/transforms.json：坐标变换标定
- config/flight_bounds.json：飞行区域约束
- config/sitl/：独立仿真配置

WebUI 运行时读取本机 `web/.local/workbench.json`。更换电脑后请核对方案、机组、网络、标定和接管验证。[存档快照](archives/webui/README.md)不会自动覆盖本机方案。

## 7. 当前开发状态

- 主线为一架母机与一架子机的室内相对导航。支持多航点自动推进、逐点判稳、飞行中微调、末点视觉补偿和抓取后卸力。
- 地面母机模式已有自动 Offboard、XY 与 Yaw 联合闭环、板卡触发卸力和末端保持的实飞记录。空中母机有双机视觉阶段记录，空中板卡自动卸力仍待验证。
- 当前存档选中「四航点视觉对接」v49。最新记录对应 v48，v49 的 1.3 m/s 参考速度尚无实飞结论。优先排查自动切换超时和卸力位移保护，详见[项目交接](docs/V1_PROJECT_HANDOVER.md)。

## 8. 版本管理

GitHub 私有仓库用于代码管理、工程迁移及后续开发。

虚拟环境、缓存、飞行日志、访问凭据和本机接管验证不纳入 Git。方案库按需在 `archives/webui/` 单独存档。

本工程为实验性无人机导航控制系统，
未经验证的配置及功能不得直接用于实机飞行。
