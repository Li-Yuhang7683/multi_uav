# Multi-UAV Navigation

基于 Python、PyMAVLink 和 UDP 的多无人机导航与协同编队控制系统。

在 WSL 的项目根目录运行 `./start_webui.sh`，然后在 Windows 浏览器打开 [实机工作台](http://localhost:8080/)。详细步骤见 [WebUI 启动流程](WebUI启动流程.md)。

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

- Ubuntu 22.04.5 LTS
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
| tests/ | 测试目录 |

## 5. 环境部署

    sudo apt update
    sudo apt install -y python3 python3-venv python3-pip git

    python3 -m venv .venv
    source .venv/bin/activate
    python -m pip install -r requirements.txt

## 6. 配置文件

- config/vehicles.json：实机网络与车辆配置
- config/transforms.json：坐标变换标定
- config/flight_bounds.json：飞行区域约束
- config/sitl/：独立仿真配置

迁移时保留全部原始配置。
更换计算机后必须核验网络地址及实机运行条件。

## 7. 当前开发状态

- 单机航点导航：已完成实机验证
- 双机统一坐标系：已完成
- 双机 Offboard 接管：已完成实机验证
- 双机短时定点保持：已完成实机验证
- 交互任务初始化：已完成实机验证
- 异常退出及人工接管：已完成实机验证
- 交互命令与正常退出：待完整验证
- 动态编队轨迹执行：待实机验证

当前仍存在间歇性反馈阻塞、EKF Reset
及飞行期间航向偏差超限问题。

## 8. 版本管理

GitHub 私有仓库用于代码管理、工程迁移及后续开发。

虚拟环境、缓存、运行日志和历史备份不纳入 Git。
完整历史数据通过独立归档迁移。

本工程为实验性无人机导航控制系统，
未经验证的配置及功能不得直接用于实机飞行。
