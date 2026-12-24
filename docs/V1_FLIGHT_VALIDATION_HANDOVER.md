# Multi-UAV V1 实飞验证与交接记录

更新至 2026-12-24（北京时间） · [项目交接](V1_PROJECT_HANDOVER.md) · [WebUI 启动](../WebUI启动流程.md) · [方案恢复](../archives/webui/README.md)

**当前证据支持的范围**为地面母机、子机实际进入 Offboard、四航点自动推进、末点视觉 XY 与 Yaw 修正、板卡触发卸力并发出末端推力指令。已有空中母机视觉阶段快照。空中板卡自动卸力全程、机械夹持承载能力以及最新 v49 参数的实飞效果仍需分别验证。

运行代码存档 [c25e20c7](https://github.com/Li-Yuhang7683/multi_uav/commit/c25e20c7a825173984820da23b6047e4529f360c) 和方案库 [927e7427](https://github.com/Li-Yuhang7683/multi_uav/commit/927e742748988b0ad5e0043ffe7abd83280540fa) 均在下列任务之后提交。当次任务按方案版本和实际记录标注，无法从这些文件反推每一轮的完整源码提交。存档提交说明中“板卡自动卸力仅经过离线验证”已由下方本机记录补充。

## 2026-12-24 地面母机最近五次任务

本次只读核对了本机 `logs/flights/` 当时保留的五对 `summary.json` 与 `telemetry.csv`。五次均为 `body_8` 地面母机、`body_4` 子机，选择自动切换 Offboard 和板卡自动卸力，记录有本次板卡授权。位置修正仅启用 X/Y，另启用 Yaw。时间为任务开始时刻，速度列为导航参考限速。CSV 丢弃计数均为 0，不能据此判断无线链路是否丢包。

| 开始时间 | 方案版本 | m/s | 实际达到的阶段 | 最终退出与判断 |
| --- | --- | ---: | --- | --- |
| 14:42:07 | v44 | 0.3 | P1 至 P4 → 联合视觉 → 板卡卸力 → `UNLOAD_HOLD` | `UNLOAD_DISARMED`，收到上锁反馈后停发，未记录卸力接管 |
| 14:50:16 | v45 | 1.0 | P4 联合视觉，未进入卸力 | `MODE_EXIT`，末次模式 `POSCTL`，切换来源未知 |
| 14:51:28 | v46 | 0.6 | P4 联合视觉，未进入卸力 | `MODE_EXIT`，末次模式 `POSCTL`，切换来源未知 |
| 15:11:36 | v48 | 0.8 | `WAIT_OFFBOARD`，未进入航点导航 | `AUTO_OFFBOARD_TIMEOUT`，发出请求后在 3 秒确认窗口内未取得符合条件的模式确认 |
| 15:14:16 | v48 | 0.8 | P4 联合视觉 → 板卡卸力 → 末端保持 → `UNLOAD_TAKEOVER` | 先触发位移保护，再以 `UNLOAD_DISARMED` 停发。不能只看最终退出码 |

### 两次板卡触发卸力的区别

- **14:42:07**。记录中 `unload_source=board`，指令类型从 `POSITION_YAW` 转为 `BODY_RATES_THRUST`。归一化推力指令从约 0.2670 降至 0.02670，随后保持至上锁反馈。视觉位置状态曾进入 `SETTLING`，没有 `ALIGNED` 记录。夹持触发与视觉误差达标分别判断。
- **15:14:16**。本次记录中有 `xyz_status=ALIGNED`。推力指令从约 0.2763 降至 0.02763。进入末端保持约 2.1 秒后，首个卸力接管样本的三维世界位移约 0.211 m，超过 0.20 m 门限。记录原因为 `POSITION_TRACKING_DEVIATION_TAKEOVER`，最后快照约 0.403 m。接管期间保留最后推力指令，随后上锁。记录不能单独区分夹具移动、机体运动和定位变化。
- 两次均设置连续确认 100 ms、卸力 2 s、保留确认时指令的 10%。数值来自地面程序发出的推力目标，无法直接换算为实际升力、转速或机械臂所受载荷。上锁反馈不能单独证明 Kill 的触发方式。

**版本分界**。15:15:04 保存 v49，和 v48 比较只改变 `flight_tuning.speed`，从 0.8 m/s 提至 1.3 m/s。上述五次没有 v49。不能据此宣布 v49 通过，也不能把早前 v48 的超时或位移异常归因于这次提速。

## 2026-12-21 至 23 日补充证据

| 日期与来源 | 可确认的事实 | 尚不能确认的事项 |
| --- | --- | --- |
| 12 月 21 日，飞手反馈与早期 CSV | 飞手曾报告完整走完四航点。15:12:13 的 CSV 可见 P1 至 P4、末点判稳和 `VISUAL_YAW`。17:02:02 的 CSV 还出现位置修正 `CORRECTING` | 飞手反馈未绑定到唯一一条 CSV。单次出现修正状态无法证明误差持续收敛 |
| 12 月 22 日，历史退出摘要 | 出现 `TRANSFORM_INACTIVE`、`FLIGHT_FEEDBACK_INVALID`、`YAW_STALE`、`SETPOINT_STREAM_LOST` 等不同退出路径 | 退出码不足以认定网络、遥控或估计器中的唯一根因 |
| 12 月 23 日 16:49:04，历史摘要与现场反馈 | 旧版 `UNLOAD_HOLD` 因 `FLIGHT_FEEDBACK_INVALID` 中断。飞手曾报告卸力后恢复动力。现版在末端指令成功发出后容许新鲜的在空中或已落地状态，仍检查模式、上锁、反馈和超时 | 新版不能在停发、电脑故障或飞控自主换模式后保证维持推力 |
| 12 月 23 日 17:13:41，WebUI 备份快照 | v40，`body_8` 与 `body_4` 均报告在空中，母机 Position，子机手动切换方式且反馈 Offboard。到达 P4，旧时限触发 `TRIAL_DURATION_TAKEOVER`，随后 `VISUAL_TAKEOVER_TIMEOUT` | 本次未见卸力状态。空中卸力已获当次授权不代表实际触发 |
| 12 月 23 日晚，旧会话摘要 | 多次在 `VISION_LOST_TAKEOVER` 后超时停发。目前 WebUI 对可恢复的断流采用冻结补偿、相对跟随、重新判稳后恢复 | 尚需以新版本实测核对移动母机、长时间中断和重连，不把旧版故障记录当作新策略验证 |

## 怎样复核下一轮

1. 保留任务开始时间、方案名称和版本、母子机、母机模式、Offboard 切换方式、卸力来源及代码版本。记录飞手实际操作，尤其是模式退出、人工接管、Kill 和上锁。
2. 先查摘要的 `transitions`、`last_phase`、`takeover_reason`、`exit_reason` 和 `exit_feedback`。对照 [CSV 字段说明](V1_RELATIVE_FLIGHT_CSV.md) 检查 `final_arrival_reason`、`vision_phase`、`xyz_status`、`unload_source`、`unload_phase`、`unload_command`、`unload_displacement_m`。用状态和时间戳对齐，摘要与 CSV 的相对时间起点可能不同。
3. 分别记录软件到达、视觉实际激活、误差是否收敛、人工认可、机械承重和退出结果。原始日志在本机滚动保留五次，重要证据应另行本地备份。本文只保存核对结论。

---

## 截至 2026-12-19 的原始验证记录

> 下文各节保留早期命令行、TUI 和单机试验的复现条件。“当前”“未实飞”等表述以当时的版本为准。早期设备编号、地址、参数、权限和手动推进方式不适用于当前 WebUI。历史命令可能与真实设备通信，交接和离线检查期间不要执行。

当时分支为 `feature/v1-dual-visual-yaw`，功能基线为 [6ecf5e0](https://github.com/Li-Yuhang7683/multi_uav/commit/6ecf5e01d13527bf581d5b53c23a257e48d6b6fc)。当时的证据来自终端输出、操作者现场反馈与 Git 提交。两轮单机视觉实飞没有附带完整 CSV 和 PX4 ULog，以下数值以终端采样为准。

## 1. 已验证能力与边界（截至 2026-12-19）

| 能力 | 证据级别 | 结论 |
| --- | --- | --- |
| 单机场景下飞至绝对 XYZ + 指定 WORLD_FLU Yaw | 实飞日志（集成视觉任务的前半段） | 可到达指定位置，日志约 7 mm 末端误差 |
| 母机落地、子机飞行的相对导航 | 实飞日志及操作者现场确认 | 0.5 m 和 2 m 水平相对目标通过；2 m 试验末端误差 4 mm |
| TUI 固定终端交互 | 实飞日志 | N + Enter 人工确认下一阶段，Q 停止外部设定点发送，人工 RC 接管 |
| 连续两点直线参考导航（取代 5 cm 逐点形式） | 实飞日志 | 0.5 m、2 m 两次地面母机试验完成 |
| 双机空中相对导航 | 实飞日志及操作者现场判断 | 完整运行至 DESCEND 的 HOLD，人工接管正常；末端 87 mm，软件仍为 Within tolerance: NO |
| 外部视觉 SSE、航向符号及丢标恢复 | 真实硬件地面验证 | 约 100 Hz 数据、Tag 有效/无效/恢复、计算符号确认、零位置指令 |
| 单机指定绝对点后的视觉 Yaw 闭环 | 两次实飞日志 | ±5° 首轮方向验证；±15° 次轮误差进入死区、反向修正通过 |
| 双机同时飞行期间最终相对点后的视觉 Yaw | **仅软件集成与离线验证** | 尚未执行该版双机地面检查，不属于已实飞项 |
| WebUI 直接下发实飞任务、在线增改航点、视觉 XYZ 闭环 | 未实飞 | 后续开发；本记录不提供未验证执行指令 |

项目目标是室内动捕和室外 RTK 共用导航核心；本记录的实飞证据来自室内动捕场景，不外推为室外 RTK 飞行验收。

## 2. 环境、硬件与坐标

### 2.1 运行环境与连接

- 操作者本地仓库：`~/multi_uav`；Conda 环境：`multi-uav`。
- Python + PyMAVLink + UDP 直接连接 PX4，不要求 ROS 2/MAVROS 参与导航程序。
- 已验证的设定点发送频率为 20 Hz（标称间隔 50 ms）；不是动捕输入频率。
- 当前配置入口：`config/vehicles.json`，坐标标定：`config/transforms.json`。
- 角色约定：母机 `body_5`，子机 `body_4`。实际母机模式为人工 Position 或明确的落地未解锁参考；仅向子机发送位置设定点。

| 设备 | 早期 `140adc72` IP | `c1a5c45` 起记录的 IP | 系统 ID / 本地接收端口 |
| --- | --- | --- | --- |
| 地面电脑 | 192.168.31.66 | 192.168.32.10 | 源系统 ID 245 |
| body_4 | 192.168.31.28 | 192.168.32.28 | 4 / 14551 |
| body_5 | 192.168.31.42 | 192.168.32.41 | 5 / 14552 |
| 视觉板卡 | — | 192.168.32.100:5001 | 视觉 SSE HTTP |

两架飞控的远端 UDP 端口均为 14550，目标组件 ID 1。上表为各历史提交配置核对值，不代表现场地址永久不变。不要把早期 31 网段配置直接用于当前 32 网段。2026-12-18 日志记录 body_4 与 body_5 在 32 网段 ping 各 5/5 成功。

```bash
conda activate multi-uav
cd ~/multi_uav
git branch --show-current
git log -1 --oneline
git status --short
cat config/vehicles.json
ip -4 addr
# 以下地址仅适用于上表已核对的 32 网段：
ping -c 5 -W 1 192.168.32.28
ping -c 5 -W 1 192.168.32.41
```

### 2.2 坐标与任务定义

统一采用 WORLD_FLU（右手、Z 向上）。母机坐标下相对水平偏移为 forward / left，高度为相对母机的 up。相对目标的世界位置由母机实时位置与航向变换得到；不把母机高度写死。

- `ALIGN_YAW`：保持子机 Offboard 接管位置，对齐指定相对航向。
- `ASCEND`：保持接管 XY，升至当前母机高度 + upper-height。
- `TRANSIT`：向母机实时相对 XY 目标导航，保持相对上升高度。
- `DESCEND`：保持相对 XY，下降至母机实时高度 + lower-height。
- 后续相对航点（软件支持）：以母机实时位姿为参考。历史真机试验限于上述四阶段；未验证任意多航点实飞。
- 每个阶段实测到达后由操作者确认下一阶段；最后保持目标。旧版用 line console 输入 next，TUI 版使用 N + Enter。

原5 cm短点形式的后续版本改为连续的两点参考轨迹：每个发送周期根据当前母机位姿生成实时目的地，按速度/航向速率限制更新参考值，阶段到达仍以反馈判定。不是一次性把远距离目标直接发送后等待。

## 3. 版本索引与保存点

| 源码 Commit | 功能与证据 | 保存点/备注 |
| --- | --- | --- |
| [140adc7](https://github.com/Li-Yuhang7683/multi_uav/commit/140adc72d20fa23a8ccc6c3e80809f48f8068d8f) | 早期 ground-leader first-flight entry，5 cm 短点 | `feature/v1-simple-relative-navigation` 历史实飞基线；操作者确认通过，现有摘录不包含当时完整成功结束记录 |
| [c1a5c45](https://github.com/Li-Yuhang7683/multi_uav/commit/c1a5c45cbff95618bdc9d40846969ab1db1239de) | TUI + ground-leader 试验 | 已核对 Tag `V1.0-interactive-console-ground-leader` 指向此提交 |
| [fcfa400](https://github.com/Li-Yuhang7683/multi_uav/commit/fcfa400bbbb5f4f243f69b1d979b32f45532da68) | 连续直线相对导航 | 0.5 m、2 m ground-leader 实飞日志通过 |
| [c7699db](https://github.com/Li-Yuhang7683/multi_uav/commit/c7699db6470bba5360e0100064dbc0e2e9421fb6) | 窄范围 airborne-leader relative trial | 实际双机空中运行至最终 HOLD；87 mm 末端误差需保留说明 |
| [0320987](https://github.com/Li-Yuhang7683/multi_uav/commit/032098776e73eb26d42838bbde9fc6db323d93df) | 单机视觉 Yaw 地面恢复候选版 | 真实 Tag 丢标/恢复地面验证通过 |
| [0ede8de](https://github.com/Li-Yuhang7683/multi_uav/commit/0ede8deb05d531ecf6a19af90e4e5cff861313a5) | 单机到指定绝对航点后视觉 Yaw 闭环 | 两次视觉闭环实飞；已核对 `baseline/v1-single-visual-yaw-flight` 指向此提交 |
| [6ecf5e0](https://github.com/Li-Yuhang7683/multi_uav/commit/6ecf5e01d13527bf581d5b53c23a257e48d6b6fc) | 双机相对最终点视觉 Yaw 集成 | `feature/v1-dual-visual-yaw` 功能代码基线，GitHub Offline regression 与 WebUI offline build 均成功；尚未实飞 |

早期 `test/body4-yaw-tolerance` 是独立实验分支，其中网络配置和单机航向到达判定调整为独立提交，后者没有合并到相对/视觉开发主线。不要把该分支的 15° 航向到达容差、15°/s 到达角速度门限，与视觉控制的 ±15° 累计修正限幅混为一谈。

## 4. 运行约定（复现历史记录）

以下是对应版本的历史运行参数，完整可辨识的命令按原样整理；终端粘贴被截断的早期命令按可见参数、当时的启动配置与固定提交的 CLI 定义还原并注明。**不要在未经检查的新现场或其他版本直接执行历史飞行命令。**

每次在两架设备安全停机、非飞行状态下，先确认工作树干净、选择对应版本、核实 IP、飞机身份、实际标定及母/子安装关系，完成该设备地面检查，确认状态稳定和人工接管能力。不同版本不要混用参数；固定 Commit 的校验可防止误将历史命令用在未验证版本。仅为查看旧源码时可以在单独工作树检出 Commit；不要强制覆盖本地修改。

- 地面检查需保持飞机未解锁，输出零位置设定点。
- `--heading-confirmed`、`--site-confirmed`、`--vision-recovery-confirmed` 是操作者对实际前提的确认，不是可随意填写的开锁选项。
- 实飞时等待 Position 手动悬停及程序提示，才由人工切换 Offboard。退出前先正常用遥控器接管。直接停止 Offboard 设定点流可能触发 PX4 配置的失联保护，参考 [PX4 Offboard 官方文档](https://docs.px4.io/main/en/flight_modes/offboard)。
- 不取消原有状态、数据有效性、估计器重置、执行限制；新的相对导航无软件 XYZ 电子围栏，物理区域与机体旋转/路径间隙由现场操作者确认。单机绝对导航继承原有边界检查。
- 在启动/地面阶段发生 EKF reset 或 transform invalidation 时先保持未解锁，检查动捕、等待状态稳定，重新完成地面检查；不是修改航向修正符号或跳过保护。

## 5. 双机相对导航：历史实飞指令与结果

### 5.1 早期：地面母机 + 空中子机，5 cm 短 waypoint

版本：[140adc7](https://github.com/Li-Yuhang7683/multi_uav/commit/140adc72d20fa23a8ccc6c3e80809f48f8068d8f)；旧网络配置见 §2。

历史试飞命令（根据最初完整输入整理）：

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "140adc72d20fa23a8ccc6c3e80809f48f8068d8f"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_relative_target.py \
    --leader body_5 \
    --follower body_4 \
    --leader-on-ground \
    --upper-height 1.3 \
    --first-xy 0.5 0 \
    --lower-height 0.5 \
    --yaw-deg 90 \
    --speed 0.3 \
    --yaw-rate 20 \
    --tolerance 0.05 0.03 5 \
    --feedback-age-ms 200 \
    --heading-confirmed \
    --flight-test
)
```

证据边界：操作者明确反馈该阶段测试通过并要求保留基线、改善 next 交互；可见的早期试跑日志还出现 Position hover timeout、YAW_STALE、POSITION_STALE、OFFBOARD_MODE_TIMEOUT。因此不编造该版成功末端误差或完整成功日志；后续 TUI 版有可复核的成功终端记录。这里的 `next` 输入也正是升级控制台的原因。

### 5.2 TUI：地面母机 + 空中子机，0.5 m

版本：[c1a5c45](https://github.com/Li-Yuhang7683/multi_uav/commit/c1a5c45cbff95618bdc9d40846969ab1db1239de)，保存 Tag：`V1.0-interactive-console-ground-leader`。

运行前地面检查（该版有成功终端记录）：

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "c1a5c45cbff95618bdc9d40846969ab1db1239de"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_relative_target.py \
    --leader body_5 \
    --follower body_4 \
    --leader-on-ground \
    --upper-height 1.3 \
    --first-xy 0.5 0 \
    --lower-height 0.5 \
    --yaw-deg 90 \
    --speed 0.3 \
    --yaw-rate 20 \
    --tolerance 0.05 0.03 5 \
    --feedback-age-ms 200 \
    --check-ground
)
```

检查成功时输出 `[PASS] Actual ground poses and illustrative endpoints; no flight commands`，两机 position targets sent 均为 0。该版一次初始检查曾出现 body_5 水平/垂直位置及速度无效，重新检查后通过。

历史实飞命令（粘贴行部分被截断，按已确认参数与该版本 CLI 还原；该版没有 `--site-confirmed`）：

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "c1a5c45cbff95618bdc9d40846969ab1db1239de"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_relative_target.py \
    --leader body_5 \
    --follower body_4 \
    --leader-on-ground \
    --upper-height 1.3 \
    --first-xy 0.5 0 \
    --lower-height 0.5 \
    --yaw-deg 90 \
    --speed 0.3 \
    --yaw-rate 20 \
    --tolerance 0.05 0.03 5 \
    --feedback-age-ms 200 \
    --heading-confirmed \
    --console tui \
    --flight-test
)
```

| 实测项 | 结果 |
| --- | --- |
| Final phase/stage | HOLD / DESCEND |
| Within tolerance | YES |
| Follower XYZ (m) | (-1.005, -1.627, 0.505) |
| Destination (m) | (-1.002, -1.623, 0.493) |
| Point error | 0.013 m |
| Short points | 850 |
| TX count / 最大间隔 | 2006 / 51.2 ms |
| 退出 | OPERATOR_STOP，位置发送停止 |

结论：固定 TUI 已实际使用，最终到达和人工结束可复核。保留为交互基线。

### 5.3 连续直线导航：地面母机 + 空中子机，0.5 m 与 2 m

版本：[fcfa400](https://github.com/Li-Yuhang7683/multi_uav/commit/fcfa400bbbb5f4f243f69b1d979b32f45532da68)。

该版本不再采用 5 cm 短点逐个到达逻辑，保留人工确认阶段；物理区域由操作者管理。先用相应距离进行只读地面检查，例：2 m。

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "fcfa400bbbb5f4f243f69b1d979b32f45532da68"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_relative_target.py \
    --leader body_5 \
    --follower body_4 \
    --leader-on-ground \
    --upper-height 1.3 \
    --first-xy 2.0 0 \
    --lower-height 0.5 \
    --yaw-deg 90 \
    --speed 0.3 \
    --yaw-rate 20 \
    --tolerance 0.05 0.03 5 \
    --feedback-age-ms 200 \
    --check-ground
)
```

0.5 m 实飞（该次复制的输入末尾不完整，按当时任务、版本 CLI 和后续同版完整命令还原）：

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "fcfa400bbbb5f4f243f69b1d979b32f45532da68"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_relative_target.py \
    --leader body_5 \
    --follower body_4 \
    --leader-on-ground \
    --upper-height 1.3 \
    --first-xy 0.5 0 \
    --lower-height 0.5 \
    --yaw-deg 90 \
    --speed 0.3 \
    --yaw-rate 20 \
    --tolerance 0.05 0.03 5 \
    --feedback-age-ms 200 \
    --heading-confirmed \
    --site-confirmed \
    --console tui \
    --flight-test
)
```

2 m 实飞（来自完整成功终端命令）：

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "fcfa400bbbb5f4f243f69b1d979b32f45532da68"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_relative_target.py \
    --leader body_5 \
    --follower body_4 \
    --leader-on-ground \
    --upper-height 1.3 \
    --first-xy 2.0 0 \
    --lower-height 0.5 \
    --yaw-deg 90 \
    --speed 0.3 \
    --yaw-rate 20 \
    --tolerance 0.05 0.03 5 \
    --feedback-age-ms 200 \
    --heading-confirmed \
    --site-confirmed \
    --console tui \
    --flight-test
)
```

| 实测项 | 0.5 m 试验 | 2 m 试验 |
| --- | --- | --- |
| Final phase/stage | HOLD / DESCEND | HOLD / DESCEND |
| Within tolerance | YES | YES |
| Follower XYZ (m) | (-1.288, -2.713, 0.518) | (-1.389, -1.202, 0.505) |
| Destination / Reference (m) | (-1.285, -2.703, 0.511) | (-1.391, -1.206, 0.504) |
| Target / tracking error | 0.012 m / 0.012 m | **0.004 m / 0.004 m** |
| TX count | 750 | 515 |
| 最大 TX gap | 51.3 ms | 51.2 ms |
| Session result | OPERATOR_STOP | OPERATOR_STOP |

2 m 试验结束时操作者明确回复“测试通过”。上述误差为最终 TUI 采样，不是整段飞行 RMS 或最大误差；不能单凭最终点误差评价全过程跟踪精度。

### 5.4 双机均在空中：母机人工 Position，子机 Offboard

版本：[c7699db](https://github.com/Li-Yuhang7683/multi_uav/commit/c7699db6470bba5360e0100064dbc0e2e9421fb6)。

该版固定窄范围实飞任务：body_5 → body_4，upper-height 1.3 m、相对 XY (2, 0) m、lower-height 0.5 m、相对 Yaw 90°。母机实际高度由操作者控制，不能写成固定 1 m。

对应的只读地面检查命令（历史 CLI 可用，列为复现前检查；不要误认为此条命令在该次终端记录中已经执行）：

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "c7699db6470bba5360e0100064dbc0e2e9421fb6"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_relative_target.py \
    --leader body_5 \
    --follower body_4 \
    --upper-height 1.3 \
    --first-xy 2.0 0 \
    --lower-height 0.5 \
    --yaw-deg 90 \
    --feedback-age-ms 200 \
    --check-ground
)
```

历史完整实飞命令（两架飞机先上电未解锁，按提示人工建立准备状态；实际飞行过程由操作者负责）：

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "c7699db6470bba5360e0100064dbc0e2e9421fb6"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_relative_target.py \
    --leader body_5 \
    --follower body_4 \
    --upper-height 1.3 \
    --first-xy 2.0 0 \
    --lower-height 0.5 \
    --yaw-deg 90 \
    --speed 0.3 \
    --yaw-rate 20 \
    --tolerance 0.05 0.03 5 \
    --feedback-age-ms 200 \
    --heading-confirmed \
    --site-confirmed \
    --console tui \
    --airborne-flight-test
)
```

| 实测项 | 结果 |
| --- | --- |
| Final phase/stage | HOLD / DESCEND |
| Within tolerance | **NO** |
| Follower XYZ (m) | (-1.544, -0.976, 0.421) |
| Destination / Reference (m) | (-1.535, -0.950, 0.503) |
| Target / tracking error | 0.087 m / 0.087 m |
| Z 偏差（由屏幕坐标计算） | -0.082 m |
| TX count / 最大 TX gap | 1873 / 51.3 ms |
| Session result | MODE_EXIT，正常退出 |

第一次尝试过早切换 Offboard，记录 `UNEXPECTED_OFFBOARD` 并停止；再次按提示操作后执行至本表所示末端状态。操作者对 87 mm 误差现场表示认可，并确认该阶段完成。

**结论及限制：** 双机空中相对导航及人工接管已获得实飞证据；该次最终状态没有满足 XY 0.05 m、Z 0.03 m、Yaw 5° 的软件到达条件，不能称为严格的精确到达验收。末端 TUI 没有单独列出母机实际高度，不能由子机世界目标 Z 推定母机那一刻的实际飞行高度。空气扰动条件下最终精确到达与后续视觉自动触发仍应单独关注。

## 6. 外部视觉 Yaw：真实硬件接口、方向与地面验证

### 6.1 实际系统接入

- 视觉相机位于母机；Tag 刚性固定在子机中心正下方。单机试验使用静止的视觉母机（不参与 MAVLink 控制）；之后操作者确认双机集成的视觉母机指定为 body_5，实际安装后的双机视觉地面检查未执行。
- 只读 SSE：`GET http://192.168.32.100:5001/api/arm/target/stream`，事件名 `target`。板卡局域网实测约 100 Hz（3 秒 298 条数据的通信测试）。
- 关键字段：`frame_id`、`stamp_ns`（板卡单调时钟）、`tag_id`、`valid`、`tag_xyz_mm`、`arm_yaw_deg`、`aircraft_yaw_deg`、`yaw_error_deg`、`yaw_ok`。
- Tag 坐标为相机 OpenCV 系：X 向右、Y 向下、Z 向光轴前方，mm；此阶段不将视觉 XYZ 转成飞行位置控制。
- 角度误差是板卡机头 yaw − 机械臂 yaw，已包含板卡当前 -90° 安装补偿；不能再次重复补偿。
- 数据龄期使用客户端单调接收时间，不直接将板卡 stamp_ns 与地面电脑时钟相减。丢标/无效/过期后不使用旧帧。

### 6.2 航向方向实测

先后两组三角度读数（两机未解锁，母机及机械臂静止）：

| 读数 | 旋转前 | 旋转后 | 最短有符号变化 |
| --- | --- | --- | --- |
| WORLD_FLU | -95° | 163° | -102° |
| PX4 | 95° | 197° | +102° |
| 视觉误差 | -93° | 9° | +102° |

该组数据支持当前安装条件下视觉误差相对 WORLD_FLU 的符号参数 `--vision-sign -1`。程序先以统一 WORLD_FLU 航向计算，再经已标定 WORLD→PX4 转换得到指令；角度统一 wrap，避免 ±180° 跨界错误。

视觉修正是外层航向目标调整，并非修改 EKF 航向估计或校准磁罗盘，也不是直接操纵机体姿态角速度。已验证控制器按滤波后的视觉误差、增益、死区和发送周期积累修正，限制修正速率与累计量。当前符号 -1 时，正视觉误差对应 WORLD_FLU 目标增大；负误差使目标减小。实际 PX4 指令方向由转换决定。

### 6.3 真实有效 Tag → 丢标 → 恢复地面检查

版本：[0320987](https://github.com/Li-Yuhang7683/multi_uav/commit/032098776e73eb26d42838bbde9fc6db323d93df)（后续 [0ede8de](https://github.com/Li-Yuhang7683/multi_uav/commit/0ede8deb05d531ecf6a19af90e4e5cff861313a5) 仍保留该入口）。

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "032098776e73eb26d42838bbde9fc6db323d93df"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_visual_yaw.py \
    --check-ground
)
```

历史成功摘要：

```text
[PASS] World transform activated
[ACTION] Keep body_4 disarmed. Show Tag, obscure it, then show it again.
[PASS] Real valid vision sample; now obscure the Tag
[PASS] Board invalid target; correction frozen; show Tag again
[PASS] Fresh recovery primed without catch-up
[PASS] Ground recovery; position targets sent: 0
[STOP] Position transmission stopped
Position targets sent: 0
```

本地真实地面验证先出现过未上电或 `Flight feedback or interval ACK unavailable`，后续正常上电、数据准备完成时通过。丢标情况下修正量冻结，恢复时无补积分；此检查不会发送位置目标。地面计算恢复能力与实时飞行中丢标后提示人工接管的流程应区分：飞行候选不因重获 Tag 自动恢复控制。

## 7. 单机绝对目标到达后视觉 Yaw 实飞

### 7.1 固定源码与任务

版本：[0ede8de](https://github.com/Li-Yuhang7683/multi_uav/commit/0ede8deb05d531ecf6a19af90e4e5cff861313a5)，保留分支 `baseline/v1-single-visual-yaw-flight`（已核对），两个实飞试验共用源码，仅改变最大累计修正量。
入口：`scripts/run_uav_target_visual_yaw.py`。

| 初始目标（WORLD_FLU） | 数值 |
| --- | --- |
| X | 1.4031 m |
| Y | -0.50616 m |
| Z | 0.52816 m |
| Yaw | 162° |
| 对应 PX4 目标 | (1.4031, 0.50616, -0.52816) m；航向 198°（等价 -162°） |

注意：更早历史地面测试曾使用 Z=0.57816 m，本记录的两次视觉实飞实际命令均为 **0.52816 m**。

任务为人工 Position 起飞悬停 → 人工 Offboard → 原有航向对齐与绝对点导航 → 实测到达 → 保持指定 XYZ → 视觉 Yaw 激活。在未到达阶段不修正；到达后仅使用新鲜同 ID 视觉帧。视觉母机静止，无母机 MAVLink 控制。原 20 Hz setpoint streamer 持续复用。

地面检查：

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "0ede8deb05d531ecf6a19af90e4e5cff861313a5"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_target_visual_yaw.py \
    --vehicle body_4 \
    --x 1.4031 \
    --y -0.50616 \
    --z 0.52816 \
    --yaw-deg 162 \
    --check-ground
)
```

操作者确认该版地面检查通过；此入口的 `--check-ground` 验证绝对目标和飞控地面状态，不启动 SSE。§6.3 是另一个真实视觉恢复地面检查入口。

### 7.2 首次视觉实飞：累计限幅 ±5°

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "0ede8deb05d531ecf6a19af90e4e5cff861313a5"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_target_visual_yaw.py \
    --vehicle body_4 \
    --x 1.4031 \
    --y -0.50616 \
    --z 0.52816 \
    --yaw-deg 162 \
    --tag-id 0 \
    --vision-sign -1 \
    --gain-per-s 0.3 \
    --filter-tau-s 0.25 \
    --deadband-deg 0.5 \
    --max-yaw-rate-deg-s 2 \
    --max-offset-deg 5 \
    --duration-s 15 \
    --heading-confirmed \
    --site-confirmed \
    --vision-recovery-confirmed \
    --log "/tmp/body4-visual-yaw-$(date +%Y%m%d-%H%M%S).csv" \
    --flight-test
)
```

该任务首次启动时 EKF reset 4→5→7→10，在 WORLD transform 激活后重置而中止（`World transform lost after activation`），没有进入导航。后续保持未解锁并重新检查，实飞成功进入视觉阶段。

终端关键证据：

```text
[PASS] Target reached
[LOCKED XYZ] (1.4031, -0.50616, 0.52816)
[PHASE] WAIT_VISUAL_TARGET; fresh post-arrival Tag required
Yaw actual: 161.82 Yaw target: 162.0 Vision error: 9.17 TX: 353
[PHASE] VISUAL_YAW
...
Yaw actual: 167.12 Yaw target: 167.0 Vision error: 3.09 TX: 410
...
Yaw actual: 167.96 Yaw target: 167.0 Vision error: 0.99 TX: 565
...
[PHASE] TAKEOVER_HOLD TRIAL_DURATION_TAKEOVER
[ACTION] Switch RC back to Position now
[STOP] Visual target stage: MODE_EXIT {'running': False, 'failed': False, 'reason': 'STOPPED', 'sent_count': 711, 'max_gap_ms': 56.641433}
Session result: VISUAL_TRIAL_MODE_EXIT
[STOP] Position transmission stopped
```

初始视觉误差 9.17°，目标航向三秒左右达到 167°（+5° 限幅），闭环阶段最小采样绝对误差 0.99°；后续误差回升。最大 TX gap 56.641433 ms，共发送 711（含导航阶段）。确认修正方向、实际响应与到达后启用机制；未完全收敛，不能据此宣布视觉误差稳定为零。

### 7.3 第二次视觉实飞：累计限幅 ±15°（建议留作已实飞参数基线）

```bash
(
set -euo pipefail
test "$(git rev-parse HEAD)" = "0ede8deb05d531ecf6a19af90e4e5cff861313a5"
test -z "$(git status --porcelain)"

PYTHONPATH=. python -u scripts/run_uav_target_visual_yaw.py \
    --vehicle body_4 \
    --x 1.4031 \
    --y -0.50616 \
    --z 0.52816 \
    --yaw-deg 162 \
    --tag-id 0 \
    --vision-sign -1 \
    --gain-per-s 0.3 \
    --filter-tau-s 0.25 \
    --deadband-deg 0.5 \
    --max-yaw-rate-deg-s 2 \
    --max-offset-deg 15 \
    --duration-s 15 \
    --heading-confirmed \
    --site-confirmed \
    --vision-recovery-confirmed \
    --log "/tmp/body4-visual-yaw-$(date +%Y%m%d-%H%M%S).csv" \
    --flight-test
)
```

两次试飞仅改变 `--max-offset-deg`（5→15）。没有改变增益、速率、持续时间、原单机到达判定或 Git 版本。

| 控制参数 | 第二次实飞 |
| --- | --- |
| tag_id | 0 |
| vision-sign | -1 |
| gain-per-s | 0.3 s⁻¹ |
| filter-tau-s | 0.25 s |
| deadband-deg | 0.5° |
| max-yaw-rate-deg-s | 2°/s |
| max-offset-deg | 15°（相对名义目标的累计修正量） |
| max-age-ms | 200（视觉入口参数定义） |
| duration-s | 15 s |
| setpoint | 20 Hz |

第二次终端关键证据：

```text
[PASS] Target reached
[LOCKED XYZ] (1.4031, -0.50616, 0.52816)
[PHASE] WAIT_VISUAL_TARGET; fresh post-arrival Tag required
Yaw actual: 162.26 Yaw target: 162.0 Vision error: 7.04 TX: 427
[PHASE] VISUAL_YAW
...
Yaw actual: 170.22 Yaw target: 170.48 Vision error: 0.16 TX: 620
Yaw actual: 169.98 Yaw target: 170.48 Vision error: 0.38 TX: 639
Yaw actual: 170.14 Yaw target: 170.48 Vision error: 0.11 TX: 659
Yaw actual: 170.45 Yaw target: 170.48 Vision error: -0.47 TX: 678
Yaw actual: 170.52 Yaw target: 170.3 Vision error: -0.86 TX: 697
[PHASE] TAKEOVER_HOLD TRIAL_DURATION_TAKEOVER
[ACTION] Switch RC back to Position now
Yaw actual: 170.76 Yaw target: 170.07 Vision error: -1.13 TX: 717
...
[STOP] Visual target stage: MODE_EXIT {'running': False, 'failed': False, 'reason': 'STOPPED', 'sent_count': 863, 'max_gap_ms': 56.392568}
Session result: VISUAL_TRIAL_MODE_EXIT
[STOP] Position transmission stopped
```

### 7.4 两轮实飞数据对照

| 指标 | ±5° 第一轮 | ±15° 第二轮 |
| --- | ---: | ---: |
| 导航末端日志位置误差 | 0.007 m | 0.007 m |
| 初始 WORLD 实际航向 | 161.82° | 162.26° |
| 名义 WORLD 目标 | 162° | 162° |
| 初始视觉误差 | +9.17° | +7.04° |
| 最大采样目标修正量 | +5.00° | +8.48° |
| 闭环阶段最小采样绝对视觉误差 | 0.99° | **0.11°** |
| 最大采样绝对误差降幅 | 约 89.2% | 约 98.4% |
| 累计限幅饱和 | 是 | 否 |
| 是否观察到 ±0.5° 死区 | 否 | 是（4 次连续约 1 Hz 终端采样） |
| 观测到误差变负后目标反向修正 | 不充分 | 是（170.48°→170.30°→170.07°） |
| TAKEOVER_HOLD 阶段最小采样绝对误差 | 未用于判定 | 0.07°；不算闭环最小值 |
| 最大 TX gap | 56.641433 ms | 56.392568 ms |
| TX count（含前置导航） | 711 | 863 |
| 退出 | VISUAL_TRIAL_MODE_EXIT | VISUAL_TRIAL_MODE_EXIT |

表中的数值来自终端约 1 Hz 采样点；最小值、相对降幅与死区采样不能代表全频率最小值、连续驻留时间、均值、RMS 或稳定性证明。第二次记录证明实际飞行时视觉误差进死区、变号后反向调节以及人工接管正常；尚未验证长时间抗风扰能力。视觉阶段发送 XYZ 保持目标值已通过 `LOCKED XYZ` 记录，飞行中实际 XYZ 的保持精度需由原始 CSV 分析，不能仅用到达前的 7 mm 指标代替。

CSV 默认记录到实飞命令指定的 `/tmp/body4-visual-yaw-YYYYMMDD-HHMMSS.csv`；每个文件独立创建。复盘前将文件保存至正式试验归档位置（不依赖 /tmp 持久保存），记录对应 Commit、参数、现场安装和 PX4 ULog 标识。可用以下只读命令在当时的地面电脑上检查文件：

```bash
ls -lt /tmp/body4-visual-yaw-*.csv | head -5
```

## 8. 代码定位与交接建议

| 模块/文件 | 作用 |
| --- | --- |
| `scripts/run_uav_relative_target.py` | 双机相对导航入口，准备两机反馈、人工阶段确认与子机发送 |
| `controller/relative_navigator.py` | 实际相对导航、阶段到达、实时参考及发送调度 |
| `formation/relative_preview.py` | 母机实时位姿与相对目标坐标计算 |
| `formation/relative_sequence.py` | 阶段顺序和确认状态 |
| `scripts/relative_console.py`、`scripts/relative_tui.py` | line/TUI 交互与状态显示 |
| `scripts/run_uav_target.py` | 原有单机绝对点导航入口 |
| `scripts/run_uav_visual_yaw.py` | 视觉地面恢复检查及独立视觉悬停候选入口；本记录不声称独立悬停实飞通过 |
| `scripts/run_uav_target_visual_yaw.py` | 已实飞的绝对点到达后视觉航向入口 |
| `controller/target_session.py`、`controller/visual_yaw_at_target.py` | 到达后视觉接管和单机视觉阶段 |
| `vision/read_only_receiver.py`、`vision/target_stream.py` | SSE 订阅、新鲜度与失效检测 |
| `vision/yaw_alignment_preview.py` | 滤波、积分修正、死区、速率及偏移限幅 |
| `state/yaw_state.py` | 航向归一化与 WORLD / PX4 变换 |
| `controller/setpoint_streamer.py` | 20 Hz 设定点调度 |
| `controller/relative_visual_yaw.py` | 新版双机最终点视觉修正模块；尚未真实飞行 |
| `scripts/run_offline_regression.py` | 受控的离线回归入口，不等同实飞验收 |

相关文档：[V1_PROJECT_HANDOVER.md](V1_PROJECT_HANDOVER.md)、[V1_SIMPLE_RELATIVE_NAVIGATION.md](V1_SIMPLE_RELATIVE_NAVIGATION.md)、[WebUI README](../web/README.md)。与本记录发生历史目标冲突时，利用具体固定 Commit、原始终端或飞行日志核对，不从旧路线图推定当前功能已完成。

## 9. 2026-12-19 的暂停点和原验证计划

源码基线 [6ecf5e0](https://github.com/Li-Yuhang7683/multi_uav/commit/6ecf5e01d13527bf581d5b53c23a257e48d6b6fc) 已整合双机实时相对 XYZ 跟踪与最终点自动视觉 Yaw 修正：母机实时航向 + 当前航点相对航向 + 视觉修正量；位置参考算法不由视觉改变。最终点实测达到后自动开始等待新鲜 Tag。追加航点逻辑已在控制器离线验证，但实际 WebUI 实飞入口仍未开放。

以下原计划用于追溯 12 月 19 日的交接状态。当前工作见[最新交接与待办](V1_PROJECT_HANDOVER.md)。

1. 从 `feature/v1-dual-visual-yaw` 拉取最新文档/源码，核对功能源码仍来自 `6ecf5e01d13527bf581d5b53c23a257e48d6b6fc`；文档提交不代表新实飞验收。
2. 两架飞机未解锁，完成双机地面只读检查（下面是计划中的命令，**未执行**）。
3. 使用当前 body_5 实际安装的视觉相机/机械臂与 body_4 Tag，确认真实检测、失效/恢复及航向方向；核实相对目标几何和视场。
4. 地面验证通过后再确定双机视觉联合飞行的实际测试范围、前提、授权和记录。本文故意不提供尚未验证的双机视觉实飞命令。
5. 关注旧版双机空中末端 87 mm 误差与视觉自动启动依赖实测到达之间的关系；先由新一轮实际数据判断，不自行放宽判定或改变控制参数。
6. 后续推进 WebUI 实飞任务接口、实时追加航点与视觉 XYZ 精调；这些是计划，不是已完成的实飞能力。

计划中的双机只读地面检查（在对应功能源码基线及文档修订上执行，不启动 SSE、不发送飞行指令）：

```bash
PYTHONPATH=. python -u scripts/run_uav_relative_target.py \
    --leader body_5 \
    --follower body_4 \
    --upper-height 1.3 \
    --first-xy 2.0 0 \
    --lower-height 0.5 \
    --yaw-deg 90 \
    --feedback-age-ms 200 \
    --visual-yaw \
    --check-ground
```

**2026-12-19 当时的结论**为双机相对导航和单机视觉 Yaw 各有实飞证据。12 月 21 日以后的 WebUI 实机进度见本文开头，后续工作以[当前项目交接](V1_PROJECT_HANDOVER.md)为准。
