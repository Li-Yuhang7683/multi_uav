# V1 WebUI + 视觉航向微调（离线工作台）

开发基线 `c7699db6470bba5360e0100064dbc0e2e9421fb6`。保留原分支与全部实飞机型配置；本分支的 WebUI 没有飞控发送、解锁、切换模式或真实航点执行 API。

## 开启离线工作台

在地面电脑的 `multi-uav` 环境中：

```bash
python -m pip install -r requirements.txt -r web/requirements.txt
cd web/frontend
npm install --no-package-lock
npm run build
cd ../..
python -m uvicorn web.app:app --host 127.0.0.1 --port 8080
```

用浏览器打开 http://localhost:8080 。前端为 Vue 3 / TypeScript，后端 FastAPI。默认不访问视觉板卡或任何真实飞控。页面上的“模拟到达”和“确认下一阶段”只推进演练状态。

## 任务队列

- 任务开始前可配置主从角色、航向、上升/下降高度、第一水平目标、多个相对航点、参考速度和容差。
- 航点始终是主机实时航向 FLU 下的绝对相对偏移（非上一航点增量）。
- 初始四个阶段保持不变。DESCEND 或 Pn 实际到达后可插入、替换下一个未来点；已执行点、正在跟踪点不变。
- 插入可将最终保持变成有下一步的保持，但不会自动执行；后续仍需确认。
- 每次编辑携带当前阶段及版本号，拒绝过期和重复请求。导航核心已实现由控制循环独占处理的可选编辑事件；旧 CLI 不传入此事件，真实 WebUI/UDP 控制桥仍未启用。
- 当前空中试飞入口仍限制四个阶段。分阶段高度容差、实际多航点飞行及 WebUI 到真实 Offboard 的独立验证计划尚未完成。

## 视觉只读观测

先关闭离线服务，确认地面电脑可以访问板卡接口，再选择性开启只读订阅：

```bash
MULTI_UAV_VISION_READ_ONLY=1 python -m uvicorn web.app:app --host 127.0.0.1 --port 8080
```

唯一接口为 `GET http://192.168.32.100:5001/api/arm/target/stream`，只处理名为 `target` 的 SSE 事件。100 Hz 数据由独立线程接收，WebUI 约 5 Hz 刷新最新快照，无高频无界队列。无效、格式异常、乱序、断连或超过本地接收年龄 200 ms 的数据不可用；源时间戳只用于同一连接的顺序判定，不与地面时钟直接相减。该年龄是只读候选值，不代表板卡到地面端到端时延已知。

物理约定（已由用户确认）：

- 相机安装在母机（主机），Tag 刚性固定在子机中心正下方。
- `tag_xyz_mm` 是相机坐标系中的测量值：+X 右、+Y 下、+Z 光轴向前；不是 WORLD_FLU 位置，也不是可直接发送的飞机运动量。
- `yaw_error_deg` 是飞机与机械臂航向差，已含板卡安装补偿，不重复补偿；`yaw_ok` 是板卡门限结果，不是抓取许可。
- 第一版用户指定期望视觉 yaw error = 0°。视觉 XYZ 仍只读；期望 Tag XYZ、相机到母机/世界的变换、Tag 到子机控制参考点变换及抓取净空待标定/确认。

后续拟新增独立 `VISUAL_ALIGN` 阶段：最终相对航点保持后人工确认，校准并核验真实 Tag 位姿、时间、符号和轴向，才开发有界视觉误差修正；失去有效测量绝不沿用上一帧。当前版本没有视觉飞行控制或机械臂抓取控制，不会直接将相机坐标作为 PX4 setpoint。

## 视觉 Yaw 外环演练（合成数据）

- 任务最终航点模拟到达并保持后，显式选择方向 +1/-1，再启动演练。固定最终点名义相对 Yaw 和 XYZ，演练期间禁止航点编辑；退出后恢复原任务草案，候选补偿不会写回航点。
- 使用 20 Hz 的合成时间，每次“模拟 1 秒”生成 20 个不同样本。首次有效样本仅预置滤波和时间状态；之后按实际样本间隔积分。不是实时飞行循环，也不读取实际 SSE 作为计算输入。
- 以 WORLD_FLU 相对航向为候选计算坐标系，方向显式选择，误差零目标，滤波、死区、修正速率上限和累计补偿上限；累计补偿达到边界不隐藏积分累积，零有效误差保持既有补偿。滤波尾部可能短暂保留之前的误差。
- 无效、过期、乱序或未来样本冻结累计补偿并清除滤波；重复样本不再积分；重获有效样本后重新预置，长间隔不补算。演练不声称已验证真实闭环抗风。
- UI 演练参数是示例，不是实飞标定值。航向方向核验工具接受两组人工记录的 WORLD_FLU、PX4、视觉误差角度，按最短角差给出方向建议；过小、相互矛盾、幅度明显不符的数据返回无建议。不自动设置方向，不认为单次转动即完成校验。
- 保留已有 `world_to_local_yaw()`：PX4 本地 Yaw = wrap(本地 X 轴航向偏置 − WORLD yaw)。视觉符号适配发生在 WORLD_FLU 相对误差层，不重复 −90° 安装补偿。当前计算器不输出真实 PX4 指令。
- 地面方向验证后仍需核查真实观测时延、噪声、扰动、航向符号和失效行为，才考虑下一步独立会话桥。

## 真实 SSE 影子计算验证（只读）

在两机未解锁、母机和机械臂静止的情况下，以 `MULTI_UAV_VISION_READ_ONLY=1` 启动 WebUI。确保 Tag 可见，在“真实视觉 Yaw 影子计算”选择期望 Tag ID（示例为 0）、名义相对航向及候选方向，点击启动。方向默认 -1，依据用户实测 WORLD Δ -102° / PX4 Δ +102° / 视觉 Δ +102°；仍保留选择，参数均非实飞标定值。方向核验计算器允许 2° 至 170° 且检查幅度与 WORLD/PX4 相反方向，返回具体不通过原因。

- 一个独立服务器线程按 20 Hz 读取 latest-only SSE 观测，浏览器轮询不负责积分。采用地面接收/计算的单调时钟；板卡 stamp_ns 只用于顺序判定，不用于与地面时钟相减。窗口最大本地接收年龄受 SSE 接收器 200 ms 上限以及影子参数共同约束。
- 启动后等待新的有效样本；同一样本不重复积分。丢标、错误 Tag、过期、断连和跨连接的样本连续性中断，冻结累计补偿并重置滤波时间基准；即使无效消息或 Tag 切换发生在两个计算 tick 之间，也能检测连续性变更。恢复后一帧只预置，不补算失效期间的误差。
- 记录原始视觉误差、方向转换后的误差、滤波误差、补偿及候选相对 Yaw、frame_id、源 stamp_ns、Tag ID、接收年龄、计算状态、tick 数量及最大间隔。CSV 是最近 2400 个 tick 的滚动窗口（20 Hz 时约 120 s），停止计算后可导出；新会话清空上次记录。
- 手动改变子机朝向可观测补偿方向，遮挡 Tag 可观测冻结与恢复。由于没有任何执行输出，真实误差不会由本程序自动归零；持续非零误差可能使候选补偿达到限幅，这不代表真实闭环稳定性。停止计算保留记录，重新启动计算清零补偿。
- 影子计算不修改计划、航点、XYZ，不连接 PX4，不产生飞控指令，与合成演练相互独立。实际导航会话仍未接入。

## 已知范围

- 此 WebUI 为离线任务工作台，视觉可以接入真实只读 SSE，但任务状态为演练，不展示真实飞行状态。
- 主从切换、三维/Rerun 视图、保存到实际任务配置、实时飞行会话桥、权限和日志记录后续逐项实现。
- 飞行控制循环未来仍由 Python navigator 独立运行，HTTP/前端轮询不负责发送频率。

## 单机 body_4 视觉航向悬停候选（独立 CLI，非 WebUI 飞控）

母机是另一架固定不飞行的设备，脚本只打开 body_4 的 MAVLink 端点。视觉 SSE 仅用于 Yaw，方向候选 -1；XYZ 保持 WORLD_FLU。使用原有单机飞行准备、飞控状态、已验证的单机目标边界及原有坐标变换，不修改多机导航或 PX4 参数。无自动解锁、自动起飞、自动换模式或机械臂控制。

默认不打开 UDP/SSE。无桨、两机未解锁且相机固定时执行：

```bash
PYTHONPATH=. python -u scripts/run_uav_visual_yaw.py --check-ground
```

先有有效 Tag、遮挡使板卡返回 INVALID_TARGET、重新出现，核验冻结及首帧不补算；此入口不发送位置目标。首次飞行候选另要求交互终端、明确的手动方向/场地/恢复确认、显式参数及新建日志路径，未经地面恢复验证不进入。旧的单机接管稳定悬停条件及原有已验证单机范围保持不变。候选参数范围不超过此前影子计算验证包络，但尚非真实飞行增益标定。

程序在人工 Position 悬停后预发送测得的参考，收到 Offboard 模式反馈时，在连续性误差限制内锁定最新测得 XYZ 和名义绝对 WORLD_FLU yaw（不是与不飞行母机的相对航向）。之后 XYZ 不再变化，复用原有 20 Hz scheduler 与 world_to_local_yaw。模式退出、估计器 reset、状态失效、发送失败结束发送；Tag 失效/中断、位置跟踪偏差过大或试验到时，第一版冻结最后发送的航向并立即提示人工 Position 接管，视觉恢复不自动重新启用。保留限定的人工接管等待时间，既有 PX4 native Offboard-loss 配置不变。所用阈值是新增候选试验限制，非实飞认证。自动化测试只使用合成样本与假 sender。

### Absolute body_4 target followed by visual yaw

`scripts/run_uav_target_visual_yaw.py` is a separate opt-in candidate.
Its required arguments are `--vehicle body_4 --x ... --y ... --z ... --yaw-deg ...`
(WORLD_FLU). With no mode flag it runs the original offline target preview;
`--check-ground` runs the original disarmed absolute-target check, with no SSE
connection or position command. Real visual validity/loss/recovery is checked
separately using `scripts/run_uav_visual_yaw.py --check-ground`.

The real-flight gate is the same explicit `--flight-test` confirmation and
bounded visual parameter/log contract as the independent visual-hover candidate.
Keep the mother aircraft stationary; only body_4 MAVLink is connected.
The original manual Position hover / Offboard handover, yaw alignment,
smooth XYZ trajectory and measured dwell/arrival checks are unchanged.
After measured arrival the **same** 20 Hz streamer holds the exact specified
XYZ; the nominal yaw is the specified WORLD_FLU yaw. Only fresh matching
post-arrival visual observations may change yaw. The first observation primes
the filter, not the correction. Loss of vision after activation, 10 s waiting
without a valid Tag, excessive hold deviation, or trial duration completion
latches the last command and prompts RC takeover. It cannot auto-resume.
Use the CSV to compare measured WORLD/PX4 yaw, commanded WORLD yaw and visual
error. This candidate is not yet flight-validated.

### Relative final waypoint followed by visual yaw

The original `scripts/run_uav_relative_target.py` keeps the same behavior unless
`--visual-yaw` is supplied. The new candidate is limited to the confirmed
body_5 camera/arm mother and body_4 Tag follower. Default/preview and
`--check-ground` never open the visual receiver or send position targets.
Before a visual flight, repeat the real disarmed Tag loss/recovery check
in the actual installed geometry using `scripts/run_uav_visual_yaw.py --check-ground`.
The existing narrow relative ground/airborne trial limits and execution lock
remain in force; no general waypoint flight authorization is added.

A current measured final arrival starts a bounded Tag wait; no vision
correction is used before arrival, and only post-arrival fresh matching
observations can prime the calculator. At every 20 Hz reference tick:
`yaw_world = wrap(leader_world_yaw + waypoint_relative_yaw + vision_offset)`.
The existing live leader-relative position calculation and XYZ slew are unchanged.
A single sender and original world-to-PX4 heading transform are retained.
Vision failure or trial expiry freezes the *relative* correction and requests
RC takeover; mother-relative tracking continues until mode exit/timeout.
An accepted next waypoint insertion during ordinary visual operation freezes the
current offset, keeps the active waypoint pending NEXT, and resets correction
only when the operator actually advances. The new final measured arrival may
then activate vision again. During takeover hold new edits are rejected.
The existing CLI does not expose live edits; this behavior is covered in
the navigator for later WebUI integration.

Explicit visual flight parameters/confirmation flags use the same limits as
the single-aircraft visual yaw entry. The TUI additionally shows phase,
error and correction; the exclusive CSV records both poses, measured relative
yaw, commanded yaw, live XYZ destination/reference and TX count.
This dual-vision candidate has not yet been flight validated.
