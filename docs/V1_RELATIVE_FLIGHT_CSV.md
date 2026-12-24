# 双机视觉相对导航 CSV 复盘

适用于 `scripts/run_uav_relative_target.py` 的视觉试验日志。沿用原有 `--log` 路径和独占创建方式。文件已存在或表头写入失败会在启动会话前报错。前 25 列名称、顺序和含义保留，新增列按表头读取。单机视觉试验使用独立的日志格式。

每行对应一次子机设定点本地发送成功。没有发送的轮询、退出和故障停发本身不增加行。结合终端的 Session result、Visual stage、TX 统计和日志告警复盘，不能仅凭末行判断退出原因或飞控是否收到消息。空值表示该观测或计算结果不可用。导入表格时将纳秒时间戳、帧号按文本或 64 位整数读取，避免丢失精度。

实机 WebUI 在任务通过启动复核后创建 `logs/flights/<时间>_<会话 ID>/telemetry.csv`，同时写入 `summary.json`。退出复盘先读摘要的 `exit_reason` 和 `exit_feedback`，如曾进入接管保持，再查 `takeover_reason` 和 `takeover_detail`。摘要还包含最近 512 次阶段、航点、模式和解锁状态等变化。只保留最近 5 次实机任务，新任务建档成功时轮换。详情见[工作台本机飞行日志](../web/README.md#本机飞行日志)。

## 地面与空中母机抓取卸力

先按 `setpoint_kind` 区分 `POSITION_YAW` 与 `BODY_RATES_THRUST`。后者的目标位置、航向和相应误差列留空。旧日志没有该列时仍按原格式读取。

- `unload_phase` 记录降推力、末端保持或异常接管。对照 `summary.json` 的阶段转换、最后快照、退出原因和子机解锁状态核验，不能凭此断定人工 Kill 或夹爪承重。
- `unload_source` 为 `manual` 或 `board`，记录实际触发方式。摘要的 `plan.unload_mode` 和 `plan.auto_unload_authorized` 记录本次选择与授权，即使授权自动也可能由人工确认触发。
- `child_power_off` 记录发送周期看到的新鲜板卡布尔信号，空表示不可用。`child_power_off_ms` 是连续 true 事件首尾的本机接收时间差，重复轮询不计时。`child_power_off_low_ns` 是最近一次 false 用于复位判定的本机时间下界，已知的相对积压会使它前移。即使 `tag_xyz_reason=INVALID_TARGET`，板卡仍可独立报告夹持。CSV 不保存所有原始 SSE 事件。
- `auto_unload_state` 记录自动判定，人工模式留空。`WAIT_FINAL` 等待末点，`WAIT_SIGNAL` 缺少新鲜信号，`WAIT_FALSE` 等待复位，`WAIT_TRUE` 已复位，`TIMING` 连续确认中，`BLOCKED` 禁止触发，`REJECTED` 本轮拒绝，`CAPTURED` 板卡触发，`MANUAL` 人工备用触发。时长设置在摘要 `plan.unload.auto_hold_ms`。
- `unload_confirmed_ns` 记录人工确认时刻或触发所用最新板卡事件的本机接收时刻。`unload_sample_ns` 和 `unload_start_ns` 分别记录所用推力样本接收和开始卸力的本机单调时间。检查 `tx_gap_ms`、`unload_elapsed_s` 和 `unload_duration_s` 可以区分调度延迟与预设时长。
- `unload_initial` 是子机回报的归一化推力指令。`unload_remaining_pct` 相对于这个起点。`unload_target` 和 `unload_command` 是末端目标和当前发出的归一化推力指令。
- `unload_frame` 记录位移保护坐标系。`WORLD_FLU` 使用子机世界位置，`LEADER_FLU` 使用母机实时位置和航向换算的前、左、上相对位置。`unload_displacement_m` 是该坐标系下相对首次卸力实测向量的三维位移。旧版地面卸力日志没有坐标系列，按世界位置读取。
- 空中卸力的独立授权记录在 `summary.json` 的 `plan.airborne_unload_authorized`，仅能证明起飞前授权。相对位移超限时记录 `UNLOAD_RELATIVE_DISPLACEMENT`。共同移动的两机可能同时改变高度而相对位移很小，需对照双机世界坐标。

## 先查高度和到达

- 坐标使用 WORLD_FLU，单位 m，Z 向上。按 `stage` 筛选 DESCEND 或实际末点，结合 `offboard_phase`、`sequence_status`、`within` 和 `vision_phase`。HOLD 或 FINAL_HOLD 不保证当前仍在容差内。
- `error_x_m / error_y_m / error_z_m` 是子机实测减实时目标。`error_xy_m` 是水平距离，`target_error_m` 是三维距离。历史示例 0.421 − 0.503 = −0.082 m，表示子机偏低 82 mm。比较同一行的 `leader_z`、`target_z`、`reference_z`、`follower_z` 及相邻行趋势。
- `yaw_error_deg` 是子机实测航向减本周期目标航向的最短角差。控制器先判定到达，再更新视觉补偿并生成本周期发送参考。`within` 直接取控制器状态，不能单靠这一行的新参考和新航向重算。

## 复核估计器重置

WebUI 双机任务在表末附加以下字段。`leader_` 和 `follower_` 分别对应母机与子机。每次发送记录该机最近一次事件，按 `reset_event_id` 去重。

| 字段后缀 | 含义 |
|---|---|
| `reset_counter` | 本次发送时的 PX4 里程计重置计数。 |
| `reset_event_id`、`reset_reason` | 本次任务中的事件序号与处理原因，尚无事件时留空。 |
| `reset_jump_m`、`reset_yaw_deg` | 相邻两帧里程计三维位置变化量（m）与最短航向角差的绝对值（°）。 |

查看同目录的 `summary.json` 中的 `reset_events`，可以区分同一个发送周期内的多次变化和触发停发的事件。每条事件记录任务内时间 `elapsed_s`、飞机编号、前后计数、两帧 NED 位置（m）、源时间差与接收时间差（ms）、判断原因及是否允许继续。无法计算的量留空。CSV 只记录成功发送，停发时不会补写虚构的发送行。

## 复核视觉启动前的连续判稳

这些列从进入视觉末点开始记录，包含首次激活当轮。WebUI 等待视觉恢复时再次记录。快速轮询不额外写行，两个发送时刻之间的短暂偏差可能只表现为连续时间和样本对数重新从零开始。

| 列 | 复盘要点 |
|---|---|
| `final_arrival_reason` | `OUTSIDE_TOLERANCE` 未满足到达条件，`STABILIZING` 正在计时，`STABLE` 本轮允许等帧或激活。只看 `within=True` 无法确认稳定。 |
| `final_stable_s`、`final_required_s` | WebUI 取两机位置与航向连续时间的最小值，与要求的时长比较。未启用独立航向检查的旧日志仅计算位置。等待 Tag 时连续时间可以超过要求值。 |
| `final_yaw_max_age_ms`、`final_yaw_max_gap_ms` | 本次末点航向帧龄与采样间隔的上限。全程航向超时仍看摘要的 `plan.settings.yaw_age_ms`。 |
| `final_leader_yaw_gap_ms`、`final_follower_yaw_gap_ms` | 母机、子机最近两次航向更新的接收间隔，未取得第二帧时留空。当前帧龄见 `leader_yaw_age_ms`、`follower_yaw_age_ms`。 |
| `final_sample_pairs` | 当前 WebUI 末点窗口内收齐的有效组数。每组含两机各一条新位置和一条新航向。旧版日志和仅检查位置的入口计位置对数。 |
| `final_relative_speed_mps`、`final_relative_yaw_rate_deg_s` | 相对目标的速度及航向变化率的绝对值。检查 `RELATIVE_SPEED_HIGH`、`RELATIVE_YAW_RATE_HIGH`。首对可能暂时没有速度估计。 |
| `final_qualified_ns` | 当前连续窗口首次判稳的本地单调时刻。失稳清空，重新判稳更新。激活首帧的 `vision_receipt_ns` 不得早于该值。 |

WebUI 末点的 `WAIT_NEW_POSITION` 表示至少一路位置尚未更新到下一组。四路可跨发送周期配对，允许连续几行的组数和判稳时间相同。检查两机位置年龄和 `SAMPLE_STALE`、`SAMPLE_GAP`、`SAMPLE_TIME_INVALID`。初次判稳前不启动等待 Tag 的超时计时。判稳后若再次失稳，`WAIT_VISUAL_TARGET` 仍保留最初的超时起点。

WebUI 末点的 `WAIT_NEW_YAW` 表示仍需两机的新航向。航向超龄、相邻更新间隔超限和时间戳异常分别记为 `YAW_SAMPLE_STALE`、`YAW_SAMPLE_GAP` 和 `YAW_SAMPLE_TIME_INVALID`。这三种情况会从头判稳。全程保护触发的 `YAW_STALE` 会中止任务。

## 分离动态滞后

| 列 | 定义 |
|---|---|
| tracking_error_m | 实测位置与本周期新发送参考的三维距离 |
| reference_lag_m | 实时目标与本周期新发送参考的三维距离 |
| prior_tracking_error_m | 实测位置与上一发送参考的三维距离，视觉阶段跟踪偏差保护比较此值，默认上限 0.20 m，首行参考来自预发送初值 |
| tracking_z_m | 子机实测 Z − 本周期参考 Z |
| reference_lag_z_m | 实时目标 Z − 本周期参考 Z |

高度分量满足 `error_z_m = tracking_z_m - reference_lag_z_m`。三维距离没有符号，不可直接相减。若目标移动时 reference_lag_m 增大而 prior_tracking_error_m 很小，说明参考落后于动态目标，子机仍接近上一参考。反馈采样早于本周期发送，不能将同一行的偏差解释为飞机对新命令的即时响应。

## 复核可选的末点视觉 XYZ

WebUI 实机方案默认关闭 XYZ。联合模式页面显示 `VISUAL_COMBINED`，仅位置闭环显示 `VISUAL_POSITION`。CSV 的 `vision_phase` 沿用 `VISUAL_YAW`，根据 `vision_yaw_enabled` 和 `xyz_status` 判断参与的闭环。目标微调在当前发送成功后才提交，下一发送行可看到新目标。以下位置量单位均为 mm。

| 列 | 含义 |
|---|---|
| `tag_camera_{x,y,z}_mm`、`tag_xyz_reason` | 本控制时刻通过时效、Tag ID 和正深度检查的相机观测，拒绝时坐标留空并记录原因。即使只启用 Yaw 也可记录。观测可用不代表末点已判稳。 |
| `xyz_target_camera_{x,y,z}_mm` | 手填的期望相机观测。关闭 XYZ 时留空。 |
| `camera_{x,y,z}_sign`、`camera_{x,y,z}_enabled` | 板卡各轴的极性与实际启用情况。 |
| `xyz_error_{f,l,u}_mm` | 有效相机观测减期望，乘极性后旋转到母机前、左、上坐标的三轴偏差。 |
| `xyz_error_norm_mm`、`xyz_stable_s` | 仅参与修正的轴合成的原始误差和连续达标秒数。 |
| `xyz_offset_{f,l,u}_mm`、`xyz_saturated` | 母机前、左、上累计补偿和是否达限。工作时转到世界系后叠加到原目标，`target_x/y/z` 已含补偿。接管后冻结值只供复盘。 |
| `xyz_max_offset_mm`、`xyz_max_error_mm` | 本次会话锁定的最大累计补偿和视觉误差门限，单位 mm。前者限制补偿向量长度，后者检查启用轴的合成误差。两列追加在表末，未启用视觉位置闭环时留空。 |
| `xyz_status` | 关闭时留空。等待、首帧、修正、判稳、位置达标、限幅和冻结依次对应 `WAITING`、`PRIMED`、`CORRECTING`、`SETTLING`、`ALIGNED`、`LIMIT` 和 `FROZEN`。 |

结合 `vision_reason` 与 `takeover_detail` 区分误差范围超限 `XYZ_OUT_OF_RANGE`、深度无效 `NONPOSITIVE_DEPTH` 和补偿达限仍未收敛 `XYZ_SATURATION_TAKEOVER`。冻结后误差清空。若异常发生在两次发送之间，下一行的观测可能已经恢复。

## 复核视觉 Yaw 方向

- 启用 Yaw 后，`vision_error_deg` 为板卡 `raw_yaw_error_deg` 减去目标读数 `vision_yaw_target_deg` 后的最短角差。再乘 `vision_sign` 得到 `signed_error_deg`，依次检查 `filtered_error_deg` 和 `visual_offset_deg`。负反馈的负号在计算补偿增量时生效。首帧、死区、限幅和重复帧需结合 `filter_status` 判断。
- `target_yaw_px4_deg` 折算当前 WORLD 目标，`reference_yaw_px4_deg` 折算限速后的 WORLD 参考。后台日志线程复用子机坐标变换，两列都不是 PX4 回传的实测角度。母机转动时，结合 `leader_yaw_world_deg` 判断方向，跨界按最短角差计算。
- 冻结后滤波器清空，`signed_error_deg` 和 `filtered_error_deg` 留空。接收器仍可记录新的原始误差，冻结的累计补偿不会再次作用于接管航向。

## 复核限幅与不收敛接管

先查 `vision_reason=YAW_SATURATION_TAKEOVER`。单独出现 `filter_status=OFFSET_LIMIT` 只能说明该帧的累计补偿已触限。下列字段在观察窗外留空，触发后保留到本次接管结束。日志线程接收不可变快照，维持原有非阻塞队列。

| 字段 | 含义 |
| --- | --- |
| `yaw_limit_no_progress_s`、`yaw_limit_required_s` | 自触限或上次确认改善起，已观察的秒数和触发所需秒数。 |
| `yaw_limit_samples` | 该窗口内的有效新帧数，首帧为 1。重复采样不增加。 |
| `yaw_limit_best_abs_error_deg` | 已确认的误差绝对值基准。连续两帧都优于该基准才重新计时。 |
| `yaw_limit_raw_error_deg`、`yaw_limit_filtered_error_deg` | 当前观察帧相对板卡期望读数的角差和转换滤波后的 WORLD 误差。接管后保留触发帧。 |
| `yaw_limit_tripped` | 观察期间为 False，由本判据触发接管时为 True。 |

例如，接管后新帧的 `raw_yaw_error_deg` 已经回到 0°，`filtered_error_deg` 因暂停而留空。此时仍可从 `yaw_limit_raw_error_deg` 和 `yaw_limit_filtered_error_deg` 读出触发时的两个误差。用 `visual_offset_deg` 核对触限方向，用 `target_yaw_world_deg` 和子机实测航向核对锁定结果。

## 复核实机 WebUI 视觉中断

- `vision_phase=WAIT_VISUAL_RECOVERY` 表示等待视觉恢复时仍在跟随补偿后的相对末点。旧日志中的 `VISION_HOLD` 代表当时的世界坐标定点策略。查 `takeover_detail` 确定首次中断原因，查 `recovery_issue` 判断当前未恢复的原因。`target_x/y/z` 和 `target_yaw_world_deg` 随母机位姿更新，保留已生效的航点微调。`reference_x/y/z` 和 `reference_yaw_world_deg` 从上一条发送值按原限速接近实时目标。末点复检使用同一目标，`point_reason`、`final_arrival_reason` 和 `within` 反映该项复检。
- `recovery_elapsed_s` 是这一轮等待已持续的秒数。`recovery_frames`、`recovery_stable_s` 是重新判稳后连续合格的新帧数和秒数。重读缓存不增加两项数值。
- `vision_reason=VISION_RESUMED` 标记恢复。中断到恢复首帧，`visual_offset_deg` 和 `xyz_offset_{f,l,u}_mm` 均保持中断前最后的有效值。位置闭环的 `xyz_status` 在等待期为 `FROZEN`，恢复首帧为 `PRIMED`。母机转向时，冻结的前、左补偿按实时母机航向投影到世界坐标。后续新帧从保留值继续积分。等待期间暂停累计自定义闭环持续时间。早期同名等待阶段曾清零补偿，分析历史记录时请同时核对中断前后的补偿列和状态。
- `summary.json` 的 `plan.settings.limit_wait` 与 `limit_duration` 分别决定 `wait_s`、`duration_s` 是否生效。此次变更前生成的旧日志仍按当时的有限时长解释。

## 定位视觉接管原因

- 接管后 `target_x/y/z` 和 `reference_x/y/z` 均为触发当时的子机 WORLD_FLU 实测位置，两个世界航向目标也锁定为当时的实测 Yaw。母机位置和航向仍可变化，`follower_yaw_relative_deg` 随之变化不代表子机在转向。`within=False` 表示已停止航点推进。
- 异常当轮若直接发送锁定点，`tracking_error_m` 和 `target_error_m` 可以立即为零。分析超限触发须对照 `prior_tracking_error_m` 及前一行的参考。若在两次发送之间锁定，首条锁定日志记录的是下一次成功发送时的反馈，可能与触发时的测量有差异。`visual_offset_deg` 仅保留冻结值，不再叠加到锁定航向。
- `TAKEOVER_HOLD` 内 `vision_error_deg` 与 `vision_age_ms` 停留在触发时的控制器快照。要判断接收是否恢复，请看当前 `raw_yaw_error_deg`、`vision_rx_age_ms` 和 `vision_connected`。
- `vision_receipt_gap_ms` 是最近相邻两次 SSE 接收的间隔，首帧留空。`vision_rx_plus_backlog_ms` 是原协议下本机等待与相对积压之和。使用 `summary.json` 中 `plan.settings` 的 `vision_rx_ms`、`vision_age_ms`、`vision_gap_ms` 复核门限。两机位置和航向门限分别记在 `position_age_ms`、`yaw_age_ms`。旧日志使用 `feedback_age_ms` 同时检查位置和航向。

- 找到首个 `vision_phase=TAKEOVER_HOLD`。保留控制器 `vision_reason`，新增 `takeover_detail` 锁存触发时的细分原因。优先查看触发前后若干行。位置偏差、等待超时及试验到期沿用控制器原因。命令行或旧版实机任务的视觉失效可见 WRONG_TAG、STALE_TARGET、DISCONNECTED、INVALID_TARGET、NON_MONOTONIC_SOURCE_STAMP、TAG_CHANGED、RECONNECTED、RECEIPT_GAP 等。
- `vision_connected`、`vision_rx_reason`、`vision_continuity` 是当前接收快照。`active_continuity` 是激活时的连续性编号。`last_break_reason` 保留最近一次中断原因，可能发生在激活前。两次采样间丢标后恢复时，当前帧可以有效，仍应检查连续性编号是否变化。单行无法还原期间全部 SSE 事件。
- `frame_id`、`stamp_ns`、`tag_id`、`raw_yaw_error_deg` 来自当前可用 SSE 样本，含可能与 `expected_tag_id` 不同的观测。无效、过期、断连时不会沿用旧样本。`vision_error_deg` 取视觉试验模块报告值，不代表该帧必然参与积分。`filtered_error_deg` 是转换方向后的滤波误差，冻结时滤波器会清空。`filter_status` 包含初始化、重复采样、死区或限幅等状态。`visual_offset_deg` 是相对名义航向的累计补偿。
- `leader_position_age_ms`、`leader_yaw_age_ms`、`follower_position_age_ms`、`follower_yaw_age_ms` 分别基于位置和 ATTITUDE 欧拉角的本地接收时间。`vision_receipt_ns` 与 `vision_rx_age_ms` 描述本地视觉接收时间与年龄，等待末点前也可用。原 `vision_age_ms` 保留控制器的报告值。板卡 `stamp_ns` 与本地时钟不同，禁止直接相减估算端到端延迟。

## 区分传输积压与本机等待

下列诊断列追加到原有列之后。没有可靠的时钟对应关系时，相关时间留空。时间戳应以整数或文本读入，避免丢失纳秒精度。详见 [视觉帧龄判定](V1_VISION_TIMING.md)。

| 列 | 复盘含义 |
| --- | --- |
| `vision_timing_mode` | 当前帧使用的计时依据。原板卡使用 `RECEIPT`，具有采集时钟关联的帧使用 `CAPTURE`。无可用计时信息时留空。 |
| `vision_backlog_ms` | 原协议下，同一连接内从接收间隔和板卡时间戳间隔估算的相对积压。0 仍可能存在固定传输或处理延迟。 |
| `position_skew_ms` | 子机位置本机接收时间减母机位置本机接收时间，正值表示子机样本更晚收到。不能据此推断动捕曝光同步。 |
| `vision_source_stamp_ns` | 本条已解析图像的源端时间戳，供排查因时间问题被拒的样本。出现数值不代表观测可用。 |
| `vision_capture_earliest_ns`、`vision_capture_latest_ns` | 采集时间在本机单调时钟下的可信区间。用前者与 `final_qualified_ns` 比较。 |
| `vision_sent_ns`、`vision_processing_ms` | 可选的板卡发送时间和板卡报告的处理耗时。发送时间只与同源时间戳直接相减。 |
| `vision_network_upper_ms` | 有发送时间时，从源端交付发送到收到完整事件的耗时上界，含缓冲与调度。 |
| `vision_delivery_upper_ms` | 从采集到本机收到完整事件的耗时上界，已包含板端处理与传输。 |
| `vision_age_upper_ms` | 本轮总帧龄上界，等于 `vision_delivery_upper_ms + vision_rx_age_ms`。在视觉尚未启动或接管后仍按当前观测计算。 |
| `vision_timing_reason` | 在本轮 `tick_ns` 复核接收状态、帧龄和采集时刻后的拒绝原因。空值只表示这一项通过，还须检查 Tag、连续性、到达和控制状态。 |

原协议优先检查 `vision_rx_age_ms`。单是本机等待超时记为 `STALE_TARGET`，加上相对积压后超时记为 `STALE_BACKLOG`。收到帧时尚未判稳记为 `RECEIPT_BEFORE_GATE`，判稳至接收的时间小于相对积压记为 `BACKLOG_BEFORE_GATE`。原协议下 `vision_age_ms`、`vision_age_upper_ms` 及采集时间区间留空。

采集时钟已关联时，若本机只等了 1 ms，但采集到接收上界已有 300 ms，总帧龄上界就是 301 ms。此时检查 `STALE_CAPTURE`。采集早于判稳记为 `CAPTURE_BEFORE_GATE`。缺失计时依据和时序不可能分别记作 `UNVERIFIED_CAPTURE_TIME` 和 `INVALID_FRAME_TIMING`。

接收快照可用而到控制时刻才超时的情况下，`vision_rx_reason` 可能为空。两次发送之间已触发接管时，即使下一行的时间判定恢复，`takeover_detail` 仍保存触发当刻的原因。仅在采集时钟已关联时，`vision_age_ms` 才有触发时控制器记录的总帧龄上界。

## 检查发送节奏和日志完整性

`tick_ns` 为本地单调控制时刻，`tx_ns` 为设定点成功发送后导航更新返回时的本地单调时刻。`tx_gap_ms` 是相邻成功发送返回时刻之差，首行留空。它与调度器按 tick 统计的间隔可能有微小差异，不代表无线链路到达间隔。

控制循环将快照提交至 512 行有界队列。后台线程计算诊断量、写入并在持续发送时约每秒刷新。队列满时丢弃新日志行，控制循环不等待可用空间。`log_dropped` 是截至当前行累计丢弃数，结合 `tx_count` 跳号检查。正常停发后最多等待 2 秒排空；写盘故障、丢行或超时会在终端输出 `[WARN] Incomplete relative CSV`。末尾丢行可能无法反映在文件中，需保留终端摘要。异常断电时未刷新的数据可能丢失。

## WebUI 实机逐点门限和本段微调

新增列追加在原列之后。未启用逐点规则或尚无活动航点时留空。

- `trim_count` 为本轮成功发送对应目标的微调累计次数。`trim_x_m`、`trim_y_m`、`trim_z_m`、`trim_yaw_deg` 是当前点的累计增量，换点归零。目标及参考列仍分别记录调整后的目标和限速后的参考。
- `point_xy_m`、`point_z_m`、`point_yaw_deg`、`point_dwell_s` 是当前点容差和稳定时间。`point_gap_ms`、`point_age_ms`、`point_speed_mps`、`point_yaw_rate_deg_s` 是采样间隔、帧龄、相对速度、相对航向角速度门限，普通点稳定时间为 0 时后四项不参与判定。
- `point_reason`、`point_stable_s` 记录当前点判稳器的原因与进度。旧的 `final_*` 列仍专用于末点。CSV 仅记录发送节拍快照。
