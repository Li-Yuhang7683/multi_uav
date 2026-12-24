# V1 简化方案 — 母机参考的单从机分阶段相对导航

本文保留相对导航的开发记录和 CLI 模板。2026-12-24 的 WebUI 航点、判稳、视觉恢复及卸力行为见[项目交接](V1_PROJECT_HANDOVER.md)，实飞范围见[验证记录](V1_FLIGHT_VALIDATION_HANDOVER.md)。下文按开发时点标注的离线结果和早期模板不能直接套用于已保存方案。

## 当前四阶段航点与入点采样（仅离线验证）

`formation/relative_task.py` 的 `mixed_route` 将任务展开为四个阶段和可选的后续点。双机导航器和离线回归测试共用 `controller/relative_mission.py` 的 `RelativeMission` 处理航点推进、入点采样、实时目标、限速和到达判定。每个会话单独保存状态。以下规则适用于当前双机入口，后文早期静态演示的固定高度等规则仅作历史记录。

| 阶段 | 世界系保持项 | 按母机实时位姿更新的目标 |
| --- | --- | --- |
| ALIGN_YAW | 首次有效 Offboard 接管时子机实测 XYZ | 母机航向加设定相对角 |
| ASCEND | 进入上升段时子机实测 XY 和 Yaw | 母机高度加上层相对高度 |
| TRANSIT | 无 | 第一水平偏移、上层相对高度和相对航向 |
| DESCEND | 无 | 下降终点水平偏移、下层相对高度和相对航向。未单独指定终点偏移时沿用第一水平偏移 |

静态预览假设母机不动、上一段精确到达。运行时即使对齐目标为 90°，若允许推进时实测为 86°，上升段就以 86° 为保持目标。等待确认、暂停和修改后续航点不会反复采样。目标改变时，参考仍从上一条有效参考按原速度与角速度限制更新。

命令行入口保留人工切换 Offboard 和逐段 `N + Enter`，双机空中试验仍限制机型配对和四阶段。另行启用的 [WebUI 实机任务](../web/README.md#实机飞行与独立授权) 支持 body_5 地面未解锁、body_4 人工 Position 起飞、60 秒窗口内人工切换 Offboard。网页起飞前确认完整保存路线，后台通过同一导航器按实测到达自动推进。原参数下已有四航点实飞记录，调整后的接管条件仅经过离线验证。

### 双机飞控反馈时限（仅离线验证）

地面检查、空中悬停检查、母机在地面的试验和双机空中试验统一使用 `--feedback-age-ms 1000`。两机各自的 PX4 位置和航向都按地面电脑收到消息后的时间检查。正好 1000 ms 通过，超过时分别报告 `POSITION_STALE` 或 `YAW_STALE`。入口仍要求显式指定时限，允许范围为 (0, 1000] ms。旧命令显式传入 200 时仍按 200 ms 检查。

这个时限不测量数据在抵达电脑前的延迟。短时断流期间，导航可能继续依据最近一次位姿更新参考。悬停、末点连续判稳各自的样本间隔限制、视觉 SSE 的 200 ms 时限和 PX4 的 Offboard 失联策略独立生效。实机工作台可在连接前分别设置位置和航向反馈时限，悬停及切换时另有新鲜度检查。

### 四航点视觉对接（仅离线验证）

在项目根目录的 `multi-uav` 环境中可离线预览固定方案。以下命令不打开 UDP 或连接视觉板卡。

```bash
python -m scripts.run_uav_relative_target --leader body_5 --follower body_4 --visual-docking --visual-yaw --feedback-age-ms 1000
```

所有数值均以母机实时航向为准，前、左、上为正。保持项取子机在对应阶段入点时的世界系实测值。

| 阶段 | 前向 m | 左向 m | 上向 m | 相对 Yaw ° |
| --- | ---: | ---: | ---: | ---: |
| 悬停对齐 | 保持 | 保持 | 保持 | 161.445046 |
| 上升 | 保持 | 保持 | 1.3 | 保持 |
| 平移 | −0.5 | −1 | 1.3 | 161.445046 |
| 斜降对接 | +0.049894 | −0.485999 | +0.314868 | 161.445046 |

末点由母机历史位姿 `(1.348501563, −0.020667166, 0.213292077, 0.554953670°)` 和子机期望世界位姿 `(1.4031, −0.50616, 0.52816, 162°)` 换算。母机位姿改变时世界目标随之改变。第三点直接斜降至第四点。末点连续判稳后等待有效新帧，视觉仅修正 Yaw。两机中心的目标水平间距约 0.489 m，高度差约 0.315 m，未核验桨盘、机体、机械臂和整段路径的净空。

命令行固定方案与原 2 m 方案可分别选择。固定方案要求同时指定 `--visual-yaw`，禁止混用手填高度、偏移、航向或附加航点。原有实飞参数、人工确认、接管、逐段推进和异常保护条件均保留。工作台中的编辑不改变命令行固定路线。

## 双机相对导航入口的人工接管（仅离线验证）

本节 WebUI 数值为默认值。实机页可在连接前编辑悬停判据、手动切换窗口和逐点判稳，保存为方案版本。连接时锁定该版本。未保存专用门限的旧方案仍使用原值。飞行中微调只作用于当前目标，详情见[实机页操作](../web/README.md#实机页的逐点设置和本段微调)。

- `scripts/run_uav_relative_target.py` 在预发送和等待人工切换期间持续复用原悬停判定器。双机空中试验分别检查两机。地面母机试验继续检查母机未解锁且在地面，仅对子机判稳。
- 子机仍在 Position 时，20 Hz 预发送参考使用最新有效的实测 XYZ 和 Yaw。悬停失稳后显示 `HOVER_RECHECK`，撤回切换提示。该提示不重置人工切换计时。命令行入口保留 5 秒，WebUI 实机入口从首次进入 `WAIT_OFFBOARD` 起计 60 秒，与起飞准备的 60 秒独立。
- WebUI 实机子机需连续稳定 1.5 秒，三维速度上限 0.15 m/s，距判稳起点最大位移 0.05 m。判稳、预发送和重新判稳时，位置接收帧龄上限为 100 ms。已判稳进入 `WAIT_OFFBOARD` 后，等待和切换当刻允许沿用最近一次位置反馈至 300 ms，超过即撤回许可并重新判稳。重复读取同一帧不累计稳定时间。收到新位置时仍检查相邻接收时间，间隔超过 180 ms 即重新判稳。末点视觉激活判据不变。
- 接管前每次调用 `RelativeNavigator.update` 都要传入本轮 `hover_ready`，包括首次观测到子机 Offboard 的那一轮。等待期间若在尚未重新判稳时切换，或切换当次未通过检查，会以 `HANDOVER_HOVER_LOST` 结束会话并停止发送。程序不主动改变飞行模式。
- 首次确认有效接管时，锁定该轮子机的 WORLD_FLU 实测 XYZ 和 Yaw。首条保持参考按原发送节拍输出。收到更新的位置测量、满足到达条件且人工确认后才进入 `ALIGN_YAW`。对齐期间 XYZ 参考固定在接管点，Yaw 按原限速跟随母机实时航向加相对角。实际飞行跟踪精度仍待验证。

## 双机到达与视觉跟踪偏差的边界（仅离线验证）

- 参考位置和子机实测位置分别检查水平距离、高度差绝对值和最短航向差绝对值。三项均包含边界，仍须满足原有的位置样本时序要求。以 50 mm、30 mm、5° 为例，水平偏差 (−30, 40) mm 恰好达到 50 mm，可以通过水平检查。低于目标 82 mm 仍无法通过高度检查。
- 视觉跟踪偏差使用实测位置到上一条发送参考的三维距离。恰好 200 mm 不触发偏差接管，201 mm 触发。满足跟踪偏差门限不代表满足航点到达条件。
- 导航核心、离线复核和 WebUI 工作台共用 `formation/relative_tolerance.py`。仅在边界比较时允许 `1e-12` 的绝对浮点舍入误差，位置用米，航向用弧度，相对误差设为零。原始测量、发送参考和 CSV 数值均不取整，参数校验及时间条件保持原规则。

## 末点连续稳定到达与视觉激活（仅离线验证）

- 命令行入口按原流程人工确认阶段。实机 WebUI 在人工切换 Offboard 后按实测到达自动推进，普通点默认稳定时间为 0。若为普通点设置正稳定时间，将使用该点的采样间隔、样本年龄、相对速度和角速度门限。视觉末点必须连续判稳。实机页可独立设置每个点的 XY、Z、Yaw 容差。
- `within` 表示当前参考和测量均满足原有位置、航向及样本时序要求。首次进入容差后仍为 `REVIEWING / WAIT_FINAL_ARRIVAL`。只有连续判稳通过，才进入 `FINAL_HOLD / WAIT_VISUAL_TARGET` 并启动首次有效 Tag 等待计时。WebUI 实机方案可分别设置等帧和闭环时限，默认等待 60 秒，激活后闭环 15 秒。到达时限时优先进入接管保持。
- `controller/final_arrival.py` 复用项目已有到达检测器的候选默认值。连续时间 1 s，样本间隔和年龄最多 100 ms，三维相对速度最多 0.05 m/s，相对航向角速度最多 5°/s。边界均包含。这些值用于软件判定，尚未用双机实测噪声和采样抖动标定。
- WebUI 以两机位置、航向各自的本地接收时间配对。四路各有新数据才计入一组，判稳时间取四路累计时间的最小值。仅检查位置的命令行入口仍以两路位置配对。重复轮询、仅刷新姿态或仅刷新 Tag 均不能推进判稳或触发激活。短暂重复可保留已有进度，超龄、间隔过长或越界会重新判稳。快速轮询可以观察到两次发送之间的越界。
- 以 WORLD_FLU 子机位置减实时目标位置得到误差向量，检查相邻误差向量之差的模除以子机样本时间差。入口还检查子机实测速度与目标差分速度之差的模，取两者中较大值。目标速度按两次母机采样间隔计算。航向采用最短角差的变化率。因此随目标一起平移、升降或旋转可以通过，快速穿越目标即使前后距离相同也会中断计时。
- WebUI 首次确认、等待 Tag 和视觉恢复都允许跨发送周期收齐四路反馈。每路使用最新值，按各自实际接收间隔检查中断。发送前用最新测量复核相对运动，期间补到的单路数据不重复计数。仅检查位置的命令行入口仍要求两机位置均比上一发送周期更新。
- 等待首帧期间若失稳，要重新积满稳定时间。有效匹配 Tag 的接收时刻必须不早于本轮判稳与首次进入等帧的时刻，同时检查相对积压。原等待截止时间保持不变。首帧只预置滤波器。追加航点后新末点独立判稳。
- 原板卡 SSE 无需新增响应头。接收和控制器使用时都检查本机等待时间与相对积压，默认上限 200 ms。无法从原协议测出自首帧起持续存在的固定延迟。具有可信采集时刻的帧还需检查采集时间和总帧龄上界。详见 [视觉帧龄与板卡兼容性](V1_VISION_TIMING.md)。
- 例子中 82 mm 高度偏差阻止首次判稳，也会中断等帧期间的判稳。激活后沿用原有跟踪与异常接管逻辑，单独出现 82 mm 高度偏差不会触发 0.20 m 跟踪保护。详见 [CSV 复盘](V1_RELATIVE_FLIGHT_CSV.md)。

## 视觉 Yaw 方向与换算（离线回归）

历史地面记录中，母机与机械臂固定，子机 WORLD_FLU 航向从 −95° 转到 163°，最短变化为 −102°。PX4 从 95° 转到 197°，板卡误差从 −93° 变成 9°，两者均变化 +102°。这支持当时安装方式下的控制器符号 `−1`。该记录不能替代新安装条件下的方向核验。

| 量 | 定义 |
| --- | --- |
| 原始误差 | 直接取板卡 `yaw_error_deg`，已包含安装补偿，不再减 90°。正负 180° 没有唯一的最短转向，不能用于闭环。 |
| WORLD 误差 | `wrap(控制器符号 × 原始误差)`，表示测量偏差，尚未取负反馈。 |
| 累计补偿 | 按最短角差滤波，经过死区后对误差取负反馈，沿用原增益、时间步长、速率和累计限幅。首帧只预置。 |
| WORLD 目标 | `wrap(母机实时航向 + 航点相对航向 + 累计补偿)`。母机航向只加一次。 |
| PX4 参考 | 先对 WORLD 目标应用原导航器的航向速率限制，随后按 `wrap(子机局部 X 轴航向偏置 − WORLD 参考)` 折算。 |

例如母机航向为 0°、航点相对航向为 90°、子机局部 X 轴偏置为 37°。当控制器符号为 −1 时，原始 +8° 对应 WORLD 误差 −8°。若累计补偿从 0° 增至 +0.25°，WORLD 目标从 90° 增至 90.25°，PX4 目标从 −53° 变为 −53.25°。这些是目标值，实际参考还受限速约束。跨越 ±180° 时按最短角差判断方向。

单机、双机和 WebUI 都使用同一 [视觉航向计算器](../vision/yaw_alignment_preview.py)。方向与控制符号由[离线回归](../web/README.md#离线回归)覆盖。

## 视觉 Yaw 限幅后不收敛（仅离线验证）

单机悬停、单机到点、双机末点和 实机工作台共用 [限幅观察逻辑](../controller/visual_yaw_limit.py)。沿用各自原有的方向、增益、滤波、死区、修正速率、累计限幅及总试验时长。新增的 1 s 无改善窗口仅经离线验证，没有实机标定依据。地面计算仍可观察饱和及反向恢复，不启动接管流程。

1. 只在累计补偿达到正或负上限时观察。转换后的当前测量与滤波误差都须在死区外，且负反馈方向都要求继续超过同一侧上限。仅触发速率限制、误差回到死区边界或反向修正均不满足条件。
2. 触限帧的原始误差绝对值作为初始基准。连续两帧的绝对值都小于基准时，以两者中较大的值更新基准，从第二帧重新计时。单帧低值、回到已有最低值、恒定输入下的滤波尾部都不延长窗口。
3. 只在有效新帧上判定。计时取控制时钟跨度和本机接收时间跨度的较小值，重复帧不推进。窗口满 1 s 且仍无改善，触发 `YAW_SATURATION_TAKEOVER`。固定 20 Hz 无丢帧时，第 20 帧跨越 0.95 s，第 21 帧才满 1 s。脱离限幅、换边、暂停视觉或重新预置滤波会清除本次观察。
4. 接管时冻结累计补偿，单独保留触发帧用于诊断。双机锁定实测位姿，单机沿用原有固定 XYZ 和最后发送的航向。接管锁定后，误差减小、反向或恢复可见均不会自动重启闭环。位置超限、观测失效、试验到期和退出模式的原有检查仍优先。

对应 [离线回归](../web/README.md#离线回归) 与 [CSV 字段](V1_RELATIVE_FLIGHT_CSV.md#复核限幅与不收敛接管)。

## 双机末点视觉异常后的人工接管（仅离线验证）

- 末点视觉激活后丢标、错 Tag、数据过期、断连或连续性中断，等待首帧超时、试验时长到期、计算异常、Yaw 限幅后持续无改善及视觉阶段跟踪偏差超限，均进入 `TAKEOVER_HOLD`。跟踪保护仍比较子机实测位置与上一发送参考的三维距离，原门限为大于 0.20 m。
- 首次进入时只采集一次子机有效实测 WORLD_FLU XYZ 和 Yaw。从下一个到期发送时刻起（可为当轮）直接保持这一组参考，不再跟随母机，也不再叠加视觉补偿。后续子机测量不会重设锁定点。目标和参考固定只描述软件输出，不能据此判定实机悬停精度。
- 视觉恢复不能解除锁定。拒绝编辑和推进航点，`within` 置为假。视觉异常与追加航点同时发生时先处理异常。原有反馈、模式、发送及人工停止检查继续有效。
- 保留原有 20 Hz 单一发送器和 10 秒人工接管窗口。检测到退出 Offboard 时以 `MODE_EXIT` 停发。满 10 秒仍未退出时以 `VISUAL_TAKEOVER_TIMEOUT` 停发，不主动切换模式，不自动恢复任务。此处的计时与进入 Offboard 前等待人工切换的时限相互独立。

## 动态航点与视觉异常的处理顺序（仅离线验证）

同一控制周期内先检查飞行反馈和发送状态，再处理人工退出和视觉异常，最后才处理航点编辑与阶段推进。人工停止直接结束会话。任何停止或接管都会取消待处理的编辑。

- [双机导航器](../controller/relative_navigator.py)在两次 20 Hz 发送之间收到编辑，先检查阶段、版本和到达容差。合法请求显示 `waypoint_edit_pending=True`，原队列、修订号、补偿和视觉保护继续有效。等待期间不会额外发送。相同请求只处理一次，不同请求冲突时两者都不应用。
- 视觉激活后每次轮询都要提供最新观测快照。重复读取仍在有效期内的同一帧不会重复积分。空快照按观测丢失处理。发送时重新计算帧龄，沿用原来的有效期边界。
- 下一次到期时按最新反馈复核，检查跟踪偏差、帧有效性、等待和试验截止时间，以及该帧是否触发 Yaw 限幅接管。检查不额外积分。发生异常时保留原队列，按上节执行接管。即使下一帧已恢复也不能继续任务。
- 沿用原有到达容差。以 Z 容差 30 mm 为例，低 82 mm 时拒绝编辑，已激活的视觉仍正常运行。跟踪偏差恰好 200 mm 不单独触发接管，超过 200 mm 才触发。这两个判据分别对照当前目标和上一条发送参考。
- 只有当前目标按原节拍发送成功，才更新队列、递增修订号并冻结旧补偿。以 `last_waypoint_edit_result` 判定结果。编辑期间收到的 `NEXT` 不会自动重放。另行确认下一阶段后清零补偿，新末点重新判稳并等待新帧。

[实机工作台](../web/README.md#实机飞行与独立授权)连接时锁定保存版本。运行中可按原有条件微调当前目标，不能追加或修改后续航点。

## 目标

一主一从，任务前明确指定身份。母机作为位置及航向参考，从机按预定阶段进行相对导航，操作者监督并控制阶段推进、停止和接管。室内动捕/室外 RTK 共享相对导航接口仍保留为目标；先验证单一环境，再验证另一环境。通信项目不重复开发。

## 用户明确的流程

1. 从机首先与母机进行相对航向对准。
2. 从机上升，用户提出的相对母机高度为 +2 m。
3. 从机移动到母机参考坐标下的第一个相对目标点。
4. 从机下降到指定高度。
5. 从机移动到最终相对目标点。

+2 m 是用户提出的任务参数，不是已验证的安全间隔。指定高度、相对航向和两个相对目标点均需由操作者明确输入；不推断实际尺寸、接触条件、间隔或安全性。

## 建议的首版行为（尚待用户确认具体操作语义）

- 先仅支持母机稳定保持位置和航向的场景。明确区分母机参考快照与移动母机实时跟随；不自动追逐移动的母机。
- 相对航向定义为与母机航向之差，默认建议 0 表示同向，实际由用户确认。不要将航向对准误解为机头指向母机。
- 相对坐标使用母机水平航向参考的前/左/上米制坐标。不能直接相减不同 PX4 的 LOCAL_NED；共用已验证的任务坐标及参考时刻。母机姿态倾斜不改变任务高度轴。
- 操作者逐阶段确认，未确认不自动进入下一段；母机明显移动、失去有效定位、估计器重置、失去控制权、人工停止或其他异常时不继续自动推进。实际门限及失效策略须独立验证。保留 PX4 原有安全配置、人工接管、原有安全联锁和通信/定位有效性检查；不绕过或降低现有安全限制。
- 首版可使用现有 Python 控制台；WebUI/Rerun 降为后续可选的简洁操作、状态和轨迹展示，不先建设完整平台。

## 不再开发的内容

异型安全包络编辑、地理电子围栏编辑、虚拟交互区域、任意编队/协同轨迹规划、复杂自动避障与通用多机任务平台均不属于本次简化版本。旧几何分支和测试保留，不删除历史功能；不把不开发上层围栏理解为禁用飞控原生围栏或移除已有保护。

## 复用与实施顺序

现有 controller/waypoint_session.py、controller/yaw_waypoint_navigator.py、controller/navigation_session.py、state/coordinate_transform.py、formation/mission_roles.py 与 formation/mission_console.py 是候选复用模块，需逐项审查其接口和实际控制权约束。定位统一基础来自 Phase 3；真实室外局部原点/高程/EKF 接入未验收。不得将离线回归当成真实飞行验证。

A. 明确阶段推进、参考冻结、人工接管和相对坐标定义；只读离线状态机及输入输出测试。
B. 接入现有单机导航接口的模拟适配，验证阶段中断、停止及失败不推进。
C. SITL/无桨地面逐项验证，另行确认实机安全条件、测量误差和气动影响，再决定是否进行分阶段受控飞行。
D. 需要时增加轻量操作界面，不扩大功能范围。

## 版本基准

旧分支 feature/v1-phase4-geometry 保留在 aea3a0d0c933132d42a5723a5f9fc404ffe7809e；CI 49732591986 success，Phase 4.5B 本地验证未收到。不再要求继续该几何开发路线。新分支仅记录需求，本提交未修改任何生产飞控代码或参数，未进行 SITL 或实机试验。

## Step 1 — approved scope and reuse review (2026-12-16)

User accepted the simplified roadmap. Keep stationary leader as the initial scenario and manual stage confirmation, preserving existing safety and takeover mechanisms. The user-specified +2 m remains an unvalidated task input; no real flight settings or trajectories are generated in this step.

Reviewed actual source at 562bb8766713b9f82a807caf3cf84b807892c07b:
- controller/waypoint_session.py: build_route hard-codes old room coordinates and initial center check; run_waypoint_session automatically advances legs and requires Position at entry and observed mode exit. Reuse candidate navigator interfaces, not fixed route or unconditional leg advancement.
- controller/yaw_waypoint_navigator.py: existing fixed WORLD yaw alignment before position navigation, with original state/reset checks; not yet a verified leader-relative heading adapter.
- controller/navigation_session.py: checks initial authorization, airborne state and Position mode; exits on observed Offboard loss. Caller owns connection cleanup; do not reuse as an unreviewed live wrapper.
- state/coordinate_transform.py: explicit calibrated local/world transform math; does not prove common frame validity. Phase 3 outdoor real-source integration still incomplete.
- formation/mission_roles.py: proposed immutable role metadata only; not runtime identity proof.
- formation/separation_monitor.py: current constraint uses actual/predicted horizontal separation, not just 3D distance; height difference does not exempt it. Keep unchanged. No bypass or reduction proposed.
- formation/mission_console.py: existing console is tied to legacy formation lifecycle; reuse concepts after interface review rather than assume drop-in compatibility.

Added formation/relative_sequence.py, an immutable offline rehearsal record with five stage labels, separate confirmation and completion annotations, terminal stop/fault and rejection of wrong or duplicate stage events. It has no target coordinates, telemetry, MAVLink, aircraft mode changes, control authority or live adapters. The annotations are not measured arrival evidence. State records are freely constructible for tests; not a security or safety interlock. Five synthetic tests in the existing whitelist. CI/local acceptance pending. Next step: review input and coordinate contracts and mocked adapter behavior; no real-flight activation without separate validation.

The earlier Phase 4 branch remains unchanged; geometry tests are retained as baseline regressions, but no new geometry work is required. Scope document commit CI 49734972832 succeeded.

## Step 1 closure / Step 2.1 — offline task declaration (2026-12-16)

User WSL transcript at `f6eafb67a7e97e0c0f60ffae40a7b06fab1c511d`: exact SHA, pip check, five sequence tests and 20/20 offline entries passed, marker `[PASS] SIMPLE NAVIGATION STEP 1`. [CI 49736148128](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49736148128) succeeded.

Adds formation/relative_task.py: explicit leader/follower stable IDs, common mission frame label, relative heading in degrees (positive toward left, zero means same heading), declared upper/lower relative heights and two independent horizontal offsets (forward/left, meters). Z is up relative to the declared leader reference, not altitude above ground. Heading range [-180,180] and height ordering are provisional input conventions. No default heights or actual flight settings. Reference validation checks existing localization assignments and enabled profiles, not real physical identity, reference time, or common origin validity. No coordinate transformation, target generator, motion or live adapter. Four synthetic tests. Existing separation and flight safeguards unchanged. CI/local acceptance pending.

## Step 2.1 closure / Step 2.2 — offline coordinate illustration (2026-12-16)

User WSL transcript at `df3be1d6affce46fcd72e6e6ce4feb492b80b37d`: exact SHA, pip check, four task tests and 21/21 offline entries passed, marker `[PASS] SIMPLE NAVIGATION STEP 2.1`. [CI 49737211839](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49737211839) succeeded.

Adds formation/relative_preview.py with synthetic immutable poses, forward/left/up relative coordinates and reversible planar rotation/translation in a common Z-up Cartesian frame. World yaw is +X toward +Y in radians, relative positive yaw is left; reuse wrap_angle. Stage illustrations show nominal endpoints assuming exact arrival at each preceding point and a frozen leader pose. Initial height above declared upper height rejects rather than reversing ascent; equal height is a nominal no-op. Same frame label and explicit identity checked against task and registry declarations, not actual frame alignment, physical identity or time synchronization. Seven synthetic tests cover cardinal and noncardinal coordinate math, stage relationships, heading wrap, height ordering, invalid inputs and overflow. No operational default coordinates, live feedback, execution interface, collision analysis, continuous path, or flight authorization. Existing flight and separation safeguards unchanged. CI/local acceptance pending.

## Step 2.2 closure / Step 2.3 — in-memory rehearsal integration (2026-12-16)

User WSL transcript at `10bcb5e8505056fab7d6ae38e9fa0f2c77d62c87`: exact SHA, pip check, seven coordinate tests and 22/22 offline entries passed, marker `[PASS] SIMPLE NAVIGATION STEP 2.2`. [CI 49738532125](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49738532125) succeeded.

Adds formation/relative_rehearsal.py, combining existing static illustrations and immutable SequenceReview transitions in a single-threaded in-memory rehearsal. Separate confirmation per stage; synthetic ARRIVED advances the review only to the next waiting state, FAILED terminates as fault, MODE_EXIT terminates as stopped. Operator stop works before or during review. Unexpected/duplicate stage events reject. Completed history and terminal reason retained in memory. No callbacks, transport, actual navigator integration, live measurement, timeout or real arrival/takeover evidence. Four synthetic tests exercise normal sequence, rejected events, failure/mode exit at every stage, and stop before/during every stage. Existing flight control and separation checks unchanged. CI/local acceptance pending. Actual navigator adaptation, measured state validation and hardware verification remain open.

## Step 2.3 closure / Step 3.1 — actual navigator manual gate regression (2026-12-16)

User WSL transcript at `feb654bb64882bfe1c47aaef57c96a349bf7570a`: exact SHA, pip check, four rehearsal tests and 23/23 offline entries passed, marker `[PASS] SIMPLE NAVIGATION STEP 2.3`. [CI 49739046693](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49739046693) succeeded.

Reviewed PointNavigator, WaypointNavigator and YawWaypointNavigator actual interfaces. Existing navigate_requested=False permits continued hold streaming after heading alignment; prepare_next_target requires completed previous leg, stable hold and existing interlocks. Added four scenarios to existing scripts/test_yaw_waypoint_session.py using the real controller with the existing synthetic state fixture, ideal tracking and memory-only sender. Check no position movement without navigation request, continued hold after first leg, operator stop and observed Offboard exit at both hold points, zero new packets on abort and no restart. No production controller changes, no new flight values, no modification of safeguards. This does not exercise two-aircraft reference validation, real flight mode handover, actual communication or the complete new relative mission through the navigator. Existing whitelist count remains 23; CI/local acceptance pending.

## Step 3.1 closure / Step 3.2 — offline leader reference review (2026-12-16)

User WSL transcript at `5cae4ecb92216f6ba0642cc3e884d2d194024244`: exact SHA, pip check, four manual gate scenarios, 23/23 offline entries, and marker `[PASS] SIMPLE NAVIGATION STEP 3.1`. [CI 49743755434](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49743755434) succeeded.

Extends OfflineRehearsal with an explicit synthetic reference inspection event. Compares frozen leader identity/frame, displacement and wrapped yaw against caller-provided offline limits; propagates existing diagnostic faults. Faults latch before/during each stage. Four additional tests cover boundaries, heading wrap, fault propagation at every stage, existing stale/reset/invalid flag diagnostics, and invalid policy. No new dependencies or regression entries.

This is not a runtime interlock: inspections are explicitly invoked, diagnostic/pose association and heading freshness remain unverified, and no mandatory real-time inspection or aircraft commands are added. Existing flight safeguards unchanged. No operational threshold defaults. CI/local acceptance pending. Actual dual-aircraft interface and measured feedback remain open.

## Step 3.2 closure / Step 3.3 — full relative rehearsal controller test (2026-12-16)

User WSL transcript at `de422f33d59664bd83e77bb99d63c75a114623a4`: exact SHA, pip check, eight rehearsal tests, 23/23 offline entries and marker `[PASS] SIMPLE NAVIGATION STEP 3.2`. [CI 49744512454](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49744512454) succeeded.

Extends the existing offline XYZ+Yaw test, reusing its actual navigator, state fixture and memory-only sender. Connects synthetic relative preview and manual stage confirmation to controller results, with hold checks between stages and synthetic missing-leader review faults during waiting and navigation. All original target checks remain enabled. No production controller, separation threshold, real aircraft parameter or transport changes. The test-local orchestration is not an installed runtime adapter, real dual-aircraft separation check, dynamic leader tracker, actual arrival evidence or observed hardware takeover. Final rehearsal completion is not manual handover proof. Regression entry count remains 23; local/CI verification pending.

## Step 3 closure — offline baseline review (2026-12-16)

User WSL transcript at `25d2770950c622aa459358a794bf4bc903adf474`: exact SHA, pip check, all three relative rehearsal/controller scenarios (ALL_FIVE_STAGES, WAITING, MOVING), 23/23 offline entries and marker `[PASS] SIMPLE NAVIGATION STEP 3.3`. [CI 49745030852](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49745030852) succeeded.

Reviewed the four relative modules and controller integration test at this exact baseline. Comparison against the previous geometry baseline aea3a0d0c933132d42a5723a5f9fc404ffe7809e contains twelve changed files: four offline relative modules, four corresponding test files, two documents, whitelist runner and existing XYZ+Yaw test. No existing production controller or safety module changes. The 23-entry whitelist includes 19 unittest files (124 test methods) and four script entries.

Acceptance is limited to offline declaration, coordinate arithmetic, manual sequence rehearsal, synthetic reference fault events and ideal-feedback controller integration. No new geometry features are required.

Remaining implementation/verification gates:
- Static stage endpoints assume frozen leader and exact previous arrival; actual starting state and common frame/time/heading evidence are not established. Current preview rejects initial height above requested ascent endpoint; it does not implement a live alternate behavior.
- OfflineRehearsal uses explicit inspection events and synthetic completion annotations. The diagnostic report alone does not bind to the supplied pose or establish heading freshness, physical identity or reference provenance. Caller-supplied review limits are not approved flight limits.
- The complete sequence/controller orchestration exists only in a test function; no standalone relative mission runtime, actual dual-aircraft feedback, measured separation enforcement, command ownership, or verified hardware mode handover exists for the new flow. Ideal feedback does not establish tracking performance.
- The retained navigator checks bounds and existing safeguards; existing separation policy is not replaced by the new reference review. Do not treat height difference or manual supervision as permission to bypass protection. No actual aircraft flight parameters have been selected.
- Outdoor actual EKF origin, heading conversion and altitude datum verification remain open.

Next stage is Step 4: first a bounded simulation-only operating entry point and acceptance of the operator interaction; then dual-instance SITL and read-only/no-prop ground feedback checks before separate hardware safety review. Keep the one-leader/one-follower five-stage scope. No broad platform, new geometry types or real-flight activation in this closure.

This document-only closure changes no executable code. Code acceptance baseline remains the SHA above. Closure commit CI is separate; no new local code regression is required solely for this documentation update.

## Step 4.1 — standalone synthetic console (2026-12-16)

Document-only Step 3 closure at 40feda295904a33fc9b3e2a65676ddb521ab9f4d passed [CI 49745641448](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49745641448).

Run from repository root with `python -m scripts.relative_simulation`. Commands: next (one synthetic stage), status, fault (synthetic missing leader), stop, quit. EOF and exceptions stop the memory sender. The fixed regression fixture is not measured aircraft geometry or a flight parameter recommendation. No transport, hardware, external profile/target options or SITL connections. Virtual time only; each confirmed stage is bounded to 600 updates plus 20 hold updates. Between commands the simulation clock pauses, so this console is not a real-time hold controller. Existing navigator and target checks are reused with ideal feedback. The explicit fault command runs between stages, not asynchronously during a stage; Step 3.3 still covers in-motion fault injection. Completion and stop close the memory sender, not actual PX4 handover. No change to production controller or safety code. Five CLI tests added to offline whitelist (24 entries). CI/local acceptance pending.

## Step 4.3 — revised hardware test configuration (2026-12-17)

Operator elected to skip dual-instance SITL. Step 4.1 code baseline `375ca80b35e38eb28528bcb72ac101d1a905e5bf` passed 24/24 local offline entries and [CI 49746006402](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49746006402). Ground verification precedes any new flight execution.

Operator-declared current pair: leader body_5 at 192.168.31.42, follower body_4 at 192.168.31.28. Updated only the aircraft IP fields in config/vehicles.json. Existing system/component IDs, UDP ports, ground address and transforms are retained, not newly verified. Roles are recorded here as the current test assignment, not a runtime role binding. Do not infer identity from name/IP; verify actual aircraft feedback and common reference before further tests. Legacy flight and diagnostic scripts may hard-code older endpoints/roles; do not use them as the new mission entry point. No controller, legacy flight-script, protection or calibration changes.

## Step 4.4.1 — ground feedback entry point (2026-12-17)

Operator reports both SYS_IDs match configuration, external vision position/height/yaw fusion and local state validity on both PX4 1.18.0 aircraft, and confirms common coordinates/heading by physical placement. heading_good_for_control was False in NSH logs; operator states it does not affect the current local setup. Treat this as operator evidence for ground review, not a waiver of any existing flight check. Manual control signal lost was reported and remains a flight verification item. No further SITL requested.

New entry point: `python -m scripts.relative_ground_preview --leader body_5 --follower body_4`. Explicit pair from current config; no hardcoded endpoints. Disarmed on-ground fresh flight feedback, existing SafetyMonitor and world-transform/reset checks, fresh position and yaw and bounded receive-time skew required for snapshot. No control sender, arming or mode command. GCS heartbeat and telemetry interval requests only. Bounded 20 s acquisition; optional explicit seven-number static illustration, not a flight plan or clearance test. Receive-time skew is not sensor synchronization. No hardware validation yet. Four synthetic tests, 25 whitelist entries; CI/local acceptance pending.

## Step 4.4.2 — dual-aircraft ground snapshot accepted (2026-12-17)

Operator-provided WSL evidence at `a5850bb6edf61a7d8a6ac7aa43401e8096f68c60`: four ground-preview unit tests passed, 25/25 offline whitelist entries passed, [CI 49986272393](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49986272393) reported successful; the ground-IP configuration commit also passed [CI 49986821355](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49986821355) (connector verified completed/success).

Current configuration verified at this baseline: ground 192.168.31.66, source 245/190, heartbeat 10 Hz; leader body_5 (5/1, 192.168.31.42:14550, local 14552), follower body_4 (4/1, 192.168.31.28:14550, local 14551). Both CORVON_743V2/PX4 1.18.0 per operator. Initial Errno 99 with the old ground IP was resolved by the configuration commit.

Command: `python -m scripts.relative_ground_preview --leader body_5 --follower body_4`.

| Observation | body_5 (leader) | body_4 (follower) |
| --- | --- | --- |
| WORLD_XYZ m | (-0.0985435322, 0.5759717226, 0.0034866172) | (-0.0879553556, -0.0007571961, 0.0100311479) |
| WORLD_YAW deg | -0.183 | 0.114 |
| Position receive age ms | 0.15 | 2.46 |
| Yaw receive age ms | 20.2 | 45.64 |
| heading_valid | None | None |
| Odometry reset counter | 9 | 9 |

Follower-relative FLU m: (0.012428480344115889, -0.5766921952227434, 0.006544530624523759); relative yaw 0.296 deg. The current snapshot places the follower on the leader's right, not the historical left-side arrangement. Do not reuse these positions as a future task reference. Both aircraft reported 11 transmitted GCS heartbeats and three telemetry interval requests; POSITION_TARGET_LOCAL_NED in the receive log is not an outgoing control target.

Observed markers: `GROUND OBSERVATION ONLY | flight_authorized=False` and `[PASS] DUAL GROUND SNAPSHOT`. Initial TRANSFORM_INACTIVE waits resolved within acquisition. PASS is limited to the operator-reported single disarmed, on-ground snapshot; not continuous communication, synchronization, clearance, control, or flight acceptance. Manual RC takeover remains to be independently verified before flight. No EKF or safety changes.

## Step 4.4.3 — static five-stage endpoint preview from real feedback (pending)

Source review at the Step 4.4.2 baseline confirms the existing optional `--preview` accepts exactly seven explicit numbers in this order: yaw_deg upper_m first_forward first_left lower_m final_forward final_left. Reuse scripts/relative_ground_preview.py, formation/relative_task.py and formation/relative_preview.py without executable changes. No SITL/Gazebo; no new geometry or flight execution. Values are operator-selected display-only inputs, not approved flight parameters. Keep both aircraft disarmed, on ground and preferably propellers removed. Acquire a new snapshot in this same invocation.

Acceptance: report both identities, new world poses and follower-relative pose; print STATIC ENDPOINT ILLUSTRATION ONLY and exactly ALIGN_YAW, ASCEND, TRANSIT, DESCEND, FINAL_TRANSIT in order. Verify initial position preservation, horizontal invariance during vertical stages, vertical invariance during horizontal stages, requested relative endpoints and wrapped leader-relative yaw; no control setpoints, arm or mode changes. Existing declaration requires finite numbers, yaw in [-180,180], upper > 0, lower < upper, and upper not below the newly observed initial relative height. These are arithmetic checks, not safety criteria. Equal-height ascent is a permitted no-op but does not demonstrate a vertical change. Require successful process exit and snapshot PASS, inspect the five output rows and TX statistics separately. Static endpoints assume a frozen leader and exact arrival, do not validate a route or clearances, and cannot authorize flight.

Current sole next action: operator runs the existing ground-preview entry point with seven explicit display-only inputs and returns the complete output. Step 4.4.3 remains pending until that evidence is reviewed. Do not advance to task-session or flight execution in this step.


## Step 4.4.3A — revised variable-length relative waypoint declaration (2026-12-17)

Requirement update: the operator clarified that all target positions, including every waypoint's height, are relative to the leader, and there may be an arbitrary number of points. This supersedes the fixed five-stage task as the general task structure and pauses the previous seven-argument ground preview acceptance. Step 4.4.2 remains accepted. Baseline `1059f961bdc5fc6c4c36aff104a9b264a51359de` passed [CI 49987447358](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49987447358).

Each declared point contains forward_m, left_m, up_m and explicit relative_yaw_deg (proposed per-point heading representation, not a new flight behavior authorization). Zero Z is the leader's height, not ground; negative Z is mathematically valid, not a clearance finding. Positions are absolute offsets in leader-heading FLU, never accumulated relative to the follower or preceding point. Keep the first version's frozen leader reference and manual point-by-point progression requirement. No automatic dynamic following.

This increment adds immutable nonempty RelativeWaypointTask and RelativeWaypoint declarations and pure illustrate_waypoints static coordinate arithmetic. Existing five-stage model, CLI, runtime and safety/controller behavior remain unchanged. The fixed flow may be represented later as a special point list; no implicit conversion of real tasks or automatic direct-path execution. Four targeted tests cover count/order (including >5), shared reference, independent Z, validation, identity/frame, role swap and yaw wrap; added to the existing whitelisted test file. No actual flight parameters, control messages, SITL, or hardware operations. CI and local test acceptance pending.

Next sole gate: run the updated offline relative preview test file. After acceptance, separately adapt the disarmed ground-preview CLI to accept explicit point lists. The legacy seven-number CLI must not be treated as acceptance of the revised task model. Actual flight session, manual confirmation and continuous monitoring remain open.


## Current requirement revision — live leader reference and relative hold (2026-12-17)

Operator confirmed both aircraft initially fly in Position; only follower transitions to Offboard. Leader remains manually controlled in Position. Capture follower position at confirmed Offboard entry; initial yaw alignment holds that world XYZ while using leader-relative yaw. Next, vertical ascent holds captured world XY and uses leader-relative height. First horizontal transit uses leader-relative XY and holds world height captured after ascent. The descent and subsequent arbitrary-length relative XYZ waypoint list use the live leader reference, not a frozen mission snapshot. All relative axes are heading-based FLU, with Z measured relative to leader altitude. No specific flight offsets or thresholds approved; 1.5 m and 2 m were examples only.

Operator explicitly selected option A: after arriving at a relative waypoint, continue maintaining its relative position while waiting for explicit confirmation of the next point. Do not stop feedback monitoring or interpret waiting as freezing world position. Relative heading remains the intended heading reference. The special initial stages retain their phase-specific constraints pending explicit definition of transition/hold semantics, especially the world-height-to-relative-height change at first horizontal arrival. Final completion/handover semantics remain to be defined separately. No automatic point advancement, no automatic fault recovery, and no bypass of existing safety or manual takeover. This live-reference requirement supersedes the previous frozen-leader requirement for future runtime only; static preview remains a mathematical illustration, not an executable flight plan. No runtime/control changes in this commit.

Step 4.4.3A CI [49988128201](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49988128201) completed with 24/25 whitelist entries passed. Three new test methods errored because tuple expectations were passed to the existing Vector3 assertion helper. Corrected only the three test call sites to use Vector3; no production behavior or assertion tolerance changes. Retain all 11 preview tests. Local acceptance still pending; next gate remains the Step 4.4.3A offline test, before any new CLI or session implementation.


## Step 4.4.3A closure and Step 4.4.3B — ground waypoint preview CLI (2026-12-17)

Operator WSL transcript at `877dfb9c09fac2928a7e7b7816ed98d65eed0f0a`: exact branch/SHA verified; 11/11 relative-preview tests passed, marker [PASS] RELATIVE WAYPOINT MODEL. [CI 49990116590](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49990116590) completed successfully (connector verified). Step 4.4.3A accepted as offline mathematical model only.

Step 4.4.3B adds repeatable `--waypoint X Y Z YAW` to scripts/relative_ground_preview.py, mutually exclusive with the legacy seven-value --preview. Explicit finite FLU meters and relative yaw degrees; zero/negative relative Z supported mathematically. Invalid declarations rejected before fleet connection. Existing no-preview and legacy preview paths retained. The report prints the count, ordered P1..PN relative FLU, world XYZ and relative/world yaw using one fresh ground snapshot. All existing ground interlocks and outgoing message behavior retained. No new sender, mode change, flight parameters, controller or safety changes. Three new synthetic parser/report tests in the existing whitelisted ground-preview test file (seven total). No SITL or Gazebo. This does not implement continuous live reference, mixed phase constraints, arrival/hold or execution.

Acceptance pending: updated ground-preview test file 7/7 PASS, then operator-selected display-only point list with both aircraft disarmed/on ground (propellers removed recommended). Verify count/order, relative and world values, both identities and TX statistics; markers STATIC RELATIVE WAYPOINT PREVIEW ONLY, [PASS] STATIC RELATIVE WAYPOINT PREVIEW, [PASS] DUAL GROUND SNAPSHOT. No assumption of clearance or flight authorization. Do not advance to live task session until evidence reviewed.


## Step 4.4.3B closure and Step 4.4.3C — real ground waypoint preview (2026-12-17)

Operator WSL transcript at `d05d895e145422cf28e4d5a370166ccac7b86534`: fast-forward from 877dfb9, branch/SHA verification passed, all seven ground-preview tests passed in 0.010 s, marker [PASS] RELATIVE WAYPOINT GROUND INTERFACE. [CI 49990443601](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49990443601) completed/success (connector verified). Step 4.4.3B accepted as offline interface verification only.

Next sole gate, Step 4.4.3C: reuse the unchanged ground-preview CLI with leader body_5, follower body_4, and multiple operator-selected display-only `--waypoint X Y Z YAW` arguments. Both aircraft remain disarmed, on ground, not Offboard; propellers removed recommended. Check fresh snapshot, declared waypoint count/order, relative FLU XYZ and yaw, independently recompute world endpoints from the observed leader position and heading, and review both TX statistics. Expect [PASS] STATIC RELATIVE WAYPOINT PREVIEW and [PASS] DUAL GROUND SNAPSHOT and successful exit. No setpoints, arming, mode changes or flight authorization. The program uses one snapshot, not continuous leader tracking. No flight coordinates or clearance inferred. The fixed seven-argument preview is not this gate. No executable changes or repeat offline regression required for this documentation-only closure. Actual ground test evidence pending.


## Step 4.4.3C closure — real multi-waypoint static preview (2026-12-17)

Operator transcript at `aaf1ca949215e04bad630cc9d6a52f745a7a8532` verified the SHA and all three preview rows, [PASS] STATIC RELATIVE WAYPOINT PREVIEW, [PASS] DUAL GROUND SNAPSHOT and successful process exit. [CI 49991672845](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49991672845) completed/success (connector verified). Input list shown in the preview and operator UI: (-1,-2,2,60), (-1,-3,2,60), (-3,-5,1,60); pasted command line truncated before the third row. Display-only values, not approved flight targets.

Leader body_5 world XYZ (-0.1028566584,0.5774946809,0.0020815760), yaw -0.240 deg printed; follower body_4 (-0.0880890638,-0.0022199089,0.0097532626), yaw 0.134 deg. Relative FLU (0.0171943805,-0.5796476867,0.0076716866), yaw 0.374 deg. Position/yaw receive ages 28.38/33.91 ms leader and 9.93/11.53 ms follower. Both reset counters 14. Each reported nine TX_HEARTBEAT, three TX_SET_MESSAGE_INTERVAL and 78 UDP_DATAGRAM receives; no control TX counters in supplied output. Initial TRANSFORM_INACTIVE resolved. Independent coordinate recomputation using yaw inferred from full-precision world target heading gives max component discrepancies below 2e-15 m for all three rows; rounded measured yaw agrees. This verifies arithmetic consistency, not physical accuracy to that precision. Ground snapshot only; not continuous timing, flight or clearance validation.

## Step 4.4.4A — mixed reference arithmetic illustration (pending)

Add pure illustrate_reference to existing formation/relative_preview.py. Four explicit modes: ALIGN_YAW holds supplied entry world XYZ; ASCEND holds entry world XY with leader-relative Z; TRANSIT uses leader-relative XY and explicitly supplied held world height; RELATIVE_XYZ uses leader-relative XYZ for descent and later points. All use explicit relative yaw. New illustrations accept a supplied leader pose per invocation, with common frame and distinct identity checks, finite values and mode-specific required inputs. Five additional unit tests use multiple mathematical poses, invalid inputs and independent expected coordinates. No acquisition, timestamps, capture logic, arrival detection, reference freshness, flight path, control or state machine added. The entry pose and held world height are caller-supplied illustrative values; no runtime capture or stage/wait transition semantics are implied. No changes to previous ground CLI or production control/safety. Next gate: targeted test_relative_preview.py, 16 methods expected. CI/local acceptance pending. No hardware connection required.


## Step 4.4.4A closure — mixed reference arithmetic (2026-12-17)

Operator WSL transcript at `5cd8a4dd8b5469b4cc0cd017fb129a57223cbea3`: branch/SHA verified, 16/16 relative preview tests passed in 0.005 s, marker [PASS] MIXED REFERENCE MODEL. [CI 49992430055](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49992430055) completed/success (connector verified). Accepted for pure mathematical illustration only.

## Step 4.4.4B — mixed sequence review and manual advancement (pending)

Add independent immutable MixedSequenceReview/MixedReviewStatus in formation/relative_sequence.py, preserving the previous SequenceReview unchanged. Review sequence: ALIGN_YAW, ASCEND, TRANSIT, DESCEND, then P1..PN (including zero subsequent waypoints as a model boundary). Active stage and next confirmable stage are separate. Synthetic arrival enters HOLDING without changing active stage or reference mode; only explicit matching confirmation advances one stage. For DESCEND and subsequent points, reference_mode remains RELATIVE_XYZ during the wait, consistent with operator option A. The initial three phases retain their own mixed reference modes during offline review; this is a provisional illustration convention, not a resolved real-flight transition policy. In particular, no capture or conversion of held height at arrival is implemented. Last synthetic arrival enters FINAL_HOLD (no automatic restart or handover); actual final-flight hold/exit policy remains open. Stop and fault latch, clear the review reference and reject advancement, including at final hold. No clocks, measurement validity, target generation, arrival detection, real control messages or flight authority; this module is not a runtime safety interlock. Six added tests in the already-whitelisted sequence file (11 total); no new SITL or hardware connections. Next sole gate: targeted offline sequence test; CI and local acceptance pending.


## Step 4.4.4B closure — manual mixed sequence review (2026-12-17)

Operator WSL transcript at `8b01dacf1c20f003f31da96e1927b0b444acc3e9`: verified SHA, 11/11 sequence tests passed in 0.004 s, marker [PASS] MIXED SEQUENCE STATE MACHINE. [CI 49993437329](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49993437329) completed/success (connector verified). Accepted as offline state-transition review, not flight control or arrival validation.

## Step 4.4.4C — mixed reference rehearsal integration (pending)

Add MixedReviewPlan and MixedReferenceRehearsal to existing offline modules. Immutable declaration uses common initial relative yaw, explicit positive upper offset, first horizontal offset, lower relative height and zero or more later RelativeWaypoint entries. Descent reuses first horizontal offset in this illustrative convention. Actual task constraints and descent/hold transition semantics remain subject to separate review. Bind synthetic entry pose and declared roles/frame. A mock ASCEND arrival requires an explicit finite hypothetical world height; store once for TRANSIT preview, not a real sensor capture. No automatic event generation. Preview uses active stage only and recomputes its display from each supplied leader pose during REVIEWING, HOLDING or FINAL_HOLD. No automatic advance on changed pose. Initial phase hold semantics remain provisional as in Step 4.4.4B. Invalid identity/frame/illustration rejects output and latches a synthetic fault; explicit stop/fault disable subsequent preview. Five new offline tests in existing whitelisted rehearsal file (13 total). No timestamps, real measurements, arrival detector, actual flight targets, path checks, runtime control or authority. No new network connections, flight controller or safety changes. Next sole gate: targeted test_relative_rehearsal.py, CI/local acceptance pending.


## Step 4.4.4C closure — mixed reference rehearsal integration (2026-12-17)

Operator WSL transcript at `920b3c92e573226f70008481cdbe768b5ea5f4f8`: exact SHA verified, 13/13 rehearsal tests passed in 0.022 s, marker [PASS] MIXED REFERENCE REHEARSAL. [CI 49993921476](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49993921476) completed/success (connector verified). Accepted only for offline mixed-reference display and manual review events; no actual arrival, capture or control validation.

## Step 4.4.5A — bounded continuous ground feedback observation (pending)

Reuse the existing disarmed ground snapshot checks and add mutually exclusive --observe-seconds (integer 1..120, a test duration bound, not a flight threshold). After the initial valid pair snapshot, inspect both ground states, transforms, position/yaw freshness and receive-time skew after every poll, with no recovery after observation failure. Track observed timestamp advances (not packet rates), maximum sampled receive ages, pair skew and check interval. Require at least one observed update of each stream and elapsed duration for completion; existing 100 ms observation limits unchanged, not flight-approved. Reset/identity changes and backwards timestamps reject the observation. Existing world-manager transform invalidation and ground interlocks remain active. Print periodic relative pose and statistics, then summary. No navigator, sender, mode changes, actual control, or new communication design. Keep single snapshot and legacy/static waypoint preview behavior. Five new tests in existing whitelisted ground-preview file (12 total); targeted offline gate first, then separate bounded ground test. CI/local acceptance pending. This is sampled observation, not proof of uninterrupted feedback or flight readiness; no actual hardware test performed in this commit.


## Step 4.4.5A closure and Step 4.4.5B — continuous dual ground feedback (2026-12-17)

Operator WSL transcript at `da784548b5433940c9a86f7567c3a64044f0a8a8`: exact SHA verified, all 12 ground-preview tests passed in 0.022 s, marker [PASS] CONTINUOUS GROUND OBSERVATION MODEL. [CI 49994351077](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49994351077) completed/success (connector verified). Step 4.4.5A accepted for offline interface behavior only.

Next sole gate, Step 4.4.5B: reuse unchanged `python -m scripts.relative_ground_preview --leader body_5 --follower body_4 --observe-seconds 30` with both aircraft disarmed, on ground and not Offboard; propellers removed recommended. Thirty seconds is a selected initial observation duration, not an approved flight limit. Acquire new initial valid snapshot, then check continuous observation completion, elapsed time >=30 s, positive observed timestamp advances for all four streams, sampled maximum position/yaw receive age and pair receive skew <=100 ms under existing observation criteria, no fault/reset/transform invalidation and only heartbeat/telemetry interval TX counters. Review max check gap as a diagnostic (no additional pass threshold configured), and distinguish observed timestamp advances from packet rate. Require OBSERVATION_SUMMARY complete=True failed=False, [PASS] CONTINUOUS DUAL GROUND OBSERVATION and successful exit. If any fault occurs, stop and retain output for review, do not automatically recover. No executable changes, no repeated offline or static waypoint tests, no actual flight commands, parameters or flight authorization. This sampled ground observation cannot establish uninterrupted feedback, synchronization or airborne readiness. Actual evidence pending.


## Step 4.4.5B — ground observation failed; diagnostic increment (2026-12-17)

Operator transcript at `e84f8c8548b27f9f6d467370ef14d2730d60279f` verified exact baseline; [CI 49994568184](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49994568184) completed/success (connector verified). Initial disarmed dual snapshot PASS, both reset counters 14. Continuous observation failed with YAW_STALE after 0.342763273 s of accepted samples, 106 checks, update counts 8/6/9/5 (leader position/yaw, follower position/yaw), respective max sampled receive ages 80.177016/77.828626/58.385596/98.716071 ms, pair skew 50.130214 ms, max check gap 5.451544 ms. No control TX counters in supplied output. Follower yaw suspected but not confirmed: previous summary excludes rejected sample, exception lacked vehicle name. Step 4.4.5B NOT accepted; no Offboard work or flight authorized.

Source review: read_yaw_feedback uses ATTITUDE Euler timestamp, not ATTITUDE_QUATERNION. Existing ground program requests estimator/odometry/landed-state streams, not ATTITUDE interval. Receive timestamps are ground userspace timestamps per UDP datagram, not sensor timestamps. No evidence yet distinguishing source rate, transport burst/gap or other receive-path factors. Do not infer root cause from counts or change thresholds. Diagnostic-only patch labels per-aircraft snapshot failures and includes both aircraft's position, ATTITUDE and quaternion timestamp/age/boot time in failure_detail, separate from accepted-sample statistics. No quaternion substitution, frequency/parameter changes, safety threshold changes or recovery. One new synthetic test (13 total ground-preview methods) covers both aircraft and stale Euler despite fresh quaternion. Next sole gate: targeted offline ground-preview test; then one explicitly instrumented ground observation, not blind retry. CI and local acceptance pending.


## Step 4.4.5B-DIAG — offline diagnostic acceptance and instrumented ground retry (2026-12-17)

Operator WSL transcript at `15c6cfccf1b77aac73fcd8a2b2aa9911a7551af3`: exact branch/SHA verified, all 13 ground-preview tests passed in 0.021 s, marker [PASS] GROUND FAILURE DIAGNOSTICS. [CI 49994875870](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49994875870) completed/success (connector verified). Diagnostic increment accepted offline only; Step 4.4.5B remains open.

Next sole gate: one instrumented disarmed ground observation with unchanged `python -m scripts.relative_ground_preview --leader body_5 --follower body_4 --observe-seconds 30`. Keep both aircraft on ground, disarmed, not Offboard; propellers removed recommended. No changes to thresholds, telemetry requests, firmware, parameters or yaw source. On failure retain complete failure_detail, traceback and both TX statistics; inspect named aircraft, ATTITUDE/ATTITUDE_QUATERNION receive ages and timestamps and position ages. A failed run is useful evidence, not acceptance. On success apply existing Step 4.4.5B criteria; one successful sample window does not establish that the prior intermittent fault is resolved. Do not repeat blindly or proceed to Offboard on the basis of this diagnostic-only gate. No executable changes in this documentation commit.


## Step 4.4.5B — instrumented 30-second ground observation passed (2026-12-17)

Operator transcript at `725b078e17e6ac48f93d24c4e0ca8b5e236f1b75` verified exact SHA. [CI 49995216630](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49995216630) completed/success (connector verified). Initial snapshot PASS, both reset counters 14. Final observation elapsed 30.000115422 s, 9518 successful checks, observed updates 900/600/900/600 (leader position/yaw, follower position/yaw), max sampled receive ages 76.334991/92.186483/72.219685/94.796092 ms respectively, max pair receive skew 80.696698 ms, max check gap 6.245987 ms, complete=True failed=False failure_detail=None. Each aircraft reported 308 TX_HEARTBEAT and three TX_SET_MESSAGE_INTERVAL; no control TX counter in supplied output. Both continuous observation and process completion PASS markers present. Accept Step 4.4.5B for this 30 s disarmed observation window, not uninterrupted feedback or airborne readiness.

Prior intermittent YAW_STALE remains unresolved; no failure sample in this successful run. Follower yaw age has only 5.203908 ms of margin to the unchanged 100 ms ground observation threshold, leader yaw 7.813517 ms. Observed updates approximate 30 Hz position and 20 Hz ATTITUDE yaw; not evidence of packet loss rate or source timing. No change to communication, yaw source, telemetry requests or flight thresholds.

Next sole gate: Step 4.4.5C, one longer 120 s disarmed ground exposure using the existing instrumented observer (same roles, same settings). This selected test duration is four times the previously accepted window, not a flight limit or a fix. Check same acceptance criteria and compare maxima; retain full failure_detail on first failure without automatic retry. If successful, record extended ground evidence separately, leave the earlier intermittent fault open, and review offline development prerequisites without treating any ground pass as approval for flight. No repeated offline tests, no new code or actual Offboard entry, no mode changes or aircraft control. Both aircraft remain on ground, disarmed, not Offboard; propellers removed recommended.


## Step 4.4.5C closure — extended disarmed ground observation (2026-12-17)

Operator transcript at `d9a38f8a3a3dc8464968f7e7f07b259c3a3757af` verified exact SHA; [CI 49995661791](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49995661791) completed/success (connector verified). Both initial reset counters 14. Final elapsed 120.000193792 s, 38096 successful checks, observed updates 3599/2399/3599/2400 (leader position/yaw, follower position/yaw), max sampled receive ages 80.964006/97.866386/86.416664/85.973513 ms, maximum pair receive skew 97.769433 ms, maximum check gap 6.96121 ms, complete=True failed=False failure_detail=None. Each aircraft reported 1198 TX_HEARTBEAT and three TX_SET_MESSAGE_INTERVAL; no control TX counters in supplied output. Both observation and process completion PASS markers present. Step 4.4.5C accepted for this disarmed ground window. Earlier intermittent YAW_STALE remains unresolved; no additional duration extension planned. Ground acceptance is not flight readiness or evidence of zero packet loss.

## Scope clarification — operator-supervised lightweight navigation (2026-12-17)

Operator states that strict synchronization/protection is not desired and that environmental safety is to be judged manually. Prioritize relative-navigation functionality, manual phase confirmation, and operator takeover over autonomous environment safety features. Do not expand into collision prediction, autonomous avoidance, geofencing, or complex safety management. Retain asynchronous independent state updates; simultaneous send/receive is not required. Four-stream receive skew is a diagnostic metric, not actual measurement synchronization; with the same nonnegative per-stream age bound its separate identical bound is mathematically redundant. Proposed runtime design should avoid redundant checks while retaining basic data validity, bounded freshness/loss handling, reset/transform invalidation, manual takeover and PX4 native failsafes. Ground observation limits are not flight-approved runtime thresholds. No existing checks or parameters changed by this documentation update. No authorization to operate with invalid or indefinitely stale feedback. The next development increment should be offline review of task session/entry capture and control ownership, not actual Offboard entry or flight. Actual transition, freshness policy, arrival and safe handover remain to be verified before real control integration.


## Step 4.4.6A — offline follower entry capture review (pending)

Baseline `d8f203ed4bcddaee739b725133da6e761c126b32` and [CI 49996350652](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49996350652) verified completed/success. Extended disarmed observation remains accepted; no new ground/communication tests. Existing controller navigation_session, waypoint_session and offboard_state_machine provide manual mode/session foundations; unchanged here.

Add EntryCaptureReview/EntryReviewPhase to offline relative_rehearsal.py. Synthetic Position observation and explicit hypothetical prestream annotation precede a supplied Offboard feedback. Capture the supplied follower IllustrativePose once at first observed confirmed Offboard, never the earlier Position pose; mode exit or operator stop latches, with historical entry retained but no recapture. Reject missing/inconsistent synthetic feedback and wrong role/frame. Five added tests (18 total in existing whitelisted rehearsal file), including connection of the recorded illustrative entry to existing ALIGN_YAW display math. No actual prestream, timing, acquisition, validated live samples, mode switching, control authority, transport, navigation sender, or environment safety management. No new numerical freshness policy, flight limits or changes to existing protections. The actual feedback/position association, prestream behavior, arrival and handover must still be reviewed before real control. The captured pose models the first observed confirmation, not the exact physical switching instant. Next sole gate: offline targeted rehearsal test and CI. Actual flight and new hardware tests are out of scope.


## Step 4.4.6A closure — synthetic follower entry capture (2026-12-17)

Operator WSL transcript at `0ec6dea26d8499a072d3c452452aab9f88504053`: exact SHA verified, 18/18 rehearsal tests passed in 0.021 s, marker [PASS] OFFBOARD ENTRY CAPTURE REVIEW. [CI 49996726635](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49996726635) completed/success (connector verified). Accepted for synthetic entry capture only.

## Step 4.4.6B — composed relative task session rehearsal (pending)

Add RelativeSessionRehearsal in the existing offline module, composing EntryCaptureReview and MixedReferenceRehearsal without replacing their stage logic. No mission is instantiated or previewed before first synthetic confirmed follower Offboard entry. Reuse the captured immutable entry once, explicit manual stage confirmation, hypothetical ascent-arrival world height, current-stage preview and final relative hold. Synthetic follower mode exit, invalid feedback or operator stop terminates both review layers, including during holds and at final hold; invalid leader illustration latches the composed review. No restart, no actual handover. Five integration tests (23 total in existing whitelisted file) cover the complete synthetic flow and terminal cases. No additional environment safety, telemetry synchronization, numeric freshness policy, real arrival decisions, transport, prestream implementation, flight controller modification or setpoint transmission. Initial phase hold semantics and final real-flight handover are still unresolved. Real feedback association and sender/control ownership remain separate future work; this is not authorization for flight. Next sole gate: targeted offline test and CI; no repeated ground tests.


## Step 4.4.6B closure — composed offline relative session (2026-12-17)

Operator WSL transcript at `debbad06c0d11a8847968f276bd41363d4bdc585`: exact SHA verified, 23/23 rehearsal tests passed in 0.026 s, marker [PASS] RELATIVE SESSION REHEARSAL. [CI 49997037776](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49997037776) completed/success (connector verified). Accepted for the synthetic session only.

## Step 4.4.7A — instantaneous relative arrival error review (pending)

Existing ArrivalDetector and YawArrivalDetector use absolute speed/rate and fixed targets; those stationary criteria must not be assumed appropriate for a moving leader. Add inspect_arrival and immutable RelativeArrivalReview to the composed offline session, reusing the current mixed-reference preview and shortest-angle yaw_error. Report horizontal, vertical and signed yaw error against the current target, using explicit synthetic tolerances supplied by the caller. No default flight tolerances, dwell/settling or synchronization assertion, no automatic arrival event or advancement. Re-evaluate during holds and final hold, even after a prior within-tolerance result. No absolute speed requirement for this instantaneous diagnostic. Tests cover moving leader and follower, stage-specific fixed axes, wrapped heading, error re-evaluation, invalid inputs and inactive session. Four new tests (27 total in existing whitelisted rehearsal file). No hardware, sender, flight controller, telemetry, safety policy or flight parameter changes; initial hold/transition and actual feedback integration remain unresolved. A within-tolerance result is only an instantaneous illustration, not a real stable arrival or permission to advance. Next gate: targeted offline regression and CI; no repeated communications test.


## Step 4.4.7A closure — instantaneous relative arrival review (2026-12-17)

Operator WSL transcript at `a8dda5278234a1bcf26824834bcab83f78db62d5`: exact SHA verified, 27/27 rehearsal tests passed in 0.034 s, marker [PASS] DYNAMIC RELATIVE ARRIVAL REVIEW. [CI 49997434227](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49997434227) completed/success (connector verified). Accepted for synthetic pose-error diagnostics only.

## Step 4.4.7B — existing setpoint interface dry-run (pending)

Source review: PointNavigator constructs fixed endpoint trajectories; WaypointNavigator prepares a new leg only after completed stationary hold; YawWaypointNavigator assumes fixed world yaw. Do not overwrite these targets every tick or bypass their existing guards. Reuse CoordinateTransform.world_to_local_position and world_to_local_yaw in RelativeSessionRehearsal.preview_local to inspect the active synthetic target in the supplied follower local frame. This is a display conversion only; no live transform association or control authorization. Four tests (31 total in the existing whitelisted rehearsal file) check independent coordinate/yaw results, inactive states, moving targets and manual holding/advancement through the actual existing SetpointStreamer with a memory-only recorder and synthetic clock, and original sender-failure/gap behavior. Streamer defaults in tests are not new flight parameters. The test harness explicitly stops the recorder; runtime ownership, prestream capture, continuous reference shaping, sender failure propagation to the session, real measurement validation and handover still require integration. No live sender, UDP, mode changes, real flight, new safety policy or changes to existing controller implementations. No new simulation environment. Next sole gate: targeted offline rehearsal test and CI.


## Step 4.4.7B closure — local reference and streamer interface (2026-12-17)

Operator WSL transcript at `dd049f3a5370d84a0667f4dedfa8281415ea9b6a`: initial remote tracking ref update collision recovered without force reset; exact SHA verified, 31/31 tests passed in 0.038 s, marker [PASS] RELATIVE SETPOINT INTERFACE. [CI 49997801896](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49997801896) completed/success (connector verified). Accepted only for offline interface compatibility.

## Step 4.4.8A — single memory-only stream/session integration (pending)

RelativeStreamRehearsal owns the existing RelativeSessionRehearsal and SetpointStreamer; only an internal list recorder is available, not a live sender. Synthetic Position poses supply prestream reference; mark synthetic prestream ready only after the existing scheduler confirms local duration/count. First observed synthetic Offboard after valid prestream records entry once. Before stage confirmation use captured entry pose, then existing stage previews and manual arrival/advancement, with final hold. Mode exit, stop, invalid feedback/reference, clock, send failure or excessive scheduler gap terminates the session and recorder without a further record. Four new tests (35 total in existing whitelisted rehearsal file) exercise full synthetic sequence and failures. This does not implement actual flight control, native Offboard FSM integration, validated feedback timestamps/association, real arrival, safe prestream/capture transition, command shaping or real handover. Existing synthetic ascent arrival height is retained for compatibility; actual transit-boundary height must be defined before real execution if the leader moves while waiting. No new numerical flight settings, no communication/safety-controller changes, no hardware or live sender. Next sole gate: targeted offline test and CI, then review actual integration prerequisites rather than new standalone review states.


## Step 4.4.8A closure — memory-only stream/session integration (2026-12-17)

Operator WSL transcript at `19b63cc55046b7c4025cc1c44a9381e906a38f3b`: exact SHA verified after remote tracking ref update collision, 35/35 rehearsal tests passed in 0.077 s, marker [PASS] RELATIVE STREAM SESSION. [CI 49998580630](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49998580630) completed/success (connector verified). Accepted for memory-only integration; no live control authority.

## Step 4.4.8B — transit-start world height capture (pending)

Resolve previous ascent-arrival capture ambiguity: ASCEND arrival is an annotation only; while waiting for manual TRANSIT confirmation its reference retains initial world XY and live leader Z + configured upper offset. At confirmation of TRANSIT supply the current synthetic follower IllustrativePose via transit_follower; verify its role and frame, capture its world Z exactly once, then retain that Z during transit and transit hold despite later leader/follower changes. DESCEND restores the existing leader-relative XYZ reference. Missing/wrong pose or duplicate/out-of-order confirmation leaves prior state unchanged. This replaces the offline ascent_world_height_m arrival argument; existing rehearsal callers/tests are migrated. One additional stream integration test (36 total) distinguishes earlier arrival height, later commanded height, and actual supplied transition pose; existing tests updated. This is a synthetic transition contract only, not a live measurement timestamp association, clearance check or real flight authority. The existing quintic position/yaw planners assume fixed endpoints; do not restart them each tick to track moving targets. Reference shaping, actual measurement capture at the operator event and native Offboard/control ownership remain future integration work. No new flight limits, no hardware, sender, communication or safety policy changes. Next sole gate: targeted offline test and CI. No repeat communication test.


## Scope pivot — restore existing absolute target entry (2026-12-17)

Operator identified scripts/run_uav_target.py as the preferred reuse baseline and reported Unexpected vehicle endpoint before navigation. At `545f68c02bbaeae1a420c0ca04d5f154b6c66137`, [CI 49999218172](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49999218172) passed; local Step 4.4.8B acceptance not supplied. Pause further rehearsal expansion. Existing absolute entry used hard-coded ground .23, body_4 .216 and body_5 .207 while config/vehicles.json contains .66, .28 and .42. Read IPs from the same selected configuration snapshot used to initialize FleetManager; retain original supported body names, SYS_ID, COMP_ID and local/remote port checks. No change to config, authorization, target bounds, mode handling, flight controller, trajectory or communication implementation. Add four offline endpoint tests to the reviewed CI whitelist. Next gate: targeted offline endpoint test and original CLI preview without --execute or --check-ground; no socket opening or flight. Actual connectivity and live execution not established by this fix.


## Runtime integration pivot (2026-12-17)

Operator requested progress on the actual dual-aircraft program, not additional rehearsal or repeated endpoint checks. Add controller/relative_navigator.py and scripts/run_uav_relative_target.py, using existing fleet/transform/Offboard FSM/streamer/guard/authorization and mixed-reference arithmetic. Explicit pair, relative heights, first XY and arbitrary subsequent waypoints; manual next with current error rechecked, capture transit Z at confirmation, continuous final hold, mode exit and sender failure stop. Reference slew limits bound commanded steps, not actual velocity/acceleration. Explicit runtime limits required; no invented flight settings. New entry is configured for live feedback and follower-only transmission, but real execution remains hard-locked pending integrated validation; no claim of flight readiness. Default CLI opens no socket. Actual source timestamp association and real handover must be reviewed before unlocking. Existing rehearsal and absolute target code unchanged. One integration test file added to CI; no repeated old hardware tests.


## Dynamic target frequency — 20 Hz (2026-12-17)

Operator selected a nominal 20 Hz target update and setpoint stream. Reuse the existing SetpointStreamer clock: each 50 ms send opportunity calculates XYZ + yaw from the latest valid leader/follower samples, with no historical target queue or intermediate-point arrival requirement. Continue checking feedback and mode exits on each fast poll; manual next events between send ticks are evaluated immediately, and only the current stage is used at the next deadline. The runtime polling timeout respects the next send deadline; missed periods are not burst-replayed. Actual timing is best effort in Python/WSL, not a hard real-time guarantee. A straight target moving at 0.5 m/s advances 0.025 m per nominal period; spacing is not a fixed distance threshold and also depends on leader rotation and offset. Existing reference slew, guards, and live-execution lock retained; no approved speed/tolerance/feedback age inferred. Two integration tests verify a 200 Hz synthetic feedback poll with 20 target computations and records over one second, 2.5 cm spacing, immediate mode exit and operator next between deadlines. Earlier runtime integration CI 50001238647 passed; no real flight validation claimed.


## Corrected tracking contract — measured-arrival 5 cm short waypoints (2026-12-17)

Supersedes the earlier assumption of unconditional new target points on every 20 Hz send. At the nominal 50 ms cycle, destination A is refreshed from the latest leader pose and current stage. One navigation point B is held until the measured follower reaches it; only then calculate B_next from the measured follower XYZ toward the latest A, with straight-line 3-D lookahead min(0.05 m, remaining distance). Do not advance from commanded reference arrival or queue points. Reuse explicit XY/Z tolerances with Euclidean short-point arrival capped at half the 5 cm step (2.5 cm); this cap is a design choice, not validated flight accuracy. Existing reference slew approaches B, and yaw remains independently updated from the current stage. Manual next between mission stages is unchanged and also requires short-point arrival. Position mode and initial entry hold retain existing behavior. Runtime displays destination, current point, generation count and measured point error. Two targeted tests cover lagging measured follower despite moving leader, subsequent measured-arrival replanning and endpoint clamping; existing 20 Hz test adapted. Existing flight lock, guards, communication and flight parameters unchanged. No claim of actual tracking rate, flight stability, or hard real-time timing. Earlier CI 50002075361 passed, but its prior tracking contract is superseded.


## First flight test configuration — disarmed ground leader (2026-12-17)

Operator selected a powered, disarmed leader on the ground, providing live position and yaw; only the follower would fly. Add explicit --leader-on-ground to the actual relative entry. Both preparation and active navigation retain valid independent pose/identity/transform/freshness checks. During hover preparation and the active session, the selected ground leader must have fresh heartbeat and landed feedback, armed=False, airborne=False and offboard=False; its manual flight mode need not be Position. The airborne leader path retains its original requirements. No commands to arm or change leader mode, no leader position targets; the existing follower-only sender, target guard, authorization and live-execution lock remain unchanged. Two targeted integration tests verify mode-specific feedback and CLI execution lock. Prior short-waypoint CI 50002689808 passed. Ground leader support does not validate actual follower flight, approve heights, or unlock transmission.


## Ground-leader flight preparation (2026-12-17)

Ground-leader mode CI 50003224111 passed. The live entry now supplies the actual follower world-position receive timestamp to RelativeNavigator; a short point cannot be declared reached from the same cached measurement used to generate it. Timestamp ordering is checked and existing per-pose freshness remains in force; receive timestamps are not a guarantee of synchronized source measurement time. Add --check-ground to the actual entry, using its existing pair preparation and current measured poses to print illustrative ascent/transit/descent/waypoint endpoints and existing bounds results. No navigator/sender is constructed in this mode; only existing heartbeat and telemetry interval requests. Preview does not establish airborne entry XY, measured transit Z, obstacle clearance, tracking performance, or RC handover. Execution remains locked; no limits or mission heights selected for operator. Two targeted tests cover cached position non-advancement and live preview arithmetic. No repeat communication endurance test.


## First ground-leader flight trial candidate (2026-12-17)

Operator local transcript at cc5008dd34ca96ad16363cb23fc1d830e53ae91c: actual disarmed body_5 WORLD (-0.0992836,0.5761226,0.0036514), body_4 (-0.0869063,-0.0030848,0.0100032); declared upper 1.3 m, first forward 0.5 m/left 0, lower 0.5 m, illustrative endpoints all bounds PASS, zero position targets both vehicles. CI 50003678618 completed/success. Operator subsequently changed initial relative yaw from 0 to 90 deg; no geometry change. Add explicit --flight-test mode limited to disarmed ground leader, four initial stages only, manual heading confirmation, explicit reference/arrival parameters and feedback receive-age <=200 ms. Trial speed/yaw reference maxima capped at the existing single-aircraft reference maxima 0.3 m/s and 30 deg/s, not actual speed or proven relative-flight limits. General --execute remains locked (RELATIVE_EXECUTION_VERIFIED=False); no false certification. Trial rechecks current endpoints before takeoff and at actual hover before prestream; rejects ascent below current hover. Preserve prior follower-only sender, RC mode handover, hover authorization, state validation, bounds, and native PX4 behavior. The trial mode is an explicit operator request, not a safety guarantee. Confirm safe space including swept airframe, working RC takeover and configured PX4 failsafe independently; use RC Position for normal handover. No actual flight results or new PX4 parameter changes. Two targeted tests cover explicit mode/limits and current endpoint recheck.
