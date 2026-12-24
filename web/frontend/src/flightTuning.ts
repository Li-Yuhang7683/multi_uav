// Live controls only. Initial values come from the service or the saved plan.
type Control={key:string,label:string,unit:string,help:string,min?:number}
export const navigationGroups=[
  {page:'link',title:'飞控状态时效',items:[
    {key:'heartbeat_timeout_ms',label:'心跳超时',unit:'ms',help:'任一机 HEARTBEAT 超时即结束任务。约每秒回传一次，门限太小可能把正常间隔判为失联。'},
    {key:'landed_timeout_ms',label:'着陆状态超时',unit:'ms',help:'在地或在空证据可使用多久。预发送后超时会停发。仍解锁时若飞控报告在地，会立即退出，包括卸力期间。'},
    {key:'estimator_timeout_ms',label:'估计器状态超时',unit:'ms',help:'ESTIMATOR_STATUS 过期即停发。位置、速度或姿态有效标志异常仍立即生效。'},
    {key:'reset_timeout_ms',label:'里程计超时',unit:'ms',help:'ODOMETRY 重置计数的最大帧龄。过期会阻断坐标激活或中断任务，位置消息无法代替。'}
  ]},
  {page:'link',title:'飞行中 EKF 重置',items:[
    {key:'reset_position_m',label:'重置位置跳变',unit:'m',min:.000001,help:'重置前后相邻里程计位置的三维距离，含采样期间的实际位移。超过门限即停发。'},
    {key:'reset_yaw_deg',label:'重置航向跳变',unit:'°',help:'重置前后最短航向差的绝对值。即使位置连续，航向跳变超限仍停发。'},
    {key:'reset_pair_gap_ms',label:'重置前后帧间隔',unit:'ms',help:'重置前后两帧的飞控采样间隔与电脑接收间隔都须通过。数据不全、乱序或超限则停发。'}
  ]},
  {page:'entry',title:'任务准备',items:[
    {key:'prepare_timeout_s',label:'地面连接准备超时',unit:'s',help:'从双机初始化开始，等待状态齐全和坐标转换就绪。到期失败。准备通过后的人工核对不限时。'},
    {key:'hover_timeout_s',label:'起飞及悬停总窗口',unit:'s',help:'从启动复核通过、创建飞行日志后开始，包含人工起飞及判稳。到期未通过则结束。'},
    {key:'auto_confirm_s',label:'自动切换确认超时',unit:'s',help:'自动请求只发一次。须在此时限和剩余切换窗口内收到新的 Offboard 心跳，超时停发。'}
  ]},
  {page:'entry',title:'Offboard 预发送',items:[
    {key:'prestream_duration_s',label:'预发送最短时长',unit:'s',help:'第一条至最近一条成功发送的时间跨度，须大于 1 秒，并同时达到最低次数。'},
    {key:'prestream_count',label:'预发送最低次数',unit:'次',min:1,help:'本机成功发出的指令数，填正整数。达到次数不代表飞控已全部收到。'},
    {key:'prestream_timeout_s',label:'预发送超时',unit:'s',help:'首次悬停合格后开始计时。在时长及次数满足前超时，或提前切入 Offboard，都会停发。'}
  ]},
  {page:'entry',title:'网页操作时效',items:[
    {key:'ground_review_ms',label:'启动确认快照时效',unit:'ms',help:'一键启动时，页面地面状态快照允许的最大年龄。超时只拒绝本次确认，需取得更新的状态。'},
    {key:'trim_review_ms',label:'微调快照时效',unit:'ms',help:'航点或视觉目标微调从快照到实际取用的期限。过期或阶段改变则丢弃，不跨点执行。'}
  ]},
  {page:'motion',title:'子机控制指令',items:[
    {key:'setpoint_hz',label:'控制指令发送频率',unit:'Hz',help:'预发送、定点、航线、视觉修正和卸力共用的目标发送频率，须大于 2 Hz 且周期不超过视觉积分间隔上限。按默认 200 ms 计算，最低 5 Hz。'},
    {key:'send_gap_ms',label:'最大发送间隔',unit:'ms',help:'从启动到首发、或相邻两次成功发送允许的最长间隔。须长于一个周期，超限停发。本机门限不会改变 PX4 失联保护。'},
    {key:'speed',label:'轨迹合速度上限',unit:'m/s',help:'限制 XYZ 参考点每秒移动的三维距离。跟随母机移动和航点微调也受影响，实际飞行速度由飞控响应决定。'},
    {key:'yaw_rate',label:'轨迹航向速率上限',unit:'°/s',help:'限制参考航向沿最短角度转动的速度。视觉补偿还受单独的修正速率限制。'}
  ]},
  {page:'motion',title:'接管后首次保持',items:[
    {key:'entry_xy_m',label:'首次保持水平容差',unit:'m',help:'以切入 Offboard 的子机实测位置为锚点。水平偏差超限时继续保持，暂不进入 P1。'},
    {key:'entry_z_m',label:'首次保持高度容差',unit:'m',help:'相对接管高度允许的绝对偏差。进入 P1 后按该航点设置判稳。'},
    {key:'entry_yaw_deg',label:'首次保持航向容差',unit:'°',help:'接管后新测航向与入场航向的最短角度差，超限时暂不开始第一段。'}
  ]},
  {page:'final',title:'末点航向反馈',items:[
    {key:'final_yaw_max_age_ms',label:'末点最大航向帧龄',unit:'ms',min:1,help:'从本机收到每架飞机最新一次航向反馈到当前的时间。任一机超限，末点重新判稳。'},
    {key:'final_yaw_max_gap_ms',label:'末点最大航向采样间隔',unit:'ms',min:1,help:'同一架飞机前后两次航向反馈的接收间隔。即使最新一帧刚到，间隔超限也要重新判稳。'}
  ]},
  {page:'capture',title:'夹持确认与请求时限',items:[
    {key:'unload_review_ms',label:'夹持快照时效',unit:'ms',help:'夹持确认使用的页面快照须比这个期限更新。过期或阶段变化后确认失效。'},
    {key:'unload_request_ms',label:'卸力请求有效期',unit:'ms',help:'人工确认或板卡连续确认达标后，须在期限内进入发送周期。板卡事件间隔或信号年龄超限也须重新收到 false。同一次 true 不会重试。'},
    {key:'thrust_age_ms',label:'推力指令帧龄',unit:'ms',help:'卸力前检查子机 ATTITUDE_TARGET 的接收年龄与按姿态时间推算的年龄。过旧时禁止卸力。'},
    {key:'thrust_attitude_age_ms',label:'卸力前姿态帧龄',unit:'ms',help:'对照推力时间时允许使用的最新 ATTITUDE 年龄。过期禁止卸力，航向反馈超时仍独立检查。'},
    {key:'thrust_skew_ms',label:'姿态与推力时间差',unit:'ms',help:'按子机启动时钟对齐姿态和推力样本。两者时间差绝对值超过门限时拒绝卸力。'}
  ]},
  {page:'capture',title:'卸力后的接管保护',items:[
    {key:'unload_displacement_m',label:'夹持后位移门限',unit:'m',help:'与开始卸力时比较三维位移。地面看子机世界位置，空中看母机前左上坐标系下的相对位置，随母机航向旋转。超限冻结上次推力指令并锁定接管。'},
    {key:'unload_takeover_s',label:'卸力异常接管时间',unit:'s',help:'从首次进入 UNLOAD_TAKEOVER 起计时，到期停发。正常低推力保持不计此时限，失联、退出模式和上锁仍会更早结束。'}
  ]}
] as const satisfies readonly {page:string,title:string,items:readonly Control[]}[]

export const tuningGroups=[
  {page:'timing',title:'两机飞控反馈',items:[
    {key:'position_age_ms',label:'位置反馈门限',unit:'ms',help:'两机分别检查最近一次位置反馈。任一飞机超时会中止任务。'},
    {key:'yaw_age_ms',label:'航向反馈门限',unit:'ms',help:'两机分别检查最近一次航向反馈。即使位置正常，航向超时也会中止任务。'}
  ]},
  {page:'timing',title:'视觉帧时效',items:[
    {key:'vision_rx_ms',label:'本机等待',unit:'ms',help:'从电脑收到最新帧到使用该帧的时间。超时报 STALE_TARGET。'},
    {key:'vision_age_ms',label:'等待加积压',unit:'ms',help:'本机等待加同一连接内估算的相对积压。超时报 STALE_BACKLOG。有采集时钟时检查总帧龄上界。'},
    {key:'vision_gap_ms',label:'相邻帧间隔',unit:'ms',help:'相邻两次接收的时间差。超限记为 RECEIPT_GAP，即使新帧已到也会中断连续性。'}
  ]},
  {page:'timing',title:'视觉板卡 SSE 连接',items:[
    {key:'sse_timeout_s',label:'网络超时',unit:'s',min:.001,help:'建立连接或等待网络读取的超时时间。超过后断开，独立于帧时效检查。'},
    {key:'sse_reconnect_s',label:'重连间隔',unit:'s',min:.001,help:'连接中断后等待多久再请求数据。重连不会自动恢复已锁定的控制。'}
  ]},
  {page:'control',title:'视觉 Yaw 补偿',items:[
    {key:'gain_per_s',label:'Yaw 增益',unit:'1/s',help:'将滤波后的角度误差转换为修正速率。增大后修正更快。'},
    {key:'filter_tau_s',label:'Yaw 滤波时间常数',unit:'s',min:.25,help:'越大越平滑，对新航向读数的响应越慢。'},
    {key:'deadband_deg',label:'Yaw 死区',unit:'°',min:.5,help:'滤波后的误差在此范围内时停止累加补偿。设为 180° 或以上时，全部航向误差都落在死区内。'},
    {key:'max_yaw_rate_deg_s',label:'Yaw 修正速率上限',unit:'°/s',help:'限制每秒可增加或减少的航向补偿。'},
    {key:'max_offset_deg',label:'Yaw 累计补偿上限',unit:'°',help:'限制相对原目标航向的累计修正角。航向按 360° 循环，超过 180° 后仍可能继续累加。'},
    {key:'yaw_no_progress_s',label:'Yaw 限幅无改善时间',unit:'s',help:'达到限幅后，连续新帧仍要求同向修正且误差没有改善，达到此时间请求接管。'}
  ]},
  {page:'control',title:'视觉 XYZ 补偿',items:[
    {key:'xyz_gain_per_s',label:'XYZ 增益',unit:'1/s',help:'将滤波后的位置误差转换为修正速度。只在启用 XYZ 时生效。'},
    {key:'xyz_filter_tau_s',label:'XYZ 滤波时间常数',unit:'s',help:'越大越能抑制读数抖动，位置修正响应越慢。'},
    {key:'xyz_deadband_mm',label:'XYZ 死区',unit:'mm',help:'滤波后的合成误差在死区内时不再累加位移。不能大于达标容差。'},
    {key:'xyz_max_rate_mm_s',label:'XYZ 合速度上限',unit:'mm/s',help:'限制三轴合成视觉补偿速度。航线本身的速度不变。'},
    {key:'xyz_tolerance_mm',label:'XYZ 达标容差',unit:'mm',help:'用原始合成误差判定达标。累计补偿已到上限且误差超过容差时请求接管。'},
    {key:'xyz_dwell_s',label:'XYZ 达标持续时间',unit:'s',help:'误差连续处于容差内多久显示达标。不会自动确认夹持。'}
  ]},
  {page:'control',title:'闭环保护',items:[
    {key:'integration_gap_ms',label:'积分间隔上限',unit:'ms',min:50,help:'两次有效更新相隔过久时重置滤波并跳过本步积分。恢复判稳时，相邻合格新帧间隔和本机等待也须在此范围内。'},
    {key:'tracking_limit_m',label:'末点跟踪偏差门限',unit:'m',help:'首次等待 Tag、视觉闭环和等待恢复时，子机实测位置与上一条发送参考的距离超限即请求接管。'},
    {key:'takeover_timeout_s',label:'接管保持时间',unit:'s',help:'进入 TAKEOVER_HOLD 后保持实测位姿的最长时间，到期停发。丢标后继续跟随补偿后的相对末点，等待视觉恢复不受此限制。夹持后的接管时间在「抓取后卸力」独立设置。'}
  ]},
  ...navigationGroups
] as const satisfies readonly {page:string,title:string,items:readonly Control[]}[]

export type TuningPage=(typeof tuningGroups)[number]['page']
export type FlightTuning=Record<(typeof tuningGroups)[number]['items'][number]['key'],number>
export type TuningItem=Control & {key:keyof FlightTuning}

export function minimumPrestreamNs(values:FlightTuning){
  const period=Math.round(1e9/values.setpoint_hz)
  return period*Math.max(values.prestream_count-1,Math.ceil(Math.round(values.prestream_duration_s*1e9)/period))
}

export function tuningProblem(values:FlightTuning){
  const expanded='setpoint_hz' in values
  for(const group of tuningGroups){
    if(!expanded&&group.page!=='timing'&&group.page!=='control')continue
    for(const item of group.items as readonly TuningItem[]){
      const v=values[item.key]
      if(!Number.isFinite(v)||v<=0)return item.label+'须为有限正数。'
      if(item.min!=null&&v<item.min)return item.label+'不能小于 '+item.min+' '+item.unit+'。'
    }
  }
  if(expanded){
    for(const group of navigationGroups)for(const {key,label} of group.items){
      const scale=key.endsWith('_ms')?1e6:key.endsWith('_s')?1e9:0
      if(scale&&(values[key]*scale<1||!Number.isFinite(values[key]*scale)))return label+'超出计时范围。'
    }
    if(!Number.isSafeInteger(values.prestream_count))return '预发送次数须为正整数。'
    if(values.setpoint_hz<=2)return '控制频率须大于 2 Hz。'
    const period=Math.round(1e9/values.setpoint_hz),gap=Math.round(values.send_gap_ms*1e6)
    if(1e9/values.setpoint_hz<=.5)return '发送周期须能表示为正整数纳秒。'
    if(gap<=period)return '最大发送间隔须大于一个控制周期。'
    if(period>values.integration_gap_ms*1e6)return '控制周期不能超过视觉积分间隔上限，请提高频率或在「视觉闭环参数」中调整积分间隔。'
    if(Math.round(values.prestream_duration_s*1e9)<=1e9)return '预发送时长须大于 1 秒。'
    if(Math.round(values.prestream_timeout_s*1e9)<=minimumPrestreamNs(values))
      return '预发送超时须大于按当前频率完成时长和次数所需的时间。'
  }
  if(values.xyz_deadband_mm>values.xyz_tolerance_mm)return 'XYZ 死区不能大于达标容差。'
  if([values.vision_rx_ms,values.vision_age_ms,values.vision_gap_ms,values.integration_gap_ms].some(v=>v*1e6<1||!Number.isFinite(v*1e6)))
    return '视觉帧时限须能换算为至少 1 纳秒。'
  if([values.takeover_timeout_s,values.yaw_no_progress_s].some(v=>v<1e-9||!Number.isFinite(v*1e9)))
    return '保护时间须能换算为至少 1 纳秒。'
  return ''
}
