import {dimensions} from './workbench'
import type {FlightDraft} from './useFlight'
import {tuningProblem} from './flightTuning'

export const validVisualSeconds=(seconds:number)=>
  Number.isFinite(seconds)&&seconds>=1e-9&&Number.isFinite(seconds*1e9)

export const hoverFields=[
  ['takeoff_height_m','Takeoff 离地高度','m','子机相对起飞前地面高度的判稳目标，仅用于 Takeoff。'],['takeoff_tolerance_m','Takeoff 高度容差','m','允许的高度偏差，须小于离地高度，超限重新判稳。'],
  ['hover_dwell_s','稳定时间','s','悬停须连续满足所有判据的时长，须小于起飞及悬停总窗口。'],['hover_max_speed_mps','最大速度','m/s','限制悬停时实测三维合速度，超限重新计时。'],
  ['hover_max_displacement_m','最大位移','m','距本次判稳首帧的最大三维距离，防止缓慢漂移。'],['hover_max_gap_ms','最大采样间隔','ms','相邻位置更新间隔，超限中断连续判稳。至少 1 ms。'],
  ['hover_max_age_ms','判稳位置帧龄','ms','悬停判稳、预发送和自动请求前复核位置。至少 1 ms，不能超过最大采样间隔。'],
  ['hover_yaw_max_age_ms','判稳航向帧龄','ms','悬停判稳和预发送时，距收到各机最新航向反馈最多可过多久。超时重新判稳。至少 1 ms。'],
  ['handover_max_age_ms','等待及切换位置帧龄','ms','已判稳等待和接管时复核最新位置，至少 1 ms。不会放宽全程反馈门限。'],
  ['handover_yaw_max_age_ms','等待及切换航向帧龄','ms','手动等待、自动请求后和实际切入 Offboard 时检查两机航向。切入时超时或请求后失稳会中止接管。至少 1 ms。'],
  ['offboard_wait_s','Offboard 切换窗口','s','进入等待切换阶段后允许切换的时间，超时停止发送。']
] as const
export const fields=[
  ['xy_tolerance_m','水平容差','m','实测与目标 XY 的平面距离上限。'],['z_tolerance_m','高度容差','m','实测与目标 Z 的绝对差上限。'],
  ['yaw_tolerance_deg','航向容差','°','实测与目标的最短航向差上限，设为 180° 或以上时，所有航向都在容差内。'],['dwell_s','连续稳定时间','s','中间点按两机新位置样本累计，可填 0。末点同时检查两机的新航向样本，必须大于 0。'],
  ['max_gap_ms','最大采样间隔','ms','相邻位置更新间隔，超限中断连续判稳。至少 1 ms。'],['max_age_ms','最大位置帧龄','ms','两机位置样本允许的年龄，过期重判。至少 1 ms。'],
  ['max_relative_speed_mps','最大相对速度','m/s','限制子机相对移动目标的三维速度，飞掠时不累计稳定时间。'],['max_relative_yaw_rate_deg_s','最大相对角速度','°/s','限制相对目标的航向误差变化速率，超限重判。']
] as const

export function flightProblem(draft:FlightDraft){
  const invalid=draft.tuning&&tuningProblem(draft.tuning)
  if(invalid)return invalid
  const u=draft.unload
  if(u){
    if(u.auto_hold_ms!==undefined&&(!Number.isFinite(u.auto_hold_ms)||!Number.isFinite(u.auto_hold_ms*1e6)||u.auto_hold_ms*1e6<1))
      return '板卡连续确认时长须为正数，且能换算为至少 1 纳秒。'
    if(!Number.isFinite(u.duration_s)||u.duration_s<.1||!Number.isFinite(u.duration_s*1e9))
      return '卸力时间不能短于 0.1 秒，启用时至少需要两个发送周期。'
    if(u.enabled&&Math.round(u.duration_s*1e9)<2*Math.round(1e9/(draft.tuning?.setpoint_hz??20)))
      return '卸力时间不能短于当前控制频率的两个发送周期。'
    if(!Number.isFinite(u.remaining_pct)||u.remaining_pct<=0||u.remaining_pct>=100)
      return '剩余推力须大于 0% 且小于 100%。'
  }
  const xyz=draft.xyz
  if(xyz){
    if(!validVisualSeconds(xyz.wait_s))
      return '等待 Tag 的时间须为正数，单位为秒。'
    if(!validVisualSeconds(xyz.duration_s))
      return '视觉闭环持续时间须为有限正数，且能换算为至少 1 纳秒。'
    if(!Number.isFinite(xyz.max_offset_mm)||xyz.max_offset_mm<=0)
      return '最大累计补偿须为有限正数，单位为 mm。'
    if(!Number.isFinite(xyz.max_error_mm)||xyz.max_error_mm<=0)
      return '视觉误差门限须为有限正数，单位为 mm。'
    if(xyz.target_mm[2]!=null&&xyz.target_mm[2]<=0)return '相机目标 Z 必须大于零。'
    if(xyz.camera_rpy_deg.some(a=>a!=null&&!Number.isFinite(a)))return '安装角须为有限数。'
    if(!Number.isFinite(xyz.yaw_target_deg))return 'Yaw 目标读数须为有限数。'
    if(xyz.yaw_enabled&&xyz.polarity[3]===1&&!xyz.yaw_verified)return '更改 Yaw 极性后请重新核对方向。'
    if(!xyz.yaw_enabled&&!xyz.enabled)return '末点至少保留一种视觉闭环。'
    if((xyz.enabled||xyz.verified)&&(!xyz.verified||!xyz.camera_rpy_deg.every(Number.isFinite)||
        !xyz.camera_axes.some(Boolean)||xyz.camera_axes.some((on,i)=>on&&!Number.isFinite(xyz.target_mm[i]))))
      return '请填完启用轴的目标读数和安装角，实测核对方向及极性后才能启用视觉 XYZ。'
    if(xyz.enabled&&!xyz.axes.some((on,i)=>on&&draft.points.at(-1)?.[dimensions[i][0]]!=='hold'))
      return '末点至少需要一个指定目标且启用精调的轴。'
  }
  const h=draft.hover
  if(h.hover_dwell_s<.001||!Number.isFinite(h.hover_dwell_s*1e9)||h.hover_dwell_s>=(draft.tuning?.hover_timeout_s??60))
    return '悬停稳定时间须至少为 0.001 秒并小于起飞及悬停总窗口。'
  if([h.hover_max_gap_ms,h.hover_max_age_ms,h.handover_max_age_ms,h.hover_yaw_max_age_ms,
      h.handover_yaw_max_age_ms].some(n=>n<1||!Number.isFinite(n*1e6)))
    return '悬停帧龄和最大采样间隔须至少 1 ms，且能换算为纳秒。'
  if(!validVisualSeconds(h.offboard_wait_s))return 'Offboard 切换窗口须能换算为至少 1 纳秒。'
  if(h.takeoff_tolerance_m>=h.takeoff_height_m)return 'Takeoff 高度容差须小于起飞高度。'
  if(!Object.values(h).every(n=>Number.isFinite(n)&&n>0)||h.hover_max_age_ms>h.hover_max_gap_ms)
    return '请检查悬停参数，判稳位置帧龄不能超过最大采样间隔。'
  for(const [i,p] of draft.points.entries()){
    const last=i===draft.points.length-1,a=p.arrival
    if(!p.name.trim()||dimensions.some(([k])=>p[k]!=='hold'&&!Number.isFinite(p[k]))||
       (last&&p.yaw==='hold'))
      return '请检查 P'+(i+1)+' 的名称和坐标，视觉末点需指定 Yaw。'
    if(!fields.every(([k])=>Number.isFinite(a[k])&&(a[k]>0||k==='dwell_s'&&!last&&a[k]===0))||
       [a.max_gap_ms,a.max_age_ms].some(v=>v<1||!Number.isFinite(v*1e6))||
       (a.dwell_s>0&&!validVisualSeconds(a.dwell_s)))
      return '请检查 P'+(i+1)+' 的判稳门限。视觉末点的稳定时间必须大于 0。'
  }
  return ''
}
