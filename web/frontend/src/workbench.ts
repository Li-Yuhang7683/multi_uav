import type {EditBase,Plan} from './planEdits'
import type {FlightTuning} from './flightTuning'

export type Pose = {x:number, y:number, z:number, yaw:number}
export type PointArrival = {
  xy_tolerance_m:number,z_tolerance_m:number,yaw_tolerance_deg:number,dwell_s:number,
  max_gap_ms:number,max_age_ms:number,max_relative_speed_mps:number,max_relative_yaw_rate_deg_s:number
}
export type FlightHover = {
  takeoff_height_m:number,takeoff_tolerance_m:number,
  hover_dwell_s:number,hover_max_speed_mps:number,hover_max_displacement_m:number,
  hover_max_gap_ms:number,hover_max_age_ms:number,handover_max_age_ms:number,offboard_wait_s:number
  hover_yaw_max_age_ms:number,handover_yaw_max_age_ms:number
}
export type Point = {name:string,arrival?:PointArrival} & Record<keyof Pose,number|'hold'>
export type Vehicle = string
export type Role = 'leader'|'follower'
export type Triple = [number,number,number]
export type FlightXYZ = {
  wait_s:number,duration_s:number,limit_wait?:boolean,limit_duration?:boolean,
  max_offset_mm:number,max_error_mm:number,
  enabled:boolean,verified:boolean,axes:boolean[],
  polarity:number[],camera_axes:boolean[],yaw_enabled:boolean,yaw_target_deg:number,yaw_verified:boolean,
  target_mm:(number|null)[],camera_rpy_deg:(number|null)[]
}
export type Flags = [boolean,boolean,boolean]
export type PositionSample = {
  axes:Flags,offset_mm:Triple,measured_mm:Triple|null,target_mm:Triple|null,
  error_mm:Triple|null,error_norm_mm:number|null,filtered_mm:Triple|null,
  aligned:boolean,stable_s:number,saturated:boolean,status:string
}
export type Aircraft = {
  role:Role, label:string,
  ip:string, sys_id:number, comp_id:number, local_port:number, remote_port:number,
  enabled:boolean, frame_check:string|null
}
export type FrameOptions={known:Record<string,string|null>,shared:string|null}
export type UnloadSettings={enabled:boolean,duration_s:number,remaining_pct:number,auto_hold_ms?:number}
export const PROFILE_VERSION=11
export type Profile = {
  version:typeof PROFILE_VERSION, leader:Vehicle, follower:Vehicle,
  ground:{ground_ip:string, source_system_id:number, source_component_id:number, heartbeat_rate_hz:number},
  aircraft:Record<Vehicle,Aircraft>, points:Point[],
  flight_hover?:FlightHover,flight_xyz?:FlightXYZ,flight_unload?:UnloadSettings,flight_tuning?:FlightTuning,
}
export type State = {
  flight_busy?:boolean,revision:number,warning:string,base:EditBase,plan:Plan,
  profile:Profile,preview:Record<Role,Pose>
}

export function checkedState(state:State){
  if(state.profile?.version!==PROFILE_VERSION||!state.base||!state.plan)
    throw new Error('方案服务版本不匹配，请核对服务版本并刷新工作台')
  return state
}

export const roles=['leader','follower'] as const
export const roleName:Record<Role,string>={leader:'母机',follower:'子机'}
export const dimensions=[['x','X 前'],['y','Y 左'],['z','Z 上'],['yaw','Yaw']] as const
export function copy<T>(v:T):T {return JSON.parse(JSON.stringify(v))}
export const rad = Math.PI/180
export function wrap(v:number){return ((v+180)%360+360)%360-180}
export function number(v:number){return Number.isFinite(v)?v:0}
export function fmt(v:number, n=2){return Math.abs(v)<.5*10**-n?(0).toFixed(n):v.toFixed(n)}
export function distance(a:Pose,b:Pose){return Math.hypot(a.x-b.x,a.y-b.y,a.z-b.z)}
export function ordinal(i:number){return String(i+1).padStart(2,'0')}

export function relativeToWorld(a:Pose,p:Pose):Pose {
  const c=Math.cos(a.yaw*rad),s=Math.sin(a.yaw*rad)
  return {x:a.x+c*number(p.x)-s*number(p.y),y:a.y+s*number(p.x)+c*number(p.y),
          z:a.z+number(p.z),yaw:wrap(a.yaw+number(p.yaw))}
}

export function worldToRelative(a:Pose,b:Pose):Pose {
  const c=Math.cos(a.yaw*rad),s=Math.sin(a.yaw*rad)
  const x=b.x-a.x,y=b.y-a.y
  return {x:c*x+s*y,y:-s*x+c*y,z:b.z-a.z,yaw:wrap(b.yaw-a.yaw)}
}

// Planning assumes exact arrivals. Once running, the server resolves holds
// from actual measurements, including arrival tolerance.
export function previewTargets(leader:Pose,entry:Pose,points:Point[]):Pose[]{
  return points.map(point=>{
    const relative=worldToRelative(leader,entry)
    for(const [k] of dimensions){
      const value=point[k]
      if(value!=='hold')relative[k]=number(value)
    }
    const target=relativeToWorld(leader,relative)
    if(point.x==='hold'&&point.y==='hold'){target.x=entry.x;target.y=entry.y}
    if(point.z==='hold')target.z=entry.z
    if(point.yaw==='hold')target.yaw=entry.yaw
    entry=target
    return target
  })
}

const ipv4=(value:string)=>typeof value==='string'&&value.split('.').length===4&&
  value.split('.').every(v=>/^(0|[1-9]\d{0,2})$/.test(v)&&Number(v)<=255)

const id=(n:number,max=255)=>Number.isInteger(n)&&n>0&&n<=max

export function checkAircraft(p:Profile,key:string,a:Aircraft,original?:string){
  if(!/^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$/.test(key))return '飞机编号须以字母或数字开头，可含下划线、点和短横线，最多 64 位。'
  if(key==='hasOwnProperty')return 'hasOwnProperty 是界面保留名称，请换一个飞机编号。'
  if(a.label.length>32)return '显示名称最多 32 个字符。'
  if(!roles.includes(a.role))return '请选择飞机角色。'
  if(key!==original&&Object.hasOwn(p.aircraft,key))return '飞机编号 '+key+' 已存在。'
  if(!ipv4(a.ip))return '请填写 '+key+' 的有效 IPv4 地址。'
  if(!id(a.comp_id)||!id(a.sys_id))return key+' 的系统 ID 和组件 ID 应为 1–255 的整数。'
  if(a.sys_id===p.ground.source_system_id)return key+' 的系统 ID 与地面电脑重复。'
  if(!id(a.remote_port,65535)||!id(a.local_port,65535))return key+' 的端口应为 1–65535 的整数。'
  for(const [name,b] of Object.entries(p.aircraft)){
    if(name===original)continue
    if(b.sys_id===a.sys_id)return key+' 与 '+name+' 的系统 ID 重复。'
    if(b.local_port===a.local_port)return key+' 与 '+name+' 的电脑本地端口冲突。'
    if(b.ip===a.ip&&b.remote_port===a.remote_port)return key+' 与 '+name+' 的飞机 IP 和远端端口组合重复。'
  }
  return ''
}

export function checkProfile(p:Profile) {
  if(!ipv4(p.ground.ground_ip))return '请检查电脑 IPv4 地址'
  if(!id(p.ground.source_component_id)||!id(p.ground.source_system_id)||!(p.ground.heartbeat_rate_hz>0))return '请检查电脑 ID 和心跳频率'
  if(p.leader===p.follower||roles.some(role=>p.aircraft[p[role]]?.role!==role))return '请分别指定一架母机和一架子机。'
  for(const [key,a] of Object.entries(p.aircraft)){
    const problem=checkAircraft(p,key,a,key)
    if(problem)return problem
  }
  if(!p.points.length)return '至少保留一个航点'
  for(const [i,v] of p.points.entries()){
    if(!v.name.trim()||dimensions.some(([k])=>v[k]!=='hold'&&!Number.isFinite(v[k])))
      return '请检查航点 '+ordinal(i)+' 的名称、坐标及航向'
  }
  return ''
}
