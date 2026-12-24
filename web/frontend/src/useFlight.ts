import {computed,onMounted,onUnmounted,ref,shallowRef,watch} from 'vue'
import {checkedState,copy,previewTargets,roles,type Role,type FlightHover,type PointArrival,type Point,type Pose,type State} from './workbench'
import {sameBase,type EditBase} from './planEdits'
import type {FlightXYZ,FrameOptions,PositionSample,Triple,UnloadSettings} from './workbench'
import {displayLifetime,type VisionPreview} from './visionSource'
import type {FlightTuning} from './flightTuning'

type Aircraft=Pose & {mode:string,armed:boolean,airborne:boolean|null,position_ms:number,yaw_ms:number}
type Link={sys_id:number,comp_id:number,ip:string,remote_port:number,local_port:number}
type LeaderMode='ground'|'airborne_position'
type OffboardMode='manual'|'auto'
type UnloadMode='manual'|'auto'
type HandoverRecord={name:string,verified:boolean,source:'manual'|'project'|'pending'|'revoked'|'changed'|'blocked',
  at:string|null,problem:string}
export type HandoverBook={base:EditBase,revision:string,warning:string,aircraft:Record<string,HandoverRecord>,frames:FrameOptions|null}
type CsvStats={written:number,dropped:number,error:boolean,error_detail?:string|null}
type FlightLog={
  folder:string,name:string,started_at:string,elapsed_s:number|null,status:'OPEN'|'CLOSED',
  last_phase:string|null,waypoint:number|null,exit_mode:string|null,exit_reason:string|null,exit_message:string,
  takeover_reason:string|null,takeover_message:string|null,takeover_detail:string|null,
  stop_request:string|null,csv:CsvStats|null,warning:string|null
}
export type Session={
  leader_mode?:LeaderMode,
  unload_frame?:'WORLD_FLU'|'LEADER_FLU'|null,airborne_unload_authorized?:boolean,
  unload_mode?:UnloadMode,auto_unload_authorized?:boolean,auto_unload_state?:string|null,
  child_power_off?:boolean|null,child_power_off_ms?:number|null,
  offboard_mode?:OffboardMode,offboard_requested?:boolean,
  entry_yaw_limit_ms?:number|null,
  hover_pair?:Record<Role,{ready:boolean,stable_s:number,reason:string}>|null,
  pair?:Record<Role,Link & {name:string,airframe:string}>,
  visual_targets?:(number|null)[],visual_axes?:boolean[],
  id:string,review:string|null,base:EditBase,name:string,points:Point[],phase:string,active:number,age_ms:number|null,
  leader?:Aircraft,follower?:Aircraft,reference?:Pose,target?:Pose,completed?:Pose[],
  lift_m?:number|null,awaiting_in_air?:boolean,
  xyz?:FlightXYZ,xyz_status?:PositionSample|null,tag_xyz_mm?:Triple|null,tag_xyz_reason?:string,
  stamp:number,arrivals:PointArrival[],offsets?:number[],
  trim:{pending:boolean,revision:number,result:string},
  unload?:UnloadSettings,unload_review?:string|null,unload_issue?:string|null,thrust_sample?:number|null,
  capture?:{pending:boolean,result:string},
  unload_status?:{phase:string,source?:'manual'|'board',initial:number,target:number,command:number|null,elapsed_s:number,displacement_m:number}|null,
  arrival?:{reason:string,stable_s:number,speed:number|null,rate:number|null,yaw_gap_ms?:Record<Role,number|null>},
  recovery?:{cause:string,issue:string,frames:number,minimum_frames:number,stable_s:number,required_s:number,
    elapsed_s:number,goal:Pose}|null,
  reason?:string,takeover_detail?:string,remaining_s?:number,stable_s?:number,can_start?:boolean,released:boolean,cancel_pending:boolean,
  sse?:boolean,tag_reason?:string,tag_age_ms?:number,raw_error_deg?:number,
  tag_backlog_ms?:number|null,tag_capture_age_ms?:number|null,tag_gap_ms?:number|null,
  settings:FlightHover & FlightTuning & {speed:number,yaw_rate:number,tolerance:number[],feedback_age_ms?:number,wait_s:number,duration_s:number,
    limit_wait?:boolean,limit_duration?:boolean,
    tag_id:number,vision_sign:number,gain_per_s:number,max_yaw_rate_deg_s:number,max_offset_deg:number},
  vision?:{sent:number,max_send_gap_ms:number,tracking_error_m:number,target_error_m:number,
           vision_offset_deg:number,vision_reason:string,final_progress:string,yaw_limit_progress:string},
  log:string|null,csv?:CsvStats|null,log_warning?:string|null
}
export type Defaults={hover:FlightHover,intermediate:PointArrival,final:PointArrival,xyz?:FlightXYZ,unload?:UnloadSettings,tuning?:FlightTuning}
type Status={generation:string,busy:boolean,session:Session|null,defaults?:Defaults,airframes?:Record<string,Link>,
  leader_modes?:LeaderMode[],offboard_modes?:OffboardMode[],unload_modes?:UnloadMode[],vision_preview?:VisionPreview|null,
  flight_logs?:FlightLog[]|null,handover?:HandoverBook|null}
export type FlightDraft={hover:FlightHover,points:(Point & {arrival:PointArrival})[],xyz?:FlightXYZ,unload?:UnloadSettings,tuning?:FlightTuning}

export function flightDraft(s:State,d:Defaults):FlightDraft {
  const prior=s.profile.flight_xyz
  return copy({hover:{...d.hover,...s.profile.flight_hover},
    tuning:d.tuning?{...d.tuning,...s.profile.flight_tuning}:undefined,
    unload:d.unload?{...d.unload,...s.profile.flight_unload}:undefined,
    xyz:d.xyz&&prior?{...d.xyz,...prior,camera_axes:prior.camera_axes??[true,true,true]}:d.xyz,
    points:s.profile.points.map((p,i)=>({...p,arrival:p.arrival??
      (i===s.profile.points.length-1?d.final:d.intermediate)}))})
}

export const checks={
  route:'核对整条路线、保持轴、方向、高度、Yaw、判稳门限和接管时间',
  site:'确认场地、全程净空、母机及机械臂位置',
  heading:'核对 WORLD_FLU 航向、视觉符号和零点',
  recovery:'已核对目标 Tag、遮挡与恢复。丢标时冻结补偿并跟随补偿后的相对末点，末点和新帧重新判稳后自动恢复闭环，其他故障按提示接管',
  rc:'确认遥控器可立即接管，母机保持地面未解锁，子机由飞手起飞'
}
const airborneChecks={
  ...checks,
  site:'已按母机预计悬停高度复核整条航线、双机间距、机械臂及上方净空',
  rc:'已核实两套遥控链路独立、无串控和异常 Kill，两机均可随时人工接管',
  airborne_position:'确认空中母机模式，两机人工 Position 起飞，母机全程保持 Position'
}

export function targetsFor(s:Session):Pose[]{
  if(s.unload_status)return s.completed??[]
  if(!s.leader||!s.follower)return []
  if(s.active<0||!s.target)return previewTargets(s.leader,s.follower,s.points)
  return [...(s.completed??[]),s.target,...previewTargets(s.leader,s.target,s.points.slice(s.active+1))]
}

export function useFlight(){
  const enabled=ref<boolean>(),pending=ref(false),online=ref(false)
  const error=ref(''),status=shallowRef<Status>(),plan=shallowRef<State>()
  const now=ref(0),sampled=ref(0),home=shallowRef<{leader:Pose,follower:Pose}>(),trail=ref<Pose[]>([])
  const run=computed(()=>status.value?.session),busy=computed(()=>!!status.value?.busy)
  // This choice belongs to one connection. A reopened tab uses the locked
  // server mode for the preflight text and the corresponding authorization.
  const leaderMode=ref<LeaderMode>('ground')
  const offboardMode=ref<OffboardMode>('manual')
  const unloadMode=ref<UnloadMode>('manual')
  const autoUnload=computed(()=>(busy.value?run.value?.unload_mode:unloadMode.value)==='auto')
  const airborneLeader=computed(()=>(busy.value?run.value?.leader_mode:leaderMode.value)==='airborne_position')
  const autoOffboard=computed(()=>(busy.value?run.value?.offboard_mode:offboardMode.value)==='auto')
  const airborneUnload=computed(()=>run.value?.leader_mode==='airborne_position'&&run.value?.unload?.enabled===true)
  // Never derive the airlift permission from the saved switch or the one-click list.
  const grantFor=ref<string>()
  const airGrant=computed({
    get:()=>!!run.value&&grantFor.value===run.value.id,
    set:(checked:boolean)=>{grantFor.value=checked&&airborneUnload.value?run.value?.id:undefined}
  })
  const boardGrantFor=ref<string>()
  const boardGrant=computed({
    get:()=>!!run.value&&boardGrantFor.value===run.value.id,
    set:(checked:boolean)=>{boardGrantFor.value=checked&&autoUnload.value?run.value?.id:undefined}
  })
  watch(()=>run.value?.id,()=>{grantFor.value=boardGrantFor.value=undefined},{flush:'sync'})
  const reviewChecks=computed(()=>{
    const u=run.value?.unload
    const base=airborneLeader.value?airborneChecks:checks
    const items=u?.enabled?{...base,
      unload:`已核对${airborneLeader.value?'空中':'地面'}夹持卸力 ${u.duration_s} s，保留确认时推力指令的 ${u.remaining_pct}%。${autoUnload.value?'板卡自动触发':'末点另行确认'}，飞手独立控制 Kill`
    }:base
    return autoOffboard.value?{...items,
      auto_offboard:'授权本次任务在判稳和预发送完成后自动请求子机进入 Offboard，已核实遥控退出方式'
    }:{...items,rc:items.rc+'，仅子机由飞手手动切换 Offboard'}
  })
  const supportsAirborne=computed(()=>!!status.value?.airframes&&!!status.value.leader_modes?.includes('airborne_position'))
  const supportsAuto=computed(()=>supportsAirborne.value&&!!status.value?.offboard_modes?.includes('auto'))
  const draft=ref<FlightDraft>(),saved=ref(''),trimming=ref(false)
  const configuration=computed(()=>plan.value&&status.value?.defaults?
    flightDraft(plan.value,status.value.defaults):undefined)
  const supportsBoard=computed(()=>supportsAuto.value&&status.value?.unload_modes?.includes('auto')===true&&
    configuration.value?.unload?.enabled===true&&configuration.value.unload.auto_hold_ms!=null)
  const age=computed(()=>Math.max(0,now.value-sampled.value)+(run.value?.age_ms??0))
  const visible=ref(true)
  const board=shallowRef<VisionPreview|null>()
  const expired=ref(false)
  let expiry:ReturnType<typeof setTimeout>|undefined
  const previewData=computed(()=>{
    const data=board.value?.data
    if(!online.value||!visible.value||!data||board.value?.stopping)return null
    if(expired.value)return {...data,usable:false,target:null,diagnostic_target:null,child_power_off:null,reason:'STALE_TARGET'}
    return data
  })
  function updateBoard(data:Status,sent:number){
    clearTimeout(expiry)
    const next=data.busy?null:data.vision_preview
    board.value=next
    expired.value=false
    if(next?.data?.target||next?.data?.diagnostic_target||next?.data?.child_power_off!=null){
      const ttl=displayLifetime(next,performance.now()-sent)
      if(ttl<=0)expired.value=true
      else expiry=setTimeout(()=>{expired.value=true},ttl)
    }
  }
  const within=(ms=1000)=>online.value&&visible.value&&busy.value&&age.value<ms
  const fresh=computed(()=>{
    const s=run.value
    if(s?.phase==='GROUND_REVIEW')return within(s.settings?.ground_review_ms)
    if(s?.trim&&s.active>=0)return within(s.settings?.trim_review_ms)||!!s.unload_review&&within(s.settings?.unload_review_ms)
    return within()
  })
  const remaining=computed(()=>run.value?.remaining_s==null?null:Math.max(0,run.value.remaining_s-age.value/1000))
  const ready=computed(()=>within(run.value?.settings?.ground_review_ms)&&run.value?.phase==='GROUND_REVIEW'&&run.value.can_start===true
    &&run.value.age_ms!=null&&!!run.value.review&&!run.value.released&&!run.value.cancel_pending)
  const canStart=computed(()=>!pending.value&&ready.value&&(!autoUnload.value||boardGrant.value)&&(!airborneUnload.value||
    (run.value?.unload_frame==='LEADER_FLU'&&airGrant.value)))
  const canEdit=computed(()=>!!configuration.value&&online.value&&!pending.value&&!busy.value&&
    !!plan.value&&!plan.value.flight_busy&&!plan.value.warning&&plan.value.base.version>0)
  const actionable=computed(()=>!pending.value&&!trimming.value&&!!run.value?.trim&&
    run.value.released&&!run.value.cancel_pending&&!run.value.trim.pending&&!run.value.capture?.pending&&run.value.active>=0&&
    run.value.follower?.mode==='OFFBOARD'&&['NAVIGATING','WAIT_VISUAL_TARGET','VISUAL_YAW','VISUAL_COMBINED','VISUAL_POSITION'].includes(run.value.phase))
  const canTrim=computed(()=>actionable.value&&within(run.value?.settings?.trim_review_ms))
  const canUnload=computed(()=>{
    const s=run.value
    if(!s?.unload?.enabled)return false
    const leaderOK=s.leader_mode==='ground'?s.leader?.armed===false&&s.leader.airborne===false:
      s.leader_mode==='airborne_position'&&s.unload_frame==='LEADER_FLU'&&s.airborne_unload_authorized===true&&
      s.leader?.mode==='POSCTL'&&s.leader.armed===true&&s.leader.airborne===true
    return !!(actionable.value&&within(s.settings?.unload_review_ms)&&leaderOK&&s.unload_review&&
      s.active===s.points.length-1&&
      s.follower?.armed&&s.follower.airborne&&s.thrust_sample!=null&&s.thrust_sample>0&&
      ['WAIT_VISUAL_TARGET','VISUAL_YAW','VISUAL_COMBINED','VISUAL_POSITION'].includes(s.phase))
  })
  watch(plan,()=>{leaderMode.value='ground';offboardMode.value='manual';unloadMode.value='manual'},{flush:'sync'})
  const handover=shallowRef<HandoverBook|null>()
  const reviewed=computed(()=>{
    const book=handover.value,p=plan.value
    return !!book&&!!p&&!book.warning&&sameBase(book.base,p.base)&&
      roles.every(role=>book.aircraft[p.profile[role]]?.verified===true)
  })
  const canConnect=computed(()=>reviewed.value&&
    (leaderMode.value==='ground'||supportsAirborne.value&&leaderMode.value==='airborne_position')&&
    (offboardMode.value==='manual'||supportsAuto.value&&offboardMode.value==='auto')&&
    (unloadMode.value==='manual'||supportsBoard.value&&unloadMode.value==='auto')&&
    !draft.value&&!pending.value&&online.value&&!busy.value&&!board.value?.active&&
    !!plan.value&&!plan.value.flight_busy&&!plan.value.warning&&plan.value.base.version>0)
  let epoch=0,closed=false,polling=false,timer:ReturnType<typeof setInterval>
  watch(()=>!!board.value?.active,active=>{
    clearInterval(timer)
    timer=setInterval(poll,active?100:200)
  })
  async function request<T>(path:string,body?:object):Promise<T>{
    const headers:Record<string,string>={}
    if(path==='/api/flight'||path.startsWith('/api/flight/'))headers['X-Multi-UAV-Client']='flight-workbench'
    if(body)headers['Content-Type']='application/json'
    const response=await fetch(path,{method:body?'POST':'GET',headers,redirect:'error',mode:'same-origin',
      signal:AbortSignal.timeout(1800),cache:'no-store',body:body?JSON.stringify(body):undefined})
    if(response.status===403)throw new Error('实机服务拒绝访问。请用本机浏览器从同一地址打开工作台。')
    const data=await response.json()
    if(!response.ok)throw new Error(typeof data.detail==='string'?data.detail:'请求被拒绝')
    return data
  }
  function accept(data:Status,sent:number){
    const s=data.session
    if(s?.id!==run.value?.id||data.generation!==status.value?.generation||!data.busy){
      home.value=undefined
      trail.value=[]
      plan.value=undefined
      draft.value=undefined
      saved.value=''
    }
    status.value=data
    handover.value=data.handover
    updateBoard(data,sent)
    online.value=true
    sampled.value=sent
    now.value=performance.now()
    if(s?.leader&&s.follower){
      home.value??={leader:s.leader,follower:s.follower}
      if(data.busy&&fresh.value){
        trail.value.push(s.follower)
        if(trail.value.length>600)trail.value.shift()
      }
    }
  }
  async function read(ticket:number){
    const sent=performance.now()
    const data=await request<Status>('/api/flight')
    if(ticket!==epoch||closed)return
    const needsPlan=!data.busy&&(!plan.value||status.value?.busy||data.generation!==status.value?.generation)
    if(data.busy||needsPlan)accept(data,sent)
    else{
      // A camera-only update must not replace a plan, selection or unsaved draft.
      updateBoard(data,sent)
      handover.value=data.handover
      online.value=true
    }
    if(needsPlan){
      const current=await request<State>('/api/workbench')
      if(ticket===epoch&&!closed)plan.value=checkedState(current)
    }
  }
  async function poll(){
    now.value=performance.now()
    if(closed||!status.value||pending.value||trimming.value||polling)return
    polling=true
    const ticket=epoch
    try{await read(ticket)}
    catch{if(ticket===epoch)online.value=false}
    finally{polling=false}
  }
  async function toggleBoard(){
    const current=board.value
    if(!current||current.stopping||busy.value||pending.value||closed||!online.value)return
    const ticket=++epoch,sent=performance.now()
    pending.value=true
    error.value=''
    try{
      const action=current.active?'vision-stop':'vision-start'
      const data=await request<Status>('/api/flight/'+action,{id:current.id})
      if(ticket===epoch&&!closed)updateBoard(data,sent)
    }catch(e){
      online.value=false
      error.value=e instanceof Error?e.message:'视觉连接状态未确认，请等待刷新'
    }finally{pending.value=false}
  }
  async function recordHandover(name:string,verified:boolean){
    const book=handover.value,p=plan.value
    if(!book||!p||!status.value||!canEdit.value||draft.value||board.value?.active||
       !sameBase(book.base,p.base)||book.warning||!book.aircraft[name]||book.aircraft[name].problem||
       book.aircraft[name].verified===verified)return
    const ticket=++epoch
    pending.value=true
    error.value=''
    try{
      const data=await request<Status>('/api/flight/handover',{base:p.base,generation:status.value.generation,
        revision:book.revision,name,verified,confirmed:true})
      if(ticket===epoch&&!closed)handover.value=data.handover
    }catch(e){
      error.value=e instanceof Error?e.message:'接管验证记录未确认，请重新读取'
    }finally{pending.value=false}
  }
  function edit(){
    if(!canEdit.value||!configuration.value)return
    saved.value=error.value=''
    draft.value=copy(configuration.value)
  }
  async function save(){
    if(!canEdit.value||!draft.value||!plan.value||!status.value)return
    pending.value=true
    ++epoch
    error.value=''
    try{
      const state=await request<State>('/api/flight/configure',{
        ...draft.value,base:plan.value.base,generation:status.value.generation})
      plan.value=checkedState(state)
      draft.value=undefined
      saved.value='已保存 '+state.plan.name+' · v'+state.plan.version
    }catch(e){
      error.value=e instanceof Error?e.message:'保存结果未确认，请重新读取核对'
    }finally{pending.value=false}
  }
  async function trim(axis:keyof Pose|`tag_${keyof Pose}`,delta:number){
    now.value=performance.now()
    const s=run.value
    if(!canTrim.value||!s||axis==='yaw'&&s.phase==='VISUAL_YAW')return
    trimming.value=true
    error.value=''
    const ticket=++epoch, sent=performance.now()
    try{
      const data=await request<Status>('/api/flight/trim',{id:s.id,index:s.active,
        revision:s.trim.revision,phase:s.phase,stamp:s.stamp,axis,delta})
      if(ticket===epoch&&!closed)accept(data,sent)
    }catch(e){
      if(ticket===epoch){
        online.value=false
        error.value=(e instanceof Error?e.message:'微调结果未知')+'，请核对当前航点和累计偏移。'
      }
    }finally{trimming.value=false}
  }
  async function confirmUnload(review:string){
    now.value=performance.now()
    const s=run.value
    if(closed||!canUnload.value||!s||review!==s.unload_review)return
    // A request must not disable the independent takeover button.
    trimming.value=true
    error.value=''
    const ticket=++epoch,sent=performance.now()
    try{
      const data=await request<Status>('/api/flight/unload',{
        id:s.id,index:s.active,phase:s.phase,stamp:s.stamp,review,confirmed:true})
      if(ticket===epoch&&!closed)accept(data,sent)
    }catch(e){
      if(ticket===epoch){
        online.value=false
        error.value=(e instanceof Error?e.message:'卸力状态未知')+'，请核对最新状态，勿重复操作。'
      }
    }finally{trimming.value=false}
  }
  async function act(action:'reload'|'connect'|'start'|'takeover'){
    now.value=performance.now()
    if(pending.value||closed||draft.value&&action!=='takeover')return
    if(action==='connect'&&!canConnect.value||action==='start'&&!canStart.value||
       action==='takeover'&&!busy.value)return
    const ticket=++epoch
    pending.value=true
    error.value=''
    try{
      if(action==='reload'){
        plan.value=undefined
        await read(ticket)
      }else{
        const body=action==='connect'?{base:plan.value!.base,generation:status.value!.generation,ground:true,
          ...(supportsAirborne.value?{leader_mode:leaderMode.value}:{}),
          ...(supportsAuto.value?{offboard_mode:offboardMode.value}:{}),
          ...(supportsBoard.value?{unload_mode:unloadMode.value}:{}),
          pair:roles.map(role=>plan.value!.profile[role]),handover_revision:handover.value!.revision}
          :action==='start'?{
            id:run.value!.id,review:run.value!.review,
            confirmations:{...Object.fromEntries(Object.keys(reviewChecks.value).map(key=>[key,true])),
              ...(autoUnload.value?{auto_unload:boardGrant.value}:{}),
              ...(airborneUnload.value?{airborne_unload:airGrant.value}:{})}
          }:{id:run.value!.id}
        if(action==='start')grantFor.value=boardGrantFor.value=undefined
        const sent=performance.now()
        const data=await request<Status>('/api/flight/'+action,body)
        if(!closed)accept(data,sent)
      }
    }catch(e){
      online.value=false
      error.value=e instanceof Error?e.message:'请求失败，请核对后台状态'
    }finally{pending.value=false}
  }
  function visibility(){
    visible.value=!document.hidden
    if(!visible.value)expired.value=true
    now.value=performance.now()
    if(visible.value)void poll()
  }
  onMounted(async()=>{
    if(typeof document!=='undefined'){
      visibility()
      document.addEventListener('visibilitychange',visibility)
    }
    timer=setInterval(poll,200)
    try{
      const service=await request<{enabled:boolean,local_ui?:boolean}>('/api/flight-enabled')
      if(closed)return
      enabled.value=service.enabled
      if(!service.enabled)return
      if(!service.local_ui){
        error.value='当前后台未启用本机免输码工作台。请在任务结束后按 web/README.md 重启实机服务。'
        return
      }
      await act('reload')
    }
    catch{error.value='无法读取本机服务状态，请核对地址并刷新。'}
  })
  onUnmounted(()=>{
    if(typeof document!=='undefined')document.removeEventListener('visibilitychange',visibility)
    closed=true;clearInterval(timer);clearTimeout(expiry)
  })
  return {enabled,pending,online,error,status,plan,home,trail,handover,recordHandover,
    board,previewData,toggleBoard,
    leaderMode,airborneLeader,supportsAirborne,reviewChecks,offboardMode,autoOffboard,supportsAuto,airborneUnload,airGrant,
    unloadMode,autoUnload,supportsBoard,boardGrant,
    run,busy,fresh,remaining,ready,canConnect,canStart,act,configuration,draft,saved,canEdit,edit,save,trim,canTrim,
    canUnload,confirmUnload}
}
