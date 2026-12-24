<script setup lang="ts">
import {computed,nextTick,ref,watch} from 'vue'
import MissionDashboard from './MissionDashboard.vue'
import VisionSource from './VisionSource.vue'
import Icon from './Icon.vue'
import {tuningGroups} from './flightTuning'
import {flightProblem,hoverFields} from './flightFields'
import {fmt,previewTargets,wrap,roles,roleName,type Pose,type Role} from './workbench'
import FlightEditor from './FlightEditor.vue'
import FlightTrim from './FlightTrim.vue'
import FlightUnload from './FlightUnload.vue'
import HandoverPanel from './HandoverPanel.vue'
import {targetsFor,useFlight} from './useFlight'
import {sameBase,type EditBase} from './planEdits'

const props=defineProps<{page:'route'|'config',configDirty:boolean,configBase?:EditBase}>()
const {enabled,pending,online,error,status,plan,home,trail,handover,recordHandover,
  board,previewData,toggleBoard,
  leaderMode,airborneLeader,supportsAirborne,reviewChecks,offboardMode,autoOffboard,supportsAuto,airborneUnload,airGrant,
  unloadMode,autoUnload,supportsBoard,boardGrant,
  run,busy,fresh,remaining,ready,canConnect,canStart,act,
  configuration,draft,saved,canEdit,edit,save,trim,canTrim,canUnload,confirmUnload}=useFlight()
const selected=ref(0)
const trimStep=ref(10)
watch(()=>run.value?.id,()=>selected.value=0)
const route=computed(()=>busy.value?run.value:plan.value?{
  name:plan.value.plan.name,base:plan.value.base,points:draft.value?.points??plan.value.profile.points}:null)
const arrivals=computed(()=>busy.value?run.value?.arrivals:
  (draft.value??configuration.value)?.points.map(p=>p.arrival))
const hover=computed(()=>busy.value?run.value?.settings:(draft.value??configuration.value)?.hover)
const xyz=computed(()=>busy.value?run.value?.xyz:(draft.value??configuration.value)?.xyz)
const tuning=computed(()=>busy.value?run.value?.settings:(draft.value??configuration.value)?.tuning)
const changedLimits=computed(()=>{
  const current=tuning.value,base=status.value?.defaults?.tuning
  if(!current||!base)return []
  const changes:string[]=[]
  for(const section of tuningGroups)for(const {key,label,unit} of section.items){
    if(base[key]!=null&&current[key]!==base[key])changes.push(label+'　'+base[key]+' → '+current[key]+' '+unit)
  }
  const h=hover.value,defaults=status.value?.defaults?.hover
  if(h&&defaults)for(const [key,label,unit] of hoverFields){
    if(defaults[key]!=null&&h[key]!=null&&h[key]!==defaults[key])
      changes.push('悬停与接管 · '+label+'　'+defaults[key]+' → '+h[key]+' '+unit)
  }
  return changes
})
const frameAge=computed(()=>{
  const s=run.value
  return s?.tag_backlog_ms!=null&&s.tag_age_ms!=null?s.tag_age_ms+s.tag_backlog_ms:s?.tag_capture_age_ms
})
const vector=(v?:Array<number|null>|null)=>v?.map(n=>num(n,1)).join(' / ')??'—'
const xyzAxes=computed(()=>['X 前','Y 左','Z 上'].filter((_,i)=>run.value?.xyz_status?.axes[i]).join('、'))
const offsetLength=computed(()=>{
  const offset=run.value?.xyz_status?.offset_mm
  return offset?Math.hypot(...offset):null
})
const polarity=computed(()=>xyz.value?.polarity?.map((s,i)=>{
  const on=busy.value&&run.value?.visual_axes?run.value.visual_axes[i]:
    i===3?xyz.value?.yaw_enabled:xyz.value?.enabled&&xyz.value.camera_axes[i]
  return ['X','Y','Z','Yaw'][i]+' '+(on?(s===1?'+1':'−1'):'关')
}).join(' · '))
const xyzLabels:Record<string,string>={
  WAITING:'等待末点和有效帧',PRIMED:'首帧就绪',CORRECTING:'精调中',SETTLING:'精度判稳中',
  ALIGNED:'位置达标',FROZEN:'补偿冻结',LIMIT:'补偿达限'
}
const reasons:Record<string,string>={
  VISION_INTERRUPTED:'视觉补偿已冻结',VISION_RESUMED:'视觉已恢复，沿用冻结的补偿',WAIT_FINAL_ARRIVAL:'等待补偿后的末点重新判稳',
  WAIT_NEW_FRAME:'等待新帧',INVALID_TARGET:'未识别目标',WRONG_TAG:'Tag 编号不符',WAITING_TARGET:'等待目标',
  NOT_CONNECTED:'视觉未连接',DISCONNECTED:'视觉断连',RECONNECTED:'视觉已重连',
  RECEIPT_BEFORE_GATE:'等待判稳后的新帧',BACKLOG_BEFORE_GATE:'等待积压消退',CAPTURE_BEFORE_GATE:'等待判稳后采集的新帧',
  NON_MONOTONIC_SOURCE_STAMP:'重复帧或乱序帧',VISION_WAIT_TIMEOUT_TAKEOVER:'自定义首次等待时限已到',
  TRIAL_DURATION_TAKEOVER:'自定义闭环时限已到',
  STALE_TARGET:'本机等待超时',STALE_BACKLOG:'等待加积压超限',STALE_CAPTURE:'总帧龄超限',
  RECEIPT_GAP:'相邻帧间隔超限',VISION_LOST_TAKEOVER:'视觉帧失效，已锁定接管',
  AUTO_OFFBOARD_SEND_FAILED:'子机 Offboard 请求发送失败，未重试',
  AUTO_OFFBOARD_TIMEOUT:'未按时收到子机 Offboard 确认，未重试',
  AUTO_OFFBOARD_STALE_HEARTBEAT:'子机模式反馈早于本次请求',
  AUTO_OFFBOARD_WINDOW_INVALID:'切换窗口或预发送条件已失效',
  AUTO_OFFBOARD_NOT_AUTHORIZED:'自动切换授权或子机身份核对失败',
  AUTO_OFFBOARD_MODE_CHANGED:'等待自动切换期间子机模式已改变',
  AUTO_OFFBOARD_HOVER_LOST:'等待自动切换期间悬停条件失效',
  UNEXPECTED_OFFBOARD:'子机提前进入 Offboard',
  UNLOAD_DISARMED:'卸力阶段收到子机已上锁反馈',
  UNLOAD_TAKEOVER_TIMEOUT:'卸力中断，人工接管等待超时',
  UNLOAD_RELATIVE_DISPLACEMENT:'夹持后子机相对母机的位移超限，已冻结推力指令',
  UNLOAD_TELEMETRY_REQUEST_FAILED:'请求子机推力遥测失败',
  GRIP_CONFIRMED:'已接收夹持确认',
  'Leader Position feedback lost':'母机已不满足空中 Position 条件或反馈失效',
  'Leader must stay in Position before entry':'接管前母机 Position 状态异常',
  'Dual Position hover timeout':'起飞准备时间已到，两机未同时判稳',
  HANDOVER_HOVER_LOST:'切换时悬停复检未通过',
  LEADER_HOVER_YAW_STALE:'母机航向反馈过期，重新判稳',
  FOLLOWER_HOVER_YAW_STALE:'子机航向反馈过期，重新判稳',
  NOT_ARMED:'未解锁',NOT_AIRBORNE:'尚未确认在空中',SPEED_HIGH:'速度超限',
  DISPLACEMENT_HIGH:'悬停位移超限',SAMPLE_MISSING:'缺少位置反馈',NONE:'判稳中',
  TAKEOFF_HEIGHT:'等待进入 Takeoff 高度范围',
  NONPOSITIVE_DEPTH:'Tag 深度无效',XYZ_OUT_OF_RANGE:'视觉合成误差超过门限',
  AMBIGUOUS_YAW_TARGET:'Yaw 与目标读数相差 180°，方向不唯一',
  XYZ_SATURATION_TAKEOVER:'位置补偿已到限，误差仍超标',
  STABILIZING:'正在判稳',STABLE:'已判稳',OUTSIDE_TOLERANCE:'参考或实测尚未到达',
  RELATIVE_SPEED_HIGH:'相对速度超限',RELATIVE_YAW_RATE_HIGH:'相对角速度超限',
  WAIT_NEW_POSITION:'等待两机新位置',WAIT_POSITION:'等待位置',SAMPLE_STALE:'位置反馈过期',
  SAMPLE_GAP:'位置采样间隔过大',WAIT_TARGET_VELOCITY:'等待估计目标速度',
  WAIT_NEW_YAW:'等待两机新航向',YAW_SAMPLE_STALE:'末点航向反馈过期，重新判稳',
  YAW_SAMPLE_GAP:'末点航向采样间隔过大，重新判稳',YAW_SAMPLE_TIME_INVALID:'航向时间戳异常，重新判稳'
}
function hoverReason(value:string){
  if(value==='LEADER_HOVER_YAW_STALE'||value==='FOLLOWER_HOVER_YAW_STALE')return '航向反馈过期，重新判稳'
  return value.split('|').map(s=>reasons[s.split(':')[0]]??s).join('、')
}
const guidance:Record<string,string>={
  CONNECTING:'核对两机反馈中，请保持地面未解锁。',
  GROUND_REVIEW:'保持两机未解锁。请核对整条航线，再授权任务。',
  HOVER_CHECK:'母机保持地面未解锁。飞手使用 Position 或 Takeoff 起飞并悬停，暂勿切换 Offboard。',
  PRESTREAM:'正在预发送悬停参考，保持当前模式，暂勿切换。',
  HOVER_RECHECK:'悬停条件未满足，保持当前模式，暂勿切换。',
  HOLD:'已检测到 Offboard，正在核对接管位置和航向。',
  NAVIGATING:'正在跟踪相对航点，实测到达后自动推进。',
  WAIT_VISUAL_TARGET:'末点已判稳，正在等待与子机配置匹配的新 Tag 帧。',
  WAIT_VISUAL_RECOVERY:'视觉中断，子机继续跟随补偿后的相对末点。末点和视觉重新判稳后自动恢复闭环。飞手可切 Position 接管。',
  VISUAL_YAW:'视觉 Yaw 闭环已启动，XYZ 继续由相对导航控制。',
  VISUAL_COMBINED:'末点视觉位置与 Yaw 闭环运行中，可微调目标读数。',
  VISUAL_POSITION:'末点视觉位置闭环运行中，Yaw 保持原导航目标。',
  UNLOADING:'正在降低子机推力指令。请持续核对夹持与受力状态。',
  UNLOAD_TAKEOVER:'卸力已中断，暂时保持最后推力指令。请立即核对遥控接管，窗口结束后停发。',
  TAKEOVER_HOLD:'立即用遥控器切回 Position。锁定实测位置和航向，保持到期后停发。',
  ABORTED:'控制已退出。请立即核对遥控接管和飞行模式。'
}
const timerLabels:Record<string,string>={
  HOVER_CHECK:'起飞准备',WAIT_OFFBOARD:'手动切换窗口',HOVER_RECHECK:'手动切换窗口',
  WAIT_VISUAL_TARGET:'等待 Tag',VISUAL_YAW:'视觉闭环',VISUAL_COMBINED:'视觉闭环',
  VISUAL_POSITION:'视觉闭环',TAKEOVER_HOLD:'人工接管',UNLOADING:'卸力',UNLOAD_TAKEOVER:'人工接管'
}
const timerLabel=computed(()=>{
  const s=run.value
  if(!s)return ''
  if(autoOffboard.value&&['WAIT_OFFBOARD','HOVER_RECHECK'].includes(s.phase))
    return s.offboard_requested?'飞控确认':'自动切换窗口'
  return timerLabels[s.phase]
})
function exitReason(reason?:string|null){
  if(!reason)return ''
  if(reason==='XYZ_OUT_OF_RANGE'&&run.value?.xyz?.max_error_mm!=null)
    return '视觉合成误差超过 '+run.value.xyz.max_error_mm+' mm'
  if(reason.startsWith('AUTO_OFFBOARD_REJECTED'))return '飞控拒绝自动切换，未重试 · '+reason
  return reasons[reason]??reason
}
const prompt=computed(()=>{
  const s=run.value
  if(!s)return ''
  if(s.phase==='UNLOAD_HOLD'){
    if(!fresh.value||s.follower?.armed!==true||s.follower.mode!=='OFFBOARD')
      return '卸力后子机状态待核实。请飞手直接核对遥控器 Kill 和上锁状态。'
    if(s.cancel_pending)return '已请求中止卸力保持。请立即核对子机动力和上锁状态。'
    return '卸力完成，子机仍解锁。确认夹持承重后，请用子机遥控器手动 Kill，保持至确认上锁。'
  }
  if(!fresh.value)return '遥测状态未确认。请勿切入 Offboard，已在飞行时请直接用遥控器接管。'
  if(s.cancel_pending&&!['TAKEOVER_HOLD','UNLOAD_TAKEOVER'].includes(s.phase))return '已请求结束，请用遥控器确认子机已退出 Offboard。'
  if(s.awaiting_in_air&&s.phase==='HOLD')return '已检测到 Offboard，等待飞控确认空中状态。'
  if(autoOffboard.value&&s.phase==='PRESTREAM')return '预发送悬停参考中。判稳通过后将自动请求子机进入 Offboard。'
  if(autoOffboard.value&&s.phase==='HOVER_RECHECK')return '正在复检悬停，恢复判稳后将自动请求切换。'
  if(autoOffboard.value&&s.phase==='WAIT_OFFBOARD')return s.offboard_requested?
    '已向子机请求 Offboard，等待飞控心跳确认。不会重试，请留意实际模式。':
    '等待新鲜的悬停反馈，随后自动请求子机进入 Offboard。'
  if(airborneLeader.value&&s.phase==='HOVER_CHECK'){
    if(s.follower?.airborne||s.follower?.armed)return '等待两机同时判稳，两机均保持 Position，暂勿切换 Offboard。'
    if(!s.hover_pair?.leader.ready)return '母机先以 Position 起飞并稳定悬停。两机均保持 Position，暂勿切换 Offboard。'
    return '母机已判稳，保持 Position 悬停。子机由飞手使用 Position 起飞。'
  }
  if(s.phase==='WAIT_OFFBOARD')return (remaining.value??0)>0?
    (airborneLeader.value?'双机已判稳，母机保持 Position 悬停，仅子机手动切换 Offboard。':
      '悬停已通过，请在窗口内用遥控器手动切换 Offboard。'):'窗口已结束，请勿切换。'
  if(s.phase==='GROUND_REVIEW'&&s.released)return '授权已提交，等待后台复核，请保持未解锁。'
  if(s.phase==='WAIT_VISUAL_TARGET'&&s.arrival?.reason!=='STABLE')
    return s.remaining_s==null?'末点复检中，判稳后等待新的目标 Tag 帧。':'末点复检中，等待 Tag 的倒计时继续。'
  return guidance[s.phase]??'等待后台更新，请勿切换模式。'
})
const num=(v?:number|null,n=1)=>v==null?'—':fmt(v,n)
const pose=(p?:Pose)=>p?[num(p.x,3),num(p.y,3),num(p.z,3),num(p.yaw)+'°'].join(' / '):'—'
const errors=computed(()=>{
  const t=run.value?.recovery?.goal??run.value?.target,f=run.value?.follower
  return t&&f?[Math.hypot(f.x-t.x,f.y-t.y),Math.abs(f.z-t.z),Math.abs(wrap(f.yaw-t.yaw))]:[]
})

const connection=computed(()=>!status.value?enabled.value===false?'实机未启用':error.value?'服务不可用':'读取中':
  !online.value?'服务失联':!busy.value?'本机服务在线':fresh.value?'会话在线':'等待更新')
const cameraState=computed(()=>{
  if(!board.value?.active)return undefined
  if(board.value.stopping)return '正在断开'
  const data=previewData.value
  if(!data)return '等待服务更新'
  if(!data.connected)return data.reason==='DISCONNECTED'?'断线 · 正在重连':'连接中'
  if(data.usable)return '板卡在线 · 数据有效'
  const labels:Record<string,string>={
    WAITING_TARGET:'等待数据',INVALID_TARGET:'未识别到 Tag',INVALID_PAYLOAD:'帧格式异常',
    STALE_TARGET:'接收超时',STALE_CAPTURE:'采集超时',STALE_BACKLOG:'帧积压',
    NON_MONOTONIC_SOURCE_STAMP:'重复或乱序帧',INVALID_FRAME_TIMING:'时间戳异常'
  }
  return '板卡在线 · '+(labels[data.reason]??data.reason)
})
const canConfigure=computed(()=>!!status.value&&online.value&&!busy.value&&!pending.value&&!draft.value)
const canTune=computed(()=>props.page==='route'&&canEdit.value&&!props.configDirty)
const sheet=ref<HTMLDialogElement>(),sheetIndex=ref<number>()
const problem=computed(()=>draft.value?flightProblem(draft.value):'')
async function parameters(index=-1){
  if(!canTune.value)return
  if(!draft.value)edit()
  sheetIndex.value=index
  await nextTick()
  if(draft.value&&!busy.value)sheet.value?.showModal()
}
function closeSheet(){
  sheet.value?.close()
  sheetIndex.value=undefined
}
function saveRoute(){
  if(!canTune.value||problem.value)return
  closeSheet()
  void save()
}
defineExpose({busy,online,connection,canConfigure,canTune,parameters})
watch(()=>props.page,(page,previous)=>{
  if(previous==='config'&&page==='route'&&!busy.value&&status.value&&!draft.value)void act('reload')
})
watch(()=>props.configBase,base=>{
  if(base&&plan.value&&!sameBase(plan.value.base,base)&&props.page==='config'&&
     !busy.value&&!props.configDirty&&!draft.value)void act('reload')
})
watch(draft,d=>{if(!d)closeSheet()})
watch(()=>run.value?.active,i=>{if(i!=null&&i>=0)selected.value=i})
watch(()=>route.value?.points.length,n=>{if(n)selected.value=Math.min(selected.value,n-1)})

// A session must supply both measurements. Never fall back to preview data.
const profile=computed(()=>busy.value?undefined:plan.value?.profile)
function aircraftName(role:Role){
  return (busy.value?run.value?.pair?.[role].name:profile.value?.[role])??'—'
}
function identity(role:Role){
  const id=aircraftName(role)
  const link=busy.value?run.value?.pair?.[role]:profile.value?.aircraft[id]
  return link?roleName[role]+' '+id+' · SYS '+link.sys_id+' · '+link.ip+':'+link.remote_port+' · 本地 '+link.local_port:''
}
const preview=computed(()=>busy.value?undefined:plan.value?.preview)
const sceneHome=computed(()=>busy.value?home.value:preview.value)
const displayed=computed(()=>{
  const s=run.value
  if(!busy.value)return preview.value
  return s?.leader&&s.follower?{leader:s.leader,follower:s.follower}:undefined
})
const targets=computed(()=>{
  if(busy.value&&run.value)return targetsFor(run.value)
  const pair=preview.value
  return pair&&route.value?previewTargets(pair.leader,pair.follower,route.value.points):[]
})
const firstRelativeHeight=computed(()=>{
  const s=run.value
  if(!fresh.value||s?.phase!=='GROUND_REVIEW'||airborneLeader.value||!s.follower)return
  const i=s.points.findIndex(p=>p.z!=='hold')
  const target=targets.value[i]
  if(target)return {point:i+1,height:target.z-s.follower.z}
})
const available=computed(()=>!props.configDirty&&!!plan.value&&!plan.value.flight_busy&&
  !plan.value.warning&&plan.value.base.version>0)
</script>

<template>
  <main class="shell flight">
    <p v-if="error" class="alert" role="alert">{{error}}</p>
    <template v-if="!status">
      <p v-if="enabled===false" class="alert">当前服务未启用实机接口。请使用项目根目录的 ./start_webui.sh 启动本机实机服务。</p>
      <p v-else-if="!error" class="loading">正在读取实机工作台…</p>
    </template>
    <template v-else-if="page==='config'&&!busy">
      <slot name="config" :frames="handover?.frames"/>
      <HandoverPanel v-if="plan" :plan="plan" :book="handover" expanded
        :disabled="!available||!canEdit||!!board?.active" @record="recordHandover"/>
    </template>
    <template v-else>
      <div class="page-head">
        <div class="title">
          <h1>双机相对导航</h1>
          <span v-if="route" class="plan-name"><Icon name="layers" :size="15"/><b>{{route.name}}</b><small>v{{route.base.version}}</small></span>
          <span class="phase" :class="{live:busy&&fresh,hold:!fresh||run?.phase==='TAKEOVER_HOLD'||run?.phase==='WAIT_VISUAL_RECOVERY'}"><i/>实机 · {{busy?run?.phase:board?.active?'仅视觉预览 · 飞控未连接':'未连接'}}</span>
          <span v-if="draft" class="draft">未保存</span>
        </div>
        <div v-if="!busy" class="group head-actions">
          <button v-if="tuning?.setpoint_hz!=null" class="tinted" :disabled="!canTune" @click="parameters(-8)"><Icon name="sliders"/>导航与保护</button>
          <button v-if="tuning" class="tinted" :disabled="!canTune" @click="parameters(-4)"><Icon name="sliders"/>反馈与延迟</button>
          <template v-if="draft">
            <button class="secondary" :disabled="pending" @click="draft=undefined;error=''">放弃草稿</button>
            <button class="primary" :disabled="!canTune||!!problem" @click="saveRoute"><Icon name="save"/>保存实机方案</button>
          </template>
          <template v-else>
            <button class="secondary" :disabled="pending" @click="act('reload')">重新读取方案</button>
            <button class="tinted" :disabled="!canTune" @click="edit"><Icon name="route"/>编辑航线</button>
          </template>
        </div>
      </div>
      <p v-if="!online" class="alert" role="alert">未取得最新服务状态。请核对后台，勿重复启动。必要时直接遥控接管。</p>
      <p v-if="!busy&&!status.defaults" class="alert">当前后台为旧版，暂不支持实机参数编辑与微调。</p>
      <p v-if="!busy&&configDirty" class="alert">飞机配置有未保存的更改。请返回飞机配置，保存或放弃草稿后再连接。</p>
      <p v-if="problem" class="alert">{{problem}}</p>
      <p v-if="saved" class="runbar" role="status">{{saved}}</p>
      <HandoverPanel v-if="!busy&&!draft&&plan" :plan="plan" :book="handover"
        :disabled="!available||!canEdit||!!board?.active" @record="recordHandover"/>
      <section v-if="busy&&run" class="runbar banner" :class="{urgent:!fresh||run.cancel_pending||['WAIT_VISUAL_RECOVERY','TAKEOVER_HOLD','UNLOAD_HOLD','UNLOAD_TAKEOVER'].includes(run.phase)}">
        <div>
          <small>{{airborneLeader?'空中母机 · 人工 Position':'地面母机'}} · 子机{{autoOffboard?'自动':'手动'}}切换 Offboard · {{run.phase}} <b v-if="run.active>=0">· P{{run.active+1}} / {{run.points.length}}</b>
            <template v-if="fresh&&run.leader&&run.follower">
              · 母机 {{aircraftName('leader')}} {{run.leader.mode}} {{run.leader.armed?'已解锁':'未解锁'}} · 子机 {{aircraftName('follower')}} {{run.follower.mode}}
              · SSE {{run.sse?'在线':'未连接'}}
              <template v-if="['VISUAL_YAW','VISUAL_COMBINED'].includes(run.phase)"> · Yaw 补偿 {{num(run.vision?.vision_offset_deg,2)}}°</template>
            </template>
          </small>
          <h2 :aria-live="run.phase==='UNLOAD_HOLD'?'assertive':'polite'">{{prompt}}</h2>
          <p v-if="run.pair">锁定机组　{{identity('leader')}}　／　{{identity('follower')}}</p>
          <span v-if="fresh&&remaining!==null">{{timerLabel}}剩余 {{num(remaining)}} s　</span>
          <span v-else-if="fresh&&['WAIT_VISUAL_TARGET','VISUAL_YAW','VISUAL_COMBINED','VISUAL_POSITION'].includes(run.phase)">{{timerLabel}}不限时　</span>
          <p v-if="fresh&&run.phase==='WAIT_VISUAL_RECOVERY'&&run.recovery">
            相对跟随中 · 已等待 {{num(run.recovery.elapsed_s)}} s · 不限时 · {{exitReason(run.recovery.issue)}}
            <br>冻结补偿
            <template v-if="run.xyz_status"> · 母机前 / 左 / 上 {{vector(run.xyz_status.offset_mm)}} mm</template>
            <template v-if="run.vision&&run.visual_axes?.[3]!==false"> · Yaw {{num(run.vision.vision_offset_deg,2)}}°</template>
            <br>合格新帧 {{run.recovery.frames}} 帧（至少 {{run.recovery.minimum_frames}} 帧） · 连续 {{num(run.recovery.stable_s,2)}} / {{run.recovery.required_s}} s
          </p>
          <div class="hover-pair" v-if="fresh&&run.hover_pair">
            <span v-for="role in roles" :key="role" :class="{qualified:run.hover_pair[role].ready}">
              {{roleName[role]}} · {{run.hover_pair[role].ready?'已判稳':hoverReason(run.hover_pair[role].reason)}}
              {{num(run.hover_pair[role].stable_s,2)}} / {{run.settings.hover_dwell_s}} s
            </span>
          </div>
          <span v-else-if="!airborneLeader&&run.phase==='HOVER_CHECK'">已稳定 {{num(run.stable_s)}} / {{run.settings.hover_dwell_s??2}} s　</span>
          <p v-if="fresh&&run.entry_yaw_limit_ms!=null&&run.leader&&run.follower">
            航向帧龄（母 / 子）{{num(run.leader.yaw_ms)}} / {{num(run.follower.yaw_ms)}} ms，当前门限 {{run.entry_yaw_limit_ms}} ms
          </p>
          <span v-if="run.follower?.mode==='AUTO_TAKEOFF'&&run.lift_m!=null">实测离地 {{num(run.lift_m,3)}} m · 目标 {{run.settings.takeoff_height_m}} ± {{run.settings.takeoff_tolerance_m}} m　</span>
          <span>{{exitReason(run.reason)}} {{run.takeover_detail!==run.reason?exitReason(run.takeover_detail):''}} {{!run.arrival?run.vision?.final_progress:''}} {{run.vision?.yaw_limit_progress}}</span>
          <p v-if="run.arrival&&arrivals?.[run.active]">
            {{reasons[run.arrival.reason]??run.arrival.reason}}
            <template v-if="arrivals[run.active].dwell_s">
              · {{num(run.arrival.stable_s,3)}} / {{arrivals[run.active].dwell_s}} s
              · {{num(run.arrival.speed,3)}} / {{arrivals[run.active].max_relative_speed_mps}} m/s
              · {{num(run.arrival.rate,2)}} / {{arrivals[run.active].max_relative_yaw_rate_deg_s}} °/s
            </template>
            <template v-if="fresh&&run.arrival.yaw_gap_ms&&run.leader&&run.follower">
              <br>航向帧龄（母 / 子）{{num(run.leader.yaw_ms)}} / {{num(run.follower.yaw_ms)}} ms，限 {{run.settings.final_yaw_max_age_ms}} ms
              · 相邻间隔（母 / 子）{{num(run.arrival.yaw_gap_ms.leader)}} / {{num(run.arrival.yaw_gap_ms.follower)}} ms，限 {{run.settings.final_yaw_max_gap_ms}} ms
            </template>
          </p>
          <p v-if="run.arrival&&arrivals?.[run.active]&&errors.length">
            <template v-if="run.recovery">实测与补偿后末点的偏差 · </template>
            水平 {{num(errors[0]*1000,1)}} / {{num(arrivals[run.active].xy_tolerance_m*1000,1)}} mm
            · 高度 {{num(errors[1]*1000,1)}} / {{num(arrivals[run.active].z_tolerance_m*1000,1)}} mm
            · 航向 {{num(errors[2],2)}} / {{arrivals[run.active].yaw_tolerance_deg}}°
          </p>
        </div>
        <button class="secondary danger" :disabled="pending||run.cancel_pending" @click="act('takeover')">
          {{run.cancel_pending?'已请求结束':run.released?'中止任务 / 请求接管':'结束地面连接'}}
        </button>
      </section>
      <section v-else-if="!draft" class="runbar warn ground">
        <div>
          <div class="mode-selector" role="group" aria-label="母机工作模式">
            <b>本次母机模式</b>
            <button type="button" :aria-pressed="!airborneLeader" :disabled="pending" @click="leaderMode='ground'">地面母机</button>
            <button type="button" :aria-pressed="airborneLeader" :disabled="pending||!supportsAirborne" @click="leaderMode='airborne_position'">空中母机</button>
          </div>
          <div class="mode-selector" role="group" aria-label="子机 Offboard 切换方式">
            <b>子机 Offboard</b>
            <button type="button" :aria-pressed="!autoOffboard" :disabled="pending" @click="offboardMode='manual'">手动切换</button>
            <button type="button" :aria-pressed="autoOffboard" :disabled="pending||!supportsAuto" @click="offboardMode='auto'">自动切换</button>
          </div>
          <div v-if="configuration?.unload?.enabled" class="mode-selector" role="group" aria-label="本次抓取卸力方式">
            <b>抓取卸力</b>
            <button type="button" :aria-pressed="!autoUnload" :disabled="pending" @click="unloadMode='manual'">人工确认</button>
            <button type="button" :aria-pressed="autoUnload" :disabled="pending||!supportsBoard" @click="unloadMode='auto'">板卡自动卸力</button>
          </div>
          <template v-if="airborneLeader">
            <h3>空中母机 · 母机 {{aircraftName('leader')}} 全程人工 Position，子机 {{aircraftName('follower')}} 人工 Position 起飞</h3>
            <p>仅离线验证。先完成双机地面检查与起飞前确认。两机依次人工 Position 起飞，共用悬停门限，分别判稳。连接后锁定模式。</p>
          </template>
          <h3 v-else>地面连接 · 母机 {{aircraftName('leader')}} 保持地面未解锁，子机 {{aircraftName('follower')}} 人工 Position 或 Takeoff 起飞</h3>
          <p v-if="configuration?.unload?.enabled">{{autoUnload?'板卡自动卸力':'抓取后人工确认卸力'}} · {{configuration.unload.duration_s}} s · 保留确认时推力指令的 {{configuration.unload.remaining_pct}}% · 仅离线验证
            <template v-if="autoUnload"><br>末点判稳后先收到 false，再连续收到 true 满 {{configuration.unload.auto_hold_ms}} ms 自动卸力。丢标时仍生效，保留人工确认。起飞前须单独授权。</template>
            <br>{{airborneLeader?'空中卸力须在起飞前单独授权，按子机相对母机的位移保护。':'按子机相对卸力起点的世界位移保护。'}}</p>
          <p v-if="autoOffboard" class="alert">自动切换仅离线验证。启动任务后，判稳和预发送通过即向子机请求一次 Offboard。不会自动解锁或起飞。连接后不可更改。</p>
          <p v-else>等待网页提示后，由飞手手动切换子机 Offboard。</p>
          <p v-if="profile">{{identity('leader')}}　／　{{identity('follower')}}</p>
          <p>连接后锁定航线，只发送心跳与遥测频率请求并读取视觉 SSE。关闭网页不会停止后台任务。</p>
          <details v-if="tuning?.setpoint_hz!=null" class="limits-review">
            <summary>控制 {{tuning.setpoint_hz}} Hz · 发送间隔上限 {{tuning.send_gap_ms}} ms · 心跳 {{tuning.heartbeat_timeout_ms}} ms · EKF 重置 {{tuning.reset_position_m}} m / {{tuning.reset_yaw_deg}}° · {{changedLimits.length}} 项控制与保护设置不同于默认值</summary>
            <p>连接时锁定本次参数。请核对以下改动，放宽保护可能延迟异常处置。PX4 遥测请求频率不变。</p>
            <ul v-if="changedLimits.length"><li v-for="line in changedLimits" :key="line">{{line}}</li></ul>
          </details>
          <p id="ground-consent">点击即确认两机均在地面、未解锁、未进入 Offboard，并授权连接两机与视觉板卡。启动任务需另行确认。</p>
          <p v-if="board?.active" class="alert">请先在「视觉微调数据源」断开视觉板卡，再连接双机地面遥测。</p>
          <p v-if="!available">请先在飞机配置中保存方案，再返回任务核对。</p>
        </div>
        <button class="primary" type="button" aria-describedby="ground-consent" :disabled="!canConnect||!available"
          @keydown="$event.repeat && $event.preventDefault()" @click="act('connect')">一键连接地面遥测</button>
      </section>
      <FlightUnload v-if="busy&&run" :key="run.id" :run="run" :enabled="canUnload" :fresh="fresh" @confirm="confirmUnload"/>
      <details v-if="!busy&&run" class="last">
        <summary>
          上次任务 · {{run.name}} · 子机{{run.offboard_mode==='auto'?'自动':'手动'}}切换 · {{run.phase==='FAULT'?'异常退出':'已结束'}} · {{exitReason(run.reason)}} ·
          <template v-if="!run.unload_status">已停止发送，请核对遥控接管和飞行模式。</template>
          <template v-else-if="run.reason==='UNLOAD_DISARMED'">已停止发送。</template>
          <template v-else>已停止发送，未确认子机上锁，请飞手核对动力和遥控器 Kill 状态。</template>
        </summary>
        <p v-if="run.pair">{{run.leader_mode==='airborne_position'?'空中母机':'地面母机'}} {{run.pair.leader.name}} · SYS {{run.pair.leader.sys_id}}　子机 {{run.pair.follower.name}} · SYS {{run.pair.follower.sys_id}}</p>
        <p v-if="run.csv">logs/{{run.log}} · 写入 {{run.csv.written}} 行 · 丢弃 {{run.csv.dropped}} 行 {{run.csv.error?'· 写入异常':''}}</p>
        <p v-if="run.unload_status">卸力最后阶段 {{run.unload_status.phase}} · 最后推力指令 {{num(run.unload_status.command,4)}}</p>
      </details>
      <p v-if="run?.log_warning" class="alert">{{run.log_warning}}</p>
      <details v-if="!busy&&status?.flight_logs" class="last logs">
        <summary>本机飞行日志 · {{status.flight_logs.length}} / 5 份</summary>
        <p>任务通过启动复核后开始记录，保留最近 5 次。每份含 telemetry.csv 和退出摘要 summary.json。</p>
        <article v-for="log in status.flight_logs" :key="log.folder">
          <strong>{{log.started_at.slice(0,19).replace('T',' ')}} · {{log.name}}</strong>
          <span v-if="log.elapsed_s!=null"> · {{num(log.elapsed_s,1)}} s</span>
          <span v-if="log.waypoint"> · P{{log.waypoint}}</span>
          <span v-if="log.last_phase"> · {{log.last_phase}}</span>
          <p v-if="log.stop_request">{{log.stop_request==='SERVICE_SHUTDOWN'?'服务关闭时请求结束':'网页请求结束或接管'}}</p>
          <p v-if="log.takeover_reason">接管保持 · {{log.takeover_message||log.takeover_reason}}
            <span v-if="log.takeover_detail&&log.takeover_detail!==log.takeover_reason">{{log.takeover_detail}}</span>
          </p>
          <p :class="{alert:log.status==='OPEN'}">{{log.status==='OPEN'?'记录未闭合':'退出原因'}} · {{log.exit_message}}
            <span v-if="log.exit_reason&&log.exit_reason!==log.exit_message">{{log.exit_reason}}</span>
            <span v-if="log.exit_mode"> · 子机最后模式 {{log.exit_mode}}</span>
          </p>
          <p v-if="log.csv" :class="{alert:log.csv.error||log.csv.dropped}">CSV 写入 {{log.csv.written}} 行 · 丢弃 {{log.csv.dropped}} 行
            <span v-if="log.csv.error"> · 写入异常 {{log.csv.error_detail}}</span>
          </p>
          <p v-if="log.warning" class="alert">{{log.warning}}</p>
          <code>logs/flights/{{log.folder}}/</code>
        </article>
      </details>
      <p v-else-if="!busy&&status?.flight_logs===null" class="alert">本机飞行日志目录读取失败，请检查 logs/flights/。</p>

      <MissionDashboard v-if="route&&displayed&&sceneHome" :pose="displayed" :home="sceneHome"
        :leader-name="aircraftName('leader')" :follower-name="aircraftName('follower')"
        :leader-label="profile?.aircraft[profile.leader].label??''" :follower-label="profile?.aircraft[profile.follower].label??''"
        :points="route.points" :targets="targets" :trail="busy?trail:[]" :active="busy&&run?run.active:-1"
        :selected="selected" :editable="!!draft&&canTune" :running="busy" :airborne="busy&&!!run?.follower?.airborne"
        :leader-airborne="busy&&!!run?.leader?.airborne" :paused="busy&&!fresh" :takeover="busy&&(run?.phase==='TAKEOVER_HOLD'||!!run?.unload_status)" @select="selected=$event">
        <template #vision-source>
          <VisionSource :vision="previewData" :status-label="cameraState">
            <div v-if="board" class="board-preview">
              <div class="hint">
                <b>只读预览 · {{board.address}}</b>
                <p>不连接飞控，不发送 MAVLink，不启动闭环。</p>
                <p v-if="board.active&&board.max_rx_ms!=null">本次预览门限 · 本机等待 {{board.max_rx_ms}} ms · 等待加积压 {{board.max_age_ms}} ms · 间隔 {{board.max_gap_ms}} ms。保存后重新连接预览生效。</p>
                <p v-if="board.active">所有实机页面停止刷新 {{board.idle_s}} 秒后，预览自动断开。</p>
              </div>
              <button type="button" :class="board.active?'secondary':'tinted'"
                :disabled="pending||!online||board.stopping" @keydown="$event.repeat && $event.preventDefault()"
                @click="toggleBoard">
                <Icon :name="board.active?'off':'monitor'" :size="16"/>
                {{board.stopping?'正在断开…':board.active?'断开视觉板卡':'连接视觉板卡'}}
              </button>
            </div>
          </VisionSource>
        </template>
        <template #telemetry>
          <div v-if="busy&&run?.leader&&run.follower" class="readings">
            <p v-for="(a,i) in [run.leader,run.follower]" :key="i">
              <b>{{i?'子机':'母机'}} · {{a.mode}} · {{a.armed?'已解锁':'未解锁'}} · {{a.airborne==null?'空地待确认':a.airborne?'空中':'地面'}}</b>
              <template v-if="run.settings.position_age_ms!=null">
                位置 {{num(a.position_ms,1)}} / {{run.settings.position_age_ms}} ms · 航向 {{num(a.yaw_ms,1)}} / {{run.settings.yaw_age_ms}} ms
              </template>
              <template v-else>位置 / 航向帧龄 {{num(a.position_ms,0)}} / {{num(a.yaw_ms,0)}} ms</template>
            </p>
            <p v-if="run.reference">当前目标 {{pose(run.target)}}<br>发送参考 {{pose(run.reference)}}</p>
            <h3>视觉 SSE · {{!fresh?'最后快照':run.sse?'已连接':'未连接'}} · {{run.tag_reason||(run.raw_error_deg!=null?'Tag '+(run.settings.tag_id??0)+' 有效':'等待观测')}}</h3>
            <p>板卡卸力信号 child_power_off · {{fresh?(run.child_power_off??'—'):'—'}}</p>
            <p v-if="run.settings.vision_age_ms!=null">本机等待 {{num(run.tag_age_ms,2)}} / {{run.settings.vision_rx_ms}} ms
              <template v-if="run.tag_backlog_ms!=null"> · 相对积压 {{num(run.tag_backlog_ms,2)}} ms</template><br>
              {{run.tag_capture_age_ms!=null?'总帧龄上界':'等待加积压'}} {{num(frameAge,2)}} / {{run.settings.vision_age_ms}} ms
              · 相邻帧间隔 {{num(run.tag_gap_ms,2)}} / {{run.settings.vision_gap_ms}} ms
            </p>
            <p v-else>接收帧龄 {{num(run.tag_age_ms,0)}} ms</p>
            <p>原始误差 {{num(run.raw_error_deg)}}°　补偿 {{num(run.vision?.vision_offset_deg,2)}}°</p>
            <p v-if="run.vision">跟踪偏差 {{num(run.vision.tracking_error_m,3)}} m　距目标 {{num(run.vision.target_error_m,3)}} m<br>
              已发送 {{run.vision.sent}} 次　最大间隔 {{num(run.vision.max_send_gap_ms)}} ms</p>
            <p>相机 Tag XYZ / mm　{{fresh?vector(run.tag_xyz_mm):'—'}}
              <small v-if="fresh&&run.tag_xyz_reason">{{reasons[run.tag_xyz_reason]??run.tag_xyz_reason}}</small>
            </p>
            <template v-if="run.xyz_status">
              <h3>视觉位置 · {{fresh?xyzLabels[run.xyz_status.status]:'最后快照'}}</h3>
              <p>修正轴 {{xyzAxes}} · 已稳定 {{num(run.xyz_status.stable_s,2)}} s<br>
                母机前 / 左 / 上误差 {{vector(run.xyz_status.error_mm)}} mm<br>
                合成误差 {{num(run.xyz_status.error_norm_mm,1)}} / {{run.xyz?.max_error_mm??'—'}} mm<br>
                累计补偿 {{vector(run.xyz_status.offset_mm)}} mm<br>
                合成补偿 {{num(offsetLength,1)}} / {{run.xyz?.max_offset_mm??'—'}} mm
                <strong v-if="run.xyz_status.saturated"> · 已达上限</strong></p>
            </template>
            <small v-if="run.log">正在记录 · logs/{{run.log}}</small>
            <small v-else>任务通过启动复核后开始记录飞行日志</small>
          </div>
        </template>
        <template #controls>
          <FlightTrim v-if="busy&&run?.trim&&run.active>=0&&['NAVIGATING','WAIT_VISUAL_TARGET','VISUAL_YAW','VISUAL_COMBINED','VISUAL_POSITION'].includes(run.phase)"
            :key="run.id+'-'+run.active+'-'+run.phase" v-model:step="trimStep" :run="run" :enabled="canTrim" @trim="trim"/>
        </template>
        <template #queue>
          <div class="estimate">
            <div v-if="targets[selected]"><b>P{{selected+1}} · WORLD_FLU</b>　{{pose(targets[selected])}}<br>
              {{busy&&run?.unload_status?'卸力前的航线，仅供回看。':busy?'未执行段按当前位姿估算，起飞后会变化。':'仅供预览，起飞前须在地面连接后重新核对。'}}</div>
            <button v-if="!busy" class="tinted" :disabled="!canTune" @click="parameters(selected)">微调与判稳</button>
          </div>
        </template>
        <section class="panel rules">
          <div class="bar"><h2><Icon name="sliders"/>逐点判稳<span class="tag">{{busy?'已锁定':draft?'草稿':available?'已保存':'仅预览'}}</span></h2>
            <button v-if="!busy" class="plain" :disabled="!canTune" @click="parameters()"><Icon name="gear" :size="16"/>实机参数</button>
          </div>
          <template v-if="arrivals&&hover">
            <div class="table-wrap"><table>
              <thead><tr><th>点</th><th>XY / Z / Yaw<br>m / m / °</th><th>连续<br>s</th><th>位置间隔 / 帧龄<br>ms</th><th>速度 / 角速度<br>m/s / °/s</th></tr></thead>
              <tbody><tr v-for="(a,i) in arrivals" :key="i" :class="{active:busy&&i===run?.active,chosen:i===selected}" @click="selected=i">
                <td>P{{i+1}}</td><td>{{a.xy_tolerance_m}} / {{a.z_tolerance_m}} / {{a.yaw_tolerance_deg}}</td>
                <td>{{a.dwell_s}}</td><td>{{a.dwell_s?a.max_gap_ms+' / '+a.max_age_ms:'—'}}</td>
                <td>{{a.dwell_s?a.max_relative_speed_mps+' / '+a.max_relative_yaw_rate_deg_s:'—'}}</td>
              </tr></tbody>
            </table></div>
            <small>普通点 0 s 只判到达容差。末点连续判稳后等待新 Tag 帧。</small>
            <p v-if="tuning?.final_yaw_max_age_ms!=null">末点航向判稳 · 最大帧龄 {{tuning.final_yaw_max_age_ms}} ms · 最大采样间隔 {{tuning.final_yaw_max_gap_ms}} ms</p>
            <p v-if="tuning?.position_age_ms!=null">两机反馈门限 · 位置 {{tuning.position_age_ms}} ms · 航向 {{tuning.yaw_age_ms}} ms<br>
              视觉时限 · 本机等待 {{tuning.vision_rx_ms}} ms · 等待加积压 {{tuning.vision_age_ms}} ms · 相邻帧间隔 {{tuning.vision_gap_ms}} ms</p>
            <p v-if="xyz">末点视觉 XYZ · {{xyz.enabled?'已启用':'关闭'}}
              <br>等待 Tag {{xyz.limit_wait===false?'不限时':xyz.wait_s+' s'}} · 视觉闭环 {{xyz.limit_duration===false?'不限时':xyz.duration_s+' s'}}
              <template v-if="xyz.enabled"> · 方案相机目标 {{vector(xyz.target_mm)}} mm
                <br>最大累计补偿 {{xyz.max_offset_mm}} mm · 视觉误差门限 {{xyz.max_error_mm}} mm
              </template>
              <template v-if="xyz.yaw_enabled"> · 方案 Yaw 目标读数 {{xyz.yaw_target_deg}}°</template>
              <br>板卡极性　{{polarity}}
            </p>
            <p>起飞悬停 {{hover.hover_dwell_s}} s · 速度 ≤ {{hover.hover_max_speed_mps}} m/s · 位移 ≤ {{hover.hover_max_displacement_m}} m<br>
              位置采样间隔 ≤ {{hover.hover_max_gap_ms}} ms · 切换窗口 {{hover.offboard_wait_s}} s<br>
              位置帧龄（判稳 / 切换）{{hover.hover_max_age_ms}} / {{hover.handover_max_age_ms}} ms
              <template v-if="hover.hover_yaw_max_age_ms!=null"><br>
                航向帧龄（判稳 / 切换）{{hover.hover_yaw_max_age_ms}} / {{hover.handover_yaw_max_age_ms}} ms
              </template>
            </p>
          </template>
          <template v-if="busy&&run">
            <p v-if="!run.arrivals">旧版后台 · 到达容差 XY / Z / Yaw 为 {{run.settings.tolerance.join(' / ')}}。悬停速度上限 {{run.settings.hover_max_speed_mps}} m/s，切换帧龄 {{run.settings.handover_max_age_ms}} ms。</p>
            <p>本次参考限速 {{run.settings.speed}} m/s、{{run.settings.yaw_rate}} °/s。<template v-if="run.settings.feedback_age_ms!=null">飞控位置和航向帧龄上限 {{run.settings.feedback_age_ms}} ms。</template></p>
            <p>Tag {{run.settings.tag_id}} · Yaw 增益 {{run.settings.gain_per_s}} /s · 修正速率 {{run.settings.max_yaw_rate_deg_s}} °/s · 限幅 ±{{run.settings.max_offset_deg}}°</p>
          </template>
        </section>
      </MissionDashboard>
      <p v-else class="loading">{{busy?'等待两机遥测，请勿切换模式。':'正在读取实机方案…'}}</p>
      <section v-if="busy&&run&&displayed&&sceneHome&&run.phase==='GROUND_REVIEW'&&!run.released" :key="run.id" class="panel review">
        <div>
          <h2 id="preflight-title"><Icon name="route"/>起飞前确认</h2>
          <p class="alert" v-if="autoOffboard">子机自动切换 Offboard · 仅离线验证。启动即授权判稳和预发送后自动请求一次，最多等待 {{run.settings.auto_confirm_s??3}} 秒确认。请事先核实遥控器能退出 Offboard。</p>
          <p v-if="run.pair">仅子机 {{run.pair.follower.name}}（SYS {{run.pair.follower.sys_id}}）接收位置与航向目标。视觉仅接受 Tag {{run.settings.tag_id}}。母机 {{run.pair.leader.name}} {{airborneLeader?'由飞手全程保持 Position。':'保持地面未解锁。'}}</p>
          <p v-if="airborneLeader" class="alert">空中母机 · 仅离线验证。地面预览无法预测起飞后的绝对高度，指定相对高度将叠加母机实时高度。未排除串控或异常 Kill 时请勿启动。</p>
          <ol id="preflight-checks" aria-labelledby="preflight-title">
            <li v-for="(text,key) in reviewChecks" :key="key">{{text}}</li>
          </ol>
        </div>
        <div>
          <h3>{{run.name}} · v{{run.base.version}} · {{run.points.length}} 个航点</h3>
          <p v-if="run.settings.wait_s!=null">末点判稳后等待 Tag {{run.settings.limit_wait===false?'不限时':run.settings.wait_s+' 秒'}}，激活后视觉闭环持续 {{run.settings.limit_duration===false?'不限时':run.settings.duration_s+' 秒'}}。</p>
          <p v-if="run.settings.limit_wait!=null">丢标、帧超时或断连后冻结最后有效的视觉补偿，子机继续跟随补偿后的相对末点，等待不限时。重新判稳后沿用该补偿继续闭环。</p>
          <template v-if="run.settings.position_age_ms!=null">
            <p>两机位置 / 航向门限 {{run.settings.position_age_ms}} / {{run.settings.yaw_age_ms}} ms。
              视觉本机等待 / 等待加积压 / 相邻帧间隔 {{run.settings.vision_rx_ms}} / {{run.settings.vision_age_ms}} / {{run.settings.vision_gap_ms}} ms。
              人工接管保持 {{run.settings.takeover_timeout_s}} 秒。</p>
            <p class="alert" v-if="run.settings.position_age_ms>1000||run.settings.yaw_age_ms>1000||run.settings.vision_rx_ms>200||run.settings.vision_age_ms>200||run.settings.vision_gap_ms>200">
              反馈或视觉时限已放宽，控制器可能使用较早的数据。请核对本次任务的时限。</p>
          </template>
          <p v-if="run.settings.setpoint_hz!=null">子机指令 {{run.settings.setpoint_hz}} Hz · 预发送至少 {{run.settings.prestream_duration_s}} s 且 {{run.settings.prestream_count}} 次 · 最大间隔 {{run.settings.send_gap_ms}} ms<br>
            心跳 / 着陆状态 / 估计器 / 里程计时限 {{run.settings.heartbeat_timeout_ms}} / {{run.settings.landed_timeout_ms}} / {{run.settings.estimator_timeout_ms}} / {{run.settings.reset_timeout_ms}} ms<br>
            EKF 重置上限 {{run.settings.reset_position_m}} m、{{run.settings.reset_yaw_deg}}°，前后帧间隔 ≤ {{run.settings.reset_pair_gap_ms}} ms
            <template v-if="run.unload?.enabled"><br>卸力{{airborneLeader?'相对母机':'世界'}}位移上限 {{run.settings.unload_displacement_m}} m · 异常接管 {{run.settings.unload_takeover_s}} s</template>
          </p>
          <p>授权后有 {{run.settings.hover_timeout_s??60}} 秒完成起飞和悬停。连续稳定 {{run.settings.hover_dwell_s??2}} 秒后开始预发送。进入 WAIT_OFFBOARD 后另计 {{run.settings.offboard_wait_s??5}} 秒，悬停复检不重置倒计时。</p>
          <p v-if="airborneLeader">先由飞手将母机起飞并稳定悬停，再起飞子机。两机均使用 Position，母机始终保持 Position。</p>
          <p v-else-if="run.settings.takeoff_height_m">若使用 Takeoff，请核对离地高度 {{run.settings.takeoff_height_m}} ± {{run.settings.takeoff_tolerance_m}} m。Position 起飞不使用此高度。</p>
          <p v-if="run.xyz?.enabled" class="alert">已启用末点视觉 XYZ（仅离线验证）。相机目标 {{vector(run.xyz.target_mm)}} mm，
            安装角 R/P/Y {{vector(run.xyz.camera_rpy_deg)}}°，修正轴 {{xyzAxes}}。
            最大累计补偿 {{run.xyz.max_offset_mm}} mm，视觉误差门限 {{run.xyz.max_error_mm}} mm。请核对标定、方向及净空。</p>
          <p v-if="run.xyz?.enabled&&run.xyz.camera_axes.some((on,i)=>on&&!run.visual_axes?.[i])" class="alert">
            有测量轴因安装角或运动轴限制不参与修正。请核对下方生效轴。
          </p>
          <p v-if="run.xyz" :class="{alert:run.xyz.yaw_enabled&&run.xyz.polarity[3]===1}">
            板卡极性　{{polarity}}<template v-if="run.xyz.yaw_enabled"> · Yaw 目标读数 {{run.xyz.yaw_target_deg}}°</template>
          </p>
          <p v-if="firstRelativeHeight">
            P{{firstRelativeHeight.point}} 预计离地 {{num(firstRelativeHeight.height,3)}} m，以子机起飞前位置为零点。子机高于目标时下降，低于目标时上升。请核对航线净空。
          </p>
          <p v-if="!ready" role="status">等待两机地面状态、{{airborneLeader?'双机 Position':'子机 Position 或 Takeoff'}} 和视觉 SSE 连接。此时允许没有 Tag。</p>
          <label v-if="airborneUnload" class="air-grant">
            <input type="checkbox" aria-label="单独授权本次空中卸力" v-model="airGrant" :disabled="pending||!ready">
            <span><b>单独授权本次空中卸力</b><br>
              我已核实母机有承载子机的推力余量，机械臂能锁止并独立承重。程序不能测量承重，Kill 由飞手控制。</span>
          </label>
          <label v-if="autoUnload" class="air-grant">
            <input type="checkbox" aria-label="单独授权本次板卡自动卸力" v-model="boardGrant" :disabled="pending||!ready">
            <span><b>单独授权本次板卡自动卸力</b><br>
              已确认本机板卡只在机械臂锁稳并可独立承重后发送 true。末点判稳后先收到 false，再连续收到 true 满 {{run.unload?.auto_hold_ms}} ms 即退出定点并卸力，Tag 被遮挡时仍生效。最终由飞手手动 Kill。</span>
          </label>
          <button class="primary" type="button" aria-describedby="preflight-checks" :disabled="!canStart"
            @keydown="$event.repeat && $event.preventDefault()" @click="act('start')">一键确认全部事项并启动任务</button>
        </div>
      </section>
      <dialog ref="sheet" class="flight-dialog" @cancel.prevent="closeSheet" @click.self="closeSheet">
        <FlightEditor v-if="sheetIndex!==undefined&&draft&&status.defaults" :draft="draft" :defaults="status.defaults"
          :initial="sheetIndex" :pending="pending" :can-save="canTune" @close="closeSheet" @save="saveRoute"/>
      </dialog>
    </template>
  </main>
</template>
<style scoped>
.limits-review{margin:8px 0;padding:8px 10px;border:1px solid #e5c798;border-radius:8px;background:#fffaf1;font-size:13px}
.limits-review summary{cursor:pointer;font-weight:600}
.limits-review ul{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,285px),1fr));gap:5px 16px;padding-left:18px;font-variant-numeric:tabular-nums;overflow-wrap:anywhere}
.flight{padding-bottom:24px}
.flight-dialog{max-width:min(760px,96vw)}
.runbar,.estimate{justify-content:space-between;flex-wrap:wrap}
.banner{position:sticky;top:6px;z-index:5;box-shadow:0 3px 8px #16325c0d;overflow-wrap:anywhere}
.banner>div,.ground>div{flex:1 1 360px}
.mode-selector,.hover-pair{display:flex;align-items:center;flex-wrap:wrap;gap:6px 10px;margin:6px 0 10px}
.board-preview{border-top:1px solid var(--line);padding-top:12px;display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
.board-preview b{color:var(--ink)}
.board-preview button{min-height:36px}
.mode-selector button{border:1px solid #c6d4e9;background:white;color:#244269}
.mode-selector button[aria-pressed=true]{border-color:var(--blue);background:var(--blue);color:white}
.banner .hover-pair span{background:#fff5e4;color:#89510d;border-radius:6px;padding:3px 9px}
.banner .hover-pair .qualified{background:#def6ee;color:#006551}
.banner span,.last,.estimate,.readings,.rules,.review{font-size:13px;color:#526581;line-height:1.7}
.banner.urgent,.urgent span,.urgent p{background:#ffeded;border-color:#f3babb;color:#a71e28}
#ground-consent{margin-top:6px;font-size:13px;font-weight:600}
.last{margin:0 0 13px;overflow-wrap:anywhere}
.logs{background:#fff;border:1px solid var(--line);border-radius:12px;padding:10px 16px}
.logs summary,.logs strong{color:var(--ink);font-weight:600}
.logs article{border-top:1px solid var(--line);margin-top:9px;padding-top:9px}
.logs code{user-select:all;font-size:12px}
summary{cursor:pointer}
.readings{padding:0 19px 15px;overflow-wrap:anywhere}
.readings b{margin-right:12px}
.readings h3{margin:10px 0 4px;padding-top:9px;border-top:1px solid var(--line)}
.estimate{display:flex;align-items:center;gap:8px;padding:11px 18px;border-top:1px solid var(--line)}
.estimate b,h2,h3{color:var(--ink)}
.runbar h3,.banner h2{color:inherit}
.rules{padding-bottom:14px}
.rules p,.rules small{display:block;padding:7px 18px 0}
.table-wrap{overflow:auto;max-height:270px}
table{border-collapse:collapse;width:100%;font-size:12px;text-align:center;white-space:nowrap}
th{background:#f5f7fb;font-weight:550;position:sticky;top:0}
td,th{padding:6px 7px;border-bottom:1px solid var(--line)}
tbody tr{cursor:pointer}
.chosen,tbody tr:hover{background:#eef4ff;color:#2358ba}
.active{background:#e4f8f3;color:#007965;font-weight:600}
.review{padding:16px 19px;margin-top:16px;display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,400px),1fr));gap:16px;align-items:center}
.review h3{margin-bottom:7px}
.review ol{margin:8px 0 0;padding-left:22px}
.review li+li{margin-top:4px}
.review li::marker{color:var(--blue);font-weight:600}
.review [role=status]{margin-top:8px;color:#985107}
.review button{width:100%;margin:14px 0 7px}
.air-grant{display:flex;align-items:flex-start;gap:10px;margin-top:12px;padding:12px;border:1px solid #e7bd77;border-radius:9px;background:#fff7e9;color:#7b480f;cursor:pointer}
.air-grant input{width:18px;height:18px;flex:none;margin-top:2px}
@media(max-width:620px){
  .banner{top:0;gap:5px}.banner h2{font-size:14px}.banner p,.banner span{font-size:11px}
  .banner button,.ground button{width:100%}.readings{padding-inline:11px}
}
@media(max-height:480px){.banner{position:static}}
</style>
