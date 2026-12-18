<script setup lang="ts">
import {computed,onMounted,onUnmounted,ref} from 'vue'
type Point={forward_m:number,left_m:number,up_m:number,relative_yaw_deg:number}
type Plan={leader_vehicle_id:string,follower_vehicle_id:string,frame_id:string,relative_yaw_deg:number,upper_height_m:number,first_horizontal:{forward_m:number,left_m:number},lower_height_m:number,waypoints:Point[]}
type Limits={speed_mps:number,yaw_rate_deg_s:number,xy_tolerance_m:number,z_tolerance_m:number,yaw_tolerance_deg:number,feedback_age_ms:number}
type Mission={revision:number,started:boolean,plan:Plan,limits:Limits,stage:string|null,next_stage:string|null,status:string,can_edit_next:boolean,can_confirm:boolean,can_simulate_arrival:boolean}
type Vision={connected:boolean,usable:boolean,age_ms:number|null,reason:string,target:null|{frame_id:number,tag_id:number,stamp_ns:number,tag_xyz_mm:number[],arm_yaw_deg:number,aircraft_yaw_deg:number,yaw_error_deg:number,yaw_ok:boolean}}
const mission=ref<Mission|null>(null), vision=ref<Vision|null>(null)
const draft=ref<Plan|null>(null), limits=ref<Limits|null>(null)
const point=ref<Point>({forward_m:2,left_m:0,up_m:.5,relative_yaw_deg:90})
const busy=ref(false), error=ref(''), connection=ref(false)
const actions:Record<string,string>={ALIGN_YAW:'航向对齐',ASCEND:'上升',TRANSIT:'平移',DESCEND:'下降'}
const fields=[['forward_m','X / m'],['left_m','Y / m'],['up_m','Z / m'],['relative_yaw_deg','Yaw / °']] as const
const limitFields=[['speed_mps','参考速度 / m/s'],['yaw_rate_deg_s','航向参考角速度 / °/s'],['xy_tolerance_m','水平容差 / m'],['z_tolerance_m','高度容差 / m'],['yaw_tolerance_deg','航向容差 / °'],['feedback_age_ms','反馈年龄 / ms']] as const
const stages=computed(()=>['ALIGN_YAW','ASCEND','TRANSIT','DESCEND',...(mission.value?.plan.waypoints??[]).map((_,i)=>'P'+(i+1))])
const pendingIndex=computed(()=>Math.max(0,stages.value.indexOf(mission.value?.stage??'')-3))
const hasNext=computed(()=>pendingIndex.value<(mission.value?.plan.waypoints.length??0))
function copy<T>(v:T):T{return JSON.parse(JSON.stringify(v))}
function adopt(m:Mission,reset=false){if(mission.value&&m.revision<mission.value.revision)return;mission.value=m;if(!draft.value||reset){draft.value=copy(m.plan);limits.value=copy(m.limits)}}
async function fetchJson(path:string,method='GET',data?:object){
  const response=await fetch(path,{method,headers:data?{'Content-Type':'application/json'}:{},body:data?JSON.stringify(data):undefined,cache:'no-store'})
  if(!response.ok){const message=await response.json().catch(()=>({detail:response.statusText}));throw new Error(typeof message.detail==='string'?message.detail:JSON.stringify(message.detail))}
  return response.json()
}
async function refresh(){
  if(busy.value)return
  try{const result=await fetchJson('/api/state');if(busy.value)return;vision.value=result.vision;adopt(result.mission);connection.value=true}
  catch{connection.value=false}
}
let timer:ReturnType<typeof setInterval>
onMounted(()=>{refresh();timer=setInterval(refresh,200)})
onUnmounted(()=>clearInterval(timer))
async function submit(fn:()=>Promise<void>){
  if(!mission.value||busy.value||!connection.value)return
  busy.value=true;error.value=''
  try{await fn()}catch(e){error.value=String(e)}finally{busy.value=false;refresh()}
}
function addPoint(){if(draft.value)draft.value.waypoints.push(copy(point.value))}
function loadNext(){const next=mission.value?.plan.waypoints[pendingIndex.value];if(next)point.value=copy(next)}
async function saveStart(start:boolean){await submit(async()=>{
  if(!draft.value||!limits.value||!mission.value)return
  const m=await fetchJson('/api/plan','PUT',{revision:mission.value.revision,plan:draft.value,limits:limits.value})
  adopt(m,true)
  if(start)adopt(await fetchJson('/api/rehearsal/start','POST',{revision:m.revision}))
})}
async function action(name:string){await submit(async()=>{if(mission.value)adopt(await fetchJson('/api/rehearsal/'+name,'POST',{revision:mission.value.revision}),name==='reset')})}
async function edit(action:string){await submit(async()=>{if(mission.value)adopt(await fetchJson('/api/next-waypoint','POST',{revision:mission.value.revision,expected_stage:mission.value.stage,action,point:point.value}))})}
</script>

<template>
  <header class="top"><div><h1>双机任务工作台</h1><p>相对导航 · 航点规划 · 视觉观测</p></div><div class="status"><span class="pill amber">离线演练，不发送飞行指令</span><span :class="['pill',connection?'green':'amber']">{{connection?'服务在线':'等待连接'}}</span></div></header>
  <main v-if="draft && limits && mission" class="layout">
    <section class="panel setup">
      <div class="panel-head"><h2>任务配置</h2><span class="subtle">WORLD_FLU / 主机相对 FLU</span></div>
      <fieldset :disabled="mission.started || busy">
        <div class="formgrid">
          <label>主机<select v-model="draft.leader_vehicle_id"><option>body_5</option><option>body_4</option></select></label>
          <label>从机<select v-model="draft.follower_vehicle_id"><option>body_4</option><option>body_5</option></select></label>
          <label>上升相对高度 / m<input type="number" step=".1" v-model.number="draft.upper_height_m"></label>
          <label>下降相对高度 / m<input type="number" step=".1" v-model.number="draft.lower_height_m"></label>
          <label>平移 X / m<input type="number" step=".1" v-model.number="draft.first_horizontal.forward_m"></label>
          <label>平移 Y / m<input type="number" step=".1" v-model.number="draft.first_horizontal.left_m"></label>
          <label>初始相对航向 / °<input type="number" step="1" v-model.number="draft.relative_yaw_deg"></label>
        </div>
        <h3>参考速度及到达容差</h3>
        <div class="formgrid"><label v-for="[key,label] in limitFields" :key="key">{{label}}<input type="number" step="any" v-model.number="limits[key]"></label></div>
        <div class="panel-head"><h3>预设后续航点</h3><button class="secondary" @click="addPoint">＋ 添加</button></div>
        <p v-if="draft.waypoints.length===0" class="subtle">暂无额外航点；也可在下降到达后临时添加。</p>
        <div v-for="(p,i) in draft.waypoints" :key="i" class="waypoint">
          <div class="panel-head"><strong>P{{i+1}}</strong><button class="secondary small" @click="draft.waypoints.splice(i,1)">删除</button></div>
          <div class="formgrid four"><label v-for="[key,label] in fields" :key="key">{{label}}<input type="number" step="any" v-model.number="p[key]"></label></div>
        </div>
      </fieldset>
      <div class="actions"><button :disabled="busy||!connection||mission.started" class="secondary" @click="saveStart(false)">保存草案</button><button :disabled="busy||!connection||mission.started" @click="saveStart(true)">开始离线演练</button></div>
    </section>
    <div class="right">
      <section class="panel">
        <div class="panel-head"><h2>阶段流程</h2><span class="pill">{{mission.status}}</span></div>
        <div class="stages"><div v-for="(stage,i) in stages" :key="stage" :class="['stage',{active:stage===mission.stage,done:stages.indexOf(mission.stage??'')>i}]"><span>{{i+1}}</span><strong>{{actions[stage]??stage}}</strong><small>{{stage===mission.stage?'当前':stage===mission.next_stage?'下一阶段':''}}</small></div></div>
        <div v-if="mission.started" class="actions"><button :disabled="busy||!connection||!mission.can_confirm" @click="action('next')">确认下一阶段</button><button class="secondary" :disabled="busy||!connection||!mission.can_simulate_arrival" @click="action('simulate_arrival')">模拟到达</button><button class="secondary" :disabled="busy" @click="action('reset')">重置演练</button></div>
        <div class="panel-head"><h3>临时编辑下一目标</h3><span class="pill" :class="mission.can_edit_next?'green':'amber'">{{mission.can_edit_next?'到达后可编辑':'等待 DESCEND / 航点到达'}}</span></div>
        <fieldset :disabled="!mission.can_edit_next||busy||!connection">
          <div class="formgrid four"><label v-for="[key,label] in fields" :key="key">{{label}}<input type="number" step="any" v-model.number="point[key]"></label></div>
          <div class="actions"><button class="secondary" :disabled="!hasNext" @click="loadNext">读取下一点</button><button class="secondary" :disabled="!hasNext" @click="edit('replace_next')">修改下一点</button><button @click="edit('insert_next')">插入下一点</button></div>
        </fieldset>
        <p class="subtle">保存编辑不会开始移动；确认下一阶段才会推进演练状态。</p>
      </section>
      <section class="panel">
        <div class="panel-head"><h2>视觉微调数据源</h2><span :class="['pill',vision?.usable?'green':'amber']">{{vision?.usable?'有效':vision?.reason??'未连接'}}</span></div>
        <p class="subtle">母机相机 · 子机底部 Tag · OpenCV 相机坐标系</p>
        <div class="metrics">
          <div v-for="(name,i) in ['X 右','Y 下','Z 前']" :key="name"><small>{{name}} / mm</small><strong>{{vision?.target?.tag_xyz_mm[i]?.toFixed(2)??'—'}}</strong></div>
          <div><small>Yaw Error / °</small><strong>{{vision?.target?.yaw_error_deg?.toFixed(2)??'—'}}</strong></div>
        </div>
        <div class="detail"><span>Tag ID: {{vision?.target?.tag_id??'—'}}</span><span>数据年龄: {{vision?.age_ms??'—'}} ms</span><span>Yaw OK: {{vision?.target?.yaw_ok??'—'}}</span></div>
        <div class="notice">目标位姿与相机外参待标定。视觉微调控制未启用；当前只订阅和显示目标数据。</div>
      </section>
    </div>
    <div v-if="error" role="alert" class="error">{{error}}</div>
  </main>
  <main v-else class="loading">等待本地 WebUI 服务连接…</main>
</template>
