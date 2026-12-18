<script setup lang="ts">
import {computed,onMounted,onUnmounted,ref} from 'vue'
type Point={forward_m:number,left_m:number,up_m:number,relative_yaw_deg:number}
type Plan={leader_vehicle_id:string,follower_vehicle_id:string,frame_id:string,relative_yaw_deg:number,upper_height_m:number,first_horizontal:{forward_m:number,left_m:number},lower_height_m:number,waypoints:Point[]}
type Limits={speed_mps:number,yaw_rate_deg_s:number,xy_tolerance_m:number,z_tolerance_m:number,yaw_tolerance_deg:number,feedback_age_ms:number}
type YawParams={sign:number|'',gain_per_s:number,filter_tau_s:number,deadband_deg:number,max_rate_deg_s:number,max_offset_deg:number,max_age_ms:number}
type YawPreview={nominal_relative_yaw_deg:number,relative_target_yaw_deg:number,offset_deg:number,raw_error_deg:number|null,filtered_error_deg:number|null,saturated:boolean,reason:string,parameters:YawParams}
type Mission={revision:number,started:boolean,plan:Plan,limits:Limits,stage:string|null,next_stage:string|null,status:string,can_edit_next:boolean,can_confirm:boolean,can_simulate_arrival:boolean,can_start_visual_yaw:boolean,visual_yaw:YawPreview|null}
type Vision={connected:boolean,usable:boolean,age_ms:number|null,reason:string,target:null|{frame_id:number,tag_id:number,stamp_ns:number,tag_xyz_mm:number[],arm_yaw_deg:number,aircraft_yaw_deg:number,yaw_error_deg:number,yaw_ok:boolean}}
const mission=ref<Mission|null>(null), vision=ref<Vision|null>(null)
const draft=ref<Plan|null>(null), limits=ref<Limits|null>(null)
const point=ref<Point>({forward_m:2,left_m:0,up_m:.5,relative_yaw_deg:90})
const busy=ref(false), error=ref(''), connection=ref(false)
const yawParams=ref<YawParams>({sign:'',gain_per_s:1,filter_tau_s:.25,deadband_deg:.5,max_rate_deg_s:5,max_offset_deg:15,max_age_ms:200})
const yawFields=[['gain_per_s','积分增益 / s⁻¹'],['filter_tau_s','滤波时间常数 / s'],['deadband_deg','误差死区 / °'],['max_rate_deg_s','补偿速率上限 / °/s'],['max_offset_deg','累计补偿上限 / °']] as const
const syntheticYaw=ref(1)
type DirectionSample={world_deg:number|'',px4_deg:number|'',visual_error_deg:number|''}
const before=ref<DirectionSample>({world_deg:'',px4_deg:'',visual_error_deg:''})
const after=ref<DirectionSample>({world_deg:'',px4_deg:'',visual_error_deg:''})
const dirFields=[['world_deg','WORLD_FLU'],['px4_deg','PX4'],['visual_error_deg','视觉误差']] as const
const review=ref<null|{deltas_deg:Record<string,number>,suggested_sign:number|null,reason:string}>(null)
const canReview=computed(()=>[...Object.values(before.value),...Object.values(after.value)].every(v=>typeof v==='number'&&Number.isFinite(v)))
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
async function yawAction(name:string,data:object={}){await submit(async()=>{if(mission.value)adopt(await fetchJson('/api/visual-yaw/'+name,'POST',{revision:mission.value.revision,...data}))})}
async function reviewDirection(){await submit(async()=>{review.value=await fetchJson('/api/visual-direction-review','POST',{before:before.value,after:after.value})})}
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
        <div class="notice">实际 SSE 仅用于观测，不参与下方合成数据演练。XYZ 期望位置与外参仍待标定。</div>
      </section>
      <section class="panel">
        <div class="panel-head"><h2>视觉 Yaw 外环演练</h2><span class="pill amber">合成数据 · 不控制飞机</span></div>
        <p class="subtle">最终航点保持后启动。XYZ 与任务队列不变，仅计算 WORLD_FLU 相对航向补偿。</p>
        <fieldset :disabled="!!mission.visual_yaw||busy">
          <div class="formgrid">
            <label>视觉航向方向<select v-model.number="yawParams.sign"><option value="">请选择方向（仅演练）</option><option :value="1">+1 同向</option><option :value="-1">−1 反向</option></select></label>
            <label v-for="[key,label] in yawFields" :key="key">{{label}}<input type="number" step="any" v-model.number="yawParams[key]"></label>
          </div>
        </fieldset>
        <p class="subtle">默认数值仅是演练参数，尚未通过真实飞机响应验证。</p>
        <div v-if="!mission.visual_yaw" class="actions"><button :disabled="busy||!connection||!mission.can_start_visual_yaw||yawParams.sign===''" @click="yawAction('start',{parameters:yawParams})">进入视觉 Yaw 演练</button></div>
        <template v-else>
          <div class="metrics">
            <div><small>名义相对 Yaw / °</small><strong>{{mission.visual_yaw.nominal_relative_yaw_deg.toFixed(2)}}</strong></div>
            <div><small>累计补偿 / °</small><strong>{{mission.visual_yaw.offset_deg.toFixed(2)}}</strong></div>
            <div><small>相对 Yaw 候选 / °</small><strong>{{mission.visual_yaw.relative_target_yaw_deg.toFixed(2)}}</strong></div>
            <div><small>滤波误差 / °</small><strong>{{mission.visual_yaw.filtered_error_deg?.toFixed(2)??'—'}}</strong></div>
          </div>
          <div class="detail"><span>状态：{{mission.visual_yaw.reason}}</span><span>补偿饱和：{{mission.visual_yaw.saturated?'是':'否'}}</span></div>
          <label>合成视觉误差 / °<input type="number" step=".1" v-model.number="syntheticYaw"></label>
          <div class="actions">
            <button :disabled="busy||!connection" @click="yawAction('sample',{valid:true,error_deg:syntheticYaw,samples:20})">模拟 1 秒误差</button>
            <button class="secondary" :disabled="busy||!connection" @click="yawAction('sample',{valid:false,samples:20})">模拟丢标 1 秒</button>
            <button class="secondary" :disabled="busy||!connection" @click="yawAction('stop')">退出演练</button>
          </div>
        </template>
      </section>
      <section class="panel">
        <div class="panel-head"><h2>地面航向方向核验</h2><span class="pill amber">人工录入</span></div>
        <p class="subtle">两机未解锁、母机和机械臂保持不动。记录子机旋转前后的三组角度；工具只给出符号建议，不启用飞行控制。</p>
        <div class="formgrid">
          <label v-for="[key,label] in dirFields" :key="'before-'+key">旋转前 {{label}} / °<input type="number" step="any" v-model.number="before[key]" @input="review=null"></label>
          <label v-for="[key,label] in dirFields" :key="'after-'+key">旋转后 {{label}} / °<input type="number" step="any" v-model.number="after[key]" @input="review=null"></label>
        </div>
        <div class="actions"><button class="secondary" :disabled="busy||!connection||!canReview" @click="reviewDirection">计算方向建议</button></div>
        <div v-if="review" class="notice">WORLD Δ {{review.deltas_deg.world_deg.toFixed(2)}}° · PX4 Δ {{review.deltas_deg.px4_deg.toFixed(2)}}° · 视觉 Δ {{review.deltas_deg.visual_error_deg.toFixed(2)}}°。
          {{review.suggested_sign===null?'数据不充分或角度不一致，请复核。':'建议方向 '+(review.suggested_sign===1?'+1':'−1')+'；需人工复核真实量测。'}}
        </div>
      </section>
    </div>
    <div v-if="error" role="alert" class="error">{{error}}</div>
  </main>
  <main v-else class="loading">等待本地 WebUI 服务连接…</main>
</template>
