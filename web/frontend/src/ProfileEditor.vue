<script setup lang="ts">
import {computed,onUnmounted,ref,watch} from 'vue'
import AircraftDialog from './AircraftDialog.vue'
import AircraftFields from './AircraftFields.vue'
import Icon from './Icon.vue'
import {assignRole,chooseRole,selected} from './aircraft'
import {checkAircraft,roleName,roles,type FrameOptions,type Profile,type Role} from './workbench'

const props=defineProps<{profile:Profile;locked:boolean;stale:boolean;frames?:FrameOptions|null}>()
const emit=defineEmits<{reset:[],editing:[boolean]}>()
const editor=ref<{original?:string}>()
watch(editor,v=>emit('editing',!!v),{flush:'sync'})
onUnmounted(()=>emit('editing',false))
const confirm=ref<HTMLDialogElement>()
const removing=ref('')
const entries=computed(()=>Object.entries(props.profile.aircraft))
const pendingFrames=computed(()=>{
  const frames=props.frames
  if(!frames)return []
  return entries.value.flatMap(([id,a])=>{
    if(!a.enabled)return []
    const known=Object.hasOwn(frames.known,id)
    const check=known?frames.known[id]:frames.shared
    // An existing aircraft can still match a specific reviewed frame even
    // when the project no longer has a single common frame for new aircraft.
    if(a.frame_check&&(known?check===a.frame_check:Object.values(frames.known).includes(a.frame_check)))return []
    return [{id,a,check}]
  })
})
const warning=computed(()=>{
  if(props.locked)return ''
  const p=props.profile
  for(const [id,a] of entries.value){
    const error=checkAircraft(p,id,a,id)
    if(error)return error
    if(!selected(p,id))continue
    if(!a.enabled)return '本次'+roleName[a.role]+' '+id+' 已停用，连接前请启用或更换。'
  }
  return ''
})
function changeRole(id:string,event:Event){
  if(props.locked)return
  const role=(event.target as HTMLSelectElement).value as Role
  if(selected(props.profile,id))assign(id,role)
  else chooseRole(props.profile,id,role)
}
function assign(id:string,role=props.profile.aircraft[id].role){
  if(!props.locked)assignRole(props.profile,id,role)
}
function askRemove(id:string){
  removing.value=id
  confirm.value?.showModal()
}
function remove(){
  if(!props.locked&&!selected(props.profile,removing.value))delete props.profile.aircraft[removing.value]
  confirm.value?.close()
}
// Keep the open editor read-only during another tab's flight session. A pending
// deletion, unlike an edit, must be confirmed again against the latest fleet.
watch(()=>props.profile,()=>{editor.value=undefined})
watch([()=>props.profile,()=>props.locked,()=>props.stale],()=>confirm.value?.close())
</script>

<template>
  <section class="config-page">
    <section class="panel fleet">
      <div class="bar">
        <h2><Icon name="layers"/>飞机列表<span class="count">{{entries.length}} 架</span></h2>
        <div class="group">
          <button class="secondary small" :disabled="locked||!profile.aircraft[profile.leader].enabled||!profile.aircraft[profile.follower].enabled" @click="assign(profile.follower,'leader')"><Icon name="arrows" :size="16"/>交换母机与子机</button>
          <button class="primary small" :disabled="locked" @click="editor={}"><Icon name="plus" :size="16"/>新建飞机</button>
        </div>
      </div>
      <fieldset class="inputs pair" :disabled="locked">
        <label v-for="role in roles" :key="role" :class="role==='leader'?'mother':'child'">
          本次{{roleName[role]}}{{role==='leader'?' · 相对导航参考':' · 接收位置目标'}}
          <select :aria-label="'本次'+roleName[role]" :value="profile[role]" @change="assign(($event.target as HTMLSelectElement).value,role)">
            <option v-for="[id,a] in entries" :value="id" :key="id" :disabled="!a.enabled">
              {{id}}{{a.label?' · '+a.label:''}} · SYS {{a.sys_id}} · {{a.ip}}{{a.enabled?'':'（停用）'}}
            </option>
          </select>
        </label>
      </fieldset>
      <div class="fleet-row fleet-head">
        <span>飞机编号 / 名称</span><span>飞机角色</span><span>飞机 IP / 远端端口</span>
        <span>系统 ID</span><span>本地端口</span><span>启用</span><span>本次任务</span><span>管理</span>
      </div>
      <div v-for="[id,a] in entries" :key="id" class="fleet-row vehicle" :data-aircraft="id">
        <div class="vehicle-name" :title="[id,a.label].filter(Boolean).join(' · ')">
          <i :class="a.role==='leader'?'mother':'child'"><Icon :name="a.role==='leader'?'hexacopter':'drone'" :size="21"/></i>
          <div><b>{{id}}</b><span v-if="a.label">{{a.label}}</span></div>
        </div>
        <select :aria-label="id+' 角色'" :disabled="locked||!a.enabled" :value="a.role" @change="changeRole(id,$event)">
          <option v-for="role in roles" :value="role" :key="role">{{roleName[role]}}</option>
        </select>
        <span class="endpoint">{{a.ip || '未填 IP'}}:{{a.remote_port}}</span>
        <span class="sys"><em>系统 ID </em>{{a.sys_id}}</span>
        <span class="port"><em>本地端口 </em>{{a.local_port}}</span>
        <label class="toggle"><input type="checkbox" :aria-label="'启用 '+id" :disabled="locked" v-model="a.enabled"><i/></label>
        <div class="assignment">
          <span v-if="selected(profile,id)" :class="a.role==='leader'?'mother':'child'">
            <Icon name="check" :size="15"/>本次{{roleName[a.role]}}
          </span>
          <button v-else-if="a.enabled" class="tinted" :disabled="locked" @click="assign(id)">设为本次{{roleName[a.role]}}</button>
          <span v-else class="hint">备用 · 已停用</span>
        </div>
        <div class="management">
          <button class="plain" :aria-label="'编辑 '+id" :disabled="locked" @click="editor={original:id}">编辑</button>
          <button class="icon delete" :aria-label="'删除 '+id" :title="selected(profile,id)?'请先选择另一架飞机':'删除备用飞机'"
            :disabled="locked||selected(profile,id)" @click="askRemove(id)"><Icon name="trash" :size="16"/></button>
        </div>
      </div>
      <div v-for="{id,a,check} in pendingFrames" :key="'frame:'+id" class="frame-review note">
        <span v-if="!check">{{id}} · 无法确定唯一的项目坐标系，请核对项目标定。</span>
        <template v-else>
          <span>{{id}} · SYS {{a.sys_id}}　请核对该机的动捕原点与航向是否符合项目标定。核对后请保存方案。</span>
          <button type="button" class="secondary small" :disabled="locked||stale" @click="a.frame_check=check">已核对坐标系 · {{id}}</button>
        </template>
      </div>
      <p class="hint note" v-if="locked">当前飞机配置只读。</p>
      <p class="hint note" v-else>选中对方会交换两机。通信配置跟随飞机编号，视觉参数随方案保留。换机后请核对实际安装和视觉设置。</p>
    </section>
    <div v-if="warning" class="alert" role="alert">{{warning}}</div>
    <div class="panel ground">
      <div class="bar">
        <h2><Icon name="monitor"/>地面电脑</h2>
        <button class="plain" :disabled="locked" @click="$emit('reset')"><Icon name="reset" :size="15"/>载入项目默认值</button>
      </div>
      <fieldset class="inputs ground-fields" :disabled="locked">
        <label>电脑 IPv4 地址<input v-model.trim="profile.ground.ground_ip" autocomplete="off" placeholder="192.168.0.1"></label>
        <label>源系统 ID<input type="number" min="1" max="255" v-model.number="profile.ground.source_system_id"></label>
        <label>源组件 ID<input type="number" min="1" max="255" v-model.number="profile.ground.source_component_id"></label>
        <label>心跳频率 / Hz<input type="number" step="any" v-model.number="profile.ground.heartbeat_rate_hz"></label>
      </fieldset>
    </div>
    <div class="config-pair">
      <section class="panel craft" v-for="role in roles" :key="profile[role]" :data-role="role">
        <div class="bar">
          <h2 :class="role==='leader'?'mother':'child'"><Icon :name="role==='leader'?'hexacopter':'drone'" :size="20"/>
            {{roleName[role]}}<span :title="profile[role]">{{profile[role]}}</span></h2>
          <button class="plain" :disabled="locked" @click="editor={original:profile[role]}">编辑飞机<Icon name="right" :size="14"/></button>
        </div>
        <AircraftFields :aircraft="profile.aircraft[profile[role]]" :aircraft-id="profile[role]" :locked="locked"/>
      </section>
    </div>
    <p class="hint">保存方案仅写入 web/.local/workbench.json，不连接设备。已填写的相对航点保持独立。</p>
    <AircraftDialog v-if="editor" :profile="profile" :original="editor.original" :locked="locked" :stale="stale" @close="editor=undefined"/>
    <dialog ref="confirm" aria-labelledby="remove-title">
      <div class="bar"><h2 id="remove-title">删除备用飞机</h2></div>
      <p class="dialog-body guide">将从草稿移除 {{removing}} 的全部配置。当前母机、子机和航点保持不变。</p>
      <div class="dialog-actions">
        <button class="secondary" @click="confirm?.close()">取消</button>
        <button class="secondary danger" :disabled="locked" @click="remove">确认删除</button>
      </div>
    </dialog>
  </section>
</template>

<style scoped>
.config-page{display:grid;gap:16px;grid-template-columns:minmax(0,1fr)}
.config-page .alert{margin-bottom:0;overflow-wrap:anywhere}
.fleet .bar{flex-wrap:wrap}
.pair{grid-template-columns:repeat(auto-fit,minmax(min(100%,280px),1fr));padding:0 19px 16px}
.pair label,.pair select{min-width:0;width:100%}
.fleet .bar .group{gap:8px;flex-wrap:wrap}
.count{font-size:12px;background:#edf3ff;color:#3b68ca;padding:2px 8px;border-radius:12px;font-weight:550}
.fleet-row{display:grid;align-items:center;gap:12px;grid-template-columns:minmax(126px,1.6fr) minmax(83px,.9fr) minmax(155px,1.45fr) minmax(52px,.65fr) minmax(65px,.75fr) minmax(42px,.55fr) minmax(104px,1fr) 74px;padding:11px 19px;border-top:1px solid #e9eff6;font-size:13px;color:#354b69}
.fleet-head{background:#f6f9fd;font-size:12px;padding-block:8px;color:#657993}
.fleet-head span:last-child{text-align:center}
.vehicle-name{display:flex;align-items:center;gap:10px;min-width:0}
.vehicle-name i{flex-shrink:0;display:grid;place-items:center;width:34px;height:34px;border-radius:9px;background:#edf3ff}
.vehicle-name i.mother{background:#e3f7f3}
.vehicle-name div{display:grid;min-width:0}
.vehicle-name b,.vehicle-name span,.craft h2 span{overflow:hidden;white-space:nowrap;text-overflow:ellipsis}
.vehicle-name b{font-size:14px;font-weight:610;color:var(--ink)}
.vehicle-name span{color:var(--soft);font-size:12px}
.vehicle select{color:#254467;min-height:33px;padding:4px 8px;border-radius:7px;border:1px solid #d3deed;background:white;max-width:95px}
.vehicle select:disabled{color:var(--soft);background:#f4f6fa}
.vehicle em{display:none;font-style:normal}
.vehicle .toggle{width:36px}
.endpoint{overflow-wrap:anywhere}
.assignment span,.management{display:flex;align-items:center;gap:5px;font-size:13px;font-weight:550}
.assignment button{min-height:30px;white-space:nowrap}
.delete:hover:not(:disabled){color:#b3393f;background:#fff0f0}
.note{border-top:1px solid #e9eff6;padding:12px 19px}
.frame-review{display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;background:#fff5e6;color:#9b570c;font-size:13px;overflow-wrap:anywhere}
.ground-fields{grid-template-columns:1.4fr repeat(3,1fr);padding:0 20px 20px}
.config-pair{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:16px}
.craft fieldset{padding:0 20px 18px}
.craft .bar{border-bottom:1px solid var(--line);margin-bottom:17px;white-space:nowrap}
.craft h2{min-width:0}
.craft h2 span{color:#5b708b;font-size:14px;font-weight:500}
.craft h2 svg{flex-shrink:0}
.guide{overflow-wrap:anywhere}
@media(max-width:940px){
  .config-pair{grid-template-columns:1fr}
  .fleet-head{display:none}
  .vehicle{grid-template-columns:minmax(0,1fr) 92px 44px 112px 74px;grid-template-areas:"name role toggle active manage" "endpoint sys port port port";gap:8px 12px}
  .vehicle-name{grid-area:name}
  .vehicle select{grid-area:role}
  .toggle{grid-area:toggle}
  .endpoint{grid-area:endpoint}
  .sys{grid-area:sys}
  .port{grid-area:port}
  .assignment{grid-area:active}
  .management{grid-area:manage;justify-self:end}
  .vehicle em{display:inline}
  .sys,.port,.endpoint{font-size:12px;color:var(--soft)}
}
@media(max-width:660px){
  .ground-fields{grid-template-columns:repeat(2,minmax(0,1fr))}
  .ground-fields,.craft fieldset{padding-inline:13px}
  .vehicle,.note{padding-inline:13px}
  .vehicle{grid-template-columns:minmax(0,1fr) auto auto;grid-template-areas:"name role toggle" "endpoint endpoint sys" "port active manage";gap:8px}
  .vehicle-name{gap:6px}
  .vehicle-name i{width:29px;height:29px}
  .vehicle select{width:80px;justify-self:end}
  .vehicle .toggle{justify-self:end}
  .vehicle .sys{text-align:right}
  .port em{display:block}
  .fleet .group button{padding-inline:9px}
}
</style>
