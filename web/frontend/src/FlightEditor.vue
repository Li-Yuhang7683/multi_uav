<script setup lang="ts">
import {computed,ref} from 'vue'
import {copy,dimensions,type Pose} from './workbench'
import type {FlightDraft,Defaults} from './useFlight'
import Icon from './Icon.vue'
import FlightXYZEditor from './FlightXYZEditor.vue'
import FlightTuningEditor from './FlightTuningEditor.vue'
import type {TuningPage} from './flightTuning'
import {hoverFields,fields,flightProblem} from './flightFields'

const props=defineProps<{draft:FlightDraft,defaults:Defaults,pending:boolean,canSave:boolean,initial?:number}>()
defineEmits<{close:[],save:[]}>()
const index=ref(props.initial??0)
const pages:Partial<Record<number,TuningPage>>={[-4]:'timing',[-5]:'control',[-6]:'link',[-7]:'entry',[-8]:'motion'}
const page=computed(()=>pages[index.value])
const expanded=computed(()=>props.draft.tuning?.setpoint_hz!=null&&props.defaults.tuning?.setpoint_hz!=null)
const problem=computed(()=>flightProblem(props.draft))
const point=computed(()=>props.draft.points[index.value])
const final=computed(()=>index.value===props.draft.points.length-1)
const remembered=new WeakMap<object,Partial<Pose>>()
function toggle(k:keyof Pose){
  const p=point.value,v=p[k]
  if(v==='hold')p[k]=remembered.get(p)?.[k]??0
  else{remembered.set(p,{...remembered.get(p),[k]:v});p[k]='hold'}
}
function step(k:keyof Pose,direction:number){
  const v=point.value[k]
  if(typeof v==='number')point.value[k]=Number((v+direction*(k==='yaw'?1:.01)).toFixed(9))
}
</script>
<template>
  <article class="editor">
    <div class="bar"><h2><Icon name="sliders"/>实机参数<span class="tag">方案草稿</span></h2>
      <button class="icon" aria-label="返回航线" @click="$emit('close')"><Icon name="close"/></button>
    </div>
    <div class="body">
      <div class="rail" aria-label="实机参数分组">
        <button v-if="expanded" :aria-pressed="index===-6" @click="index=-6"><Icon name="monitor"/>飞控与重置</button>
        <button v-if="expanded" :aria-pressed="index===-7" @click="index=-7"><Icon name="sliders"/>启动与预发送</button>
        <button :aria-pressed="index===-1" @click="index=-1"><Icon name="drone"/>悬停与接管</button>
        <button v-if="expanded" :aria-pressed="index===-8" @click="index=-8"><Icon name="sliders"/>轨迹与发送</button>
        <button v-if="draft.tuning" :aria-pressed="index===-4" @click="index=-4"><Icon name="monitor"/>反馈与延迟</button>
        <button v-if="draft.xyz" :aria-pressed="index===-2" @click="index=-2"><Icon name="target"/>末点视觉与极性</button>
        <button v-if="draft.tuning" :aria-pressed="index===-5" @click="index=-5"><Icon name="sliders"/>视觉闭环参数</button>
        <button v-if="draft.unload" :aria-pressed="index===-3" @click="index=-3"><Icon name="sliders"/>抓取后卸力</button>
        <button v-for="(p,i) in draft.points" :key="i" :aria-pressed="index===i" @click="index=i">
          <b>P{{i+1}}</b><span>{{p.name}}</span></button>
      </div>
      <fieldset :disabled="pending" class="fields" :key="index">
        <FlightTuningEditor v-if="page&&draft.tuning&&defaults.tuning"
          :page="page" :values="draft.tuning" :defaults="defaults.tuning"/>
        <FlightXYZEditor v-else-if="index===-2&&draft.xyz" :xyz="draft.xyz" :point="draft.points[draft.points.length-1]" :tuning="draft.tuning"/>
        <template v-else-if="index===-3&&draft.unload">
          <h3>抓取后柔性卸力 · 地面与空中共用</h3>
          <p>空中母机任务须在起飞前单独授权。卸力位移保护在空中按子机相对母机的位置变化判断，在地面按子机世界位置变化判断。</p>
          <p>默认由飞手确认夹持。保存后可在连接前为本次任务选择板卡自动卸力，起飞前另行授权。仅通过离线验证。</p>
          <label><input type="checkbox" v-model="draft.unload.enabled"> 启用抓取后卸力</label>
          <div class="inputs divider">
            <label>卸力时间 / s
              <input aria-label="卸力时间" type="number" min="0.1" step="any" v-model.number="draft.unload.duration_s">
            </label>
            <label>最终剩余推力 / %
              <input aria-label="最终剩余推力" type="number" step="any" v-model.number="draft.unload.remaining_pct">
            </label>
            <label v-if="draft.unload.auto_hold_ms!==undefined">板卡连续确认时长 / ms
              <input aria-label="板卡连续确认时长" type="number" step="any" v-model.number="draft.unload.auto_hold_ms">
            </label>
          </div>
          <p>自动模式要求末点判稳后先收到 child_power_off=false，再连续收到 true 达到设定时长。按本机新事件计时，丢标时仍有效。信号缺失、超时或断连后须重新收到 false。</p>
          <p>卸力时间控制从当前指令降至剩余比例的时长。最短 0.1 秒，启用时还须覆盖至少两个控制周期。</p>
          <p>以确认生效时子机回报的推力指令为 100%。例如 0.40 保留 20% 后为 0.08。比例不代表实际升力或夹爪受力。连接后参数锁定。</p>
          <p>确认后退出位置与视觉跟踪，使用零目标角速度和渐降推力，末端保持指令，不自动返回定点。飞手独立控制 Kill，网页不会停桨或上锁。</p>
          <FlightTuningEditor v-if="expanded&&draft.tuning&&defaults.tuning" page="capture"
            :values="draft.tuning" :defaults="defaults.tuning"/>
        </template>
        <template v-else-if="index===-1">
          <h3>起飞悬停与 Offboard 切换</h3>
          <p>地面母机模式下，子机可使用 Position 或 Takeoff。空中母机模式下，两机均使用 Position，按以下门限分别判稳。子机可选手动或自动切换，复检不重置窗口。自动请求只发一次，确认时间不超过 {{draft.tuning?.auto_confirm_s??3}} 秒。</p>
          <p>Takeoff 高度以起飞前子机地面位置为零点，仅用于判稳。请与 PX4 起飞高度核对，网页不会写入飞控。</p>
          <p>两机共用航向门限，地面母机也检查。开放切换窗口和自动请求前，两项航向门限必须同时满足。全程航向门限{{draft.tuning?.yaw_age_ms!=null?'（'+draft.tuning.yaw_age_ms+' ms）':''}}始终有效。</p>
          <div class="inputs">
            <label v-for="[k,name,unit,help] in hoverFields" :key="k">{{name}} / {{unit}}
              <input type="number" step="any" :aria-label="name" :aria-describedby="'tip-'+k" v-model.number="draft.hover[k]">
              <small :id="'tip-'+k">默认 {{defaults.hover[k]}} {{unit}} · {{help}}</small>
            </label>
          </div>
          <button class="plain" @click="draft.hover=copy(defaults.hover)">恢复悬停与接管默认值</button>
        </template>
        <template v-else>
          <h3>P{{index+1}} · {{point.name}}</h3>
          <p>相对母机，X 向前、Y 向左、Z 向上，单位 m。Yaw 向左为正，保存时按 360° 循环换算为等效方向，例如 270° 对应 −90°。每次增减 1 cm 或 1°。保持轴到入点时锁定。</p>
          <p v-if="point.z!=='hold'">目标高度 = 母机实时高度 + 指定 Z。子机高了就下降，低了就上升。</p>
          <div class="axes" v-for="[k,title] in dimensions" :key="k">
            <b>{{title}}</b>
            <button class="tinted" @click="toggle(k)" :aria-label="title+'切换保持或指定'">{{point[k]==='hold'?'保持':'指定'}}</button>
            <template v-if="point[k]!=='hold'">
              <button class="secondary small" :aria-label="title+'减少'" @click="step(k,-1)">−</button>
              <input type="number" step="any" v-model.number="point[k]" :aria-label="title+'目标值'">
              <button class="secondary small" :aria-label="title+'增加'" @click="step(k,1)">＋</button>
            </template>
            <small v-else>入点值</small>
          </div>

          <h3 class="divider">{{final?'末点视觉启动前判稳':'到达判稳'}}</h3>
          <p>{{final?'末点须连续稳定并收到新的有效 Tag 帧。':'稳定时间为 0 时仅判到达容差。设为正数后同时检查样本时序和运动门限。'}}</p>
          <div class="inputs">
            <label v-for="([k,name,unit,help],i) in fields" :key="k">{{name}} / {{unit}}
              <input type="number" step="any" :aria-label="name" :aria-describedby="'tip-'+k" v-model.number="point.arrival[k]" :disabled="i>=4&&!final&&point.arrival.dwell_s===0">
              <small :id="'tip-'+k">默认 {{(final?defaults.final:defaults.intermediate)[k]}} {{unit}} · {{help}}</small>
            </label>
          </div>
          <button class="plain" @click="point.arrival=copy(final?defaults.final:defaults.intermediate)">恢复该点默认门限</button>
          <FlightTuningEditor v-if="final&&expanded&&draft.tuning&&defaults.tuning" page="final"
            class="divider" :values="draft.tuning" :defaults="defaults.tuning"/>
        </template>
      </fieldset>
    </div>
    <p class="alert" v-if="problem" role="alert">{{problem}}</p>
    <div class="dialog-actions">
      <button class="secondary" @click="$emit('close')">返回草稿</button>
      <button class="primary" :disabled="pending||!canSave||!!problem" @click="$emit('save')">保存整条实机方案</button>
    </div>
  </article>
</template>
<style scoped>
.editor{display:flex;flex-direction:column;max-height:90dvh}
.body{display:grid;grid-template-columns:172px minmax(0,1fr);min-height:0}
.rail{background:#f7f9fc;border-right:1px solid var(--line);padding:14px 10px;display:flex;gap:4px;flex-direction:column;overflow:auto}
.rail button{flex:none;justify-content:flex-start;height:39px;color:#536480;gap:10px;white-space:nowrap}
.rail span{overflow:hidden;text-overflow:ellipsis}
.rail button:hover{background:#eef2fb}
.rail button[aria-pressed=true]{background:#e5edff;color:#205bd5;font-weight:650}
.fields{padding:20px 24px;overflow:auto;min-height:0;max-height:66dvh}
.fields p{font-size:13px;color:var(--soft);margin:6px 0 12px}
.inputs small{display:block;margin-top:4px;color:var(--soft);font-size:12px;font-weight:400;line-height:1.5}
.fields .plain{margin-top:12px}
.divider{border-top:1px solid var(--line);padding-top:16px;margin-top:18px}
.alert{margin:0;border-radius:0}
.axes{display:grid;grid-template-columns:45px 62px 38px minmax(60px,1fr) 38px;align-items:center;gap:6px;margin-top:6px}
.axes small{grid-column:3/-1;color:var(--soft)}
.axes input{min-width:0;text-align:center;border:1px solid #d5deeb;border-radius:7px;padding:6px}
@media(max-width:660px){
  .body{display:flex;flex-direction:column}
  .rail{flex-direction:row;flex:none;padding:8px}
  .rail button{max-width:155px;height:34px}
  .fields{padding:12px;max-height:55dvh}
  .inputs{gap:10px}
  .dialog-actions{padding:10px}
}
</style>
