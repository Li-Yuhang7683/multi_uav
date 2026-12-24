<script setup lang="ts">
import {computed} from 'vue'
import {dimensions,wrap,type Pose} from './workbench'
import type {Session} from './useFlight'
const props=defineProps<{run:Session,enabled:boolean}>()
defineEmits<{trim:[axis:keyof Pose|`tag_${keyof Pose}`,delta:number]}>()
const boardAxes=['tag_x','tag_y','tag_z','tag_yaw'] as const
const positionActive=computed(()=>['VISUAL_POSITION','VISUAL_COMBINED'].includes(props.run.phase))
function values(i:number){
  const goal=props.run.visual_targets?.[i]
  const measured=i===3?props.run.raw_error_deg:props.run.tag_xyz_mm?.[i]
  if(goal==null||measured==null)return '—'
  return [goal,measured,i===3?wrap(measured-goal):measured-goal].map(n=>n.toFixed(1)).join(' / ')
}
const step=defineModel<number>('step',{required:true})
</script>
<template>
  <section class="panel trim">
    <div class="group">
      <h2>P{{run.active+1}} · {{run.points[run.active].name}} · {{positionActive?'视觉微调':'本段微调'}}</h2>
      <select v-model.number="step" aria-label="微调步长">
        <option v-for="v in [1,5,10]" :value="v" :key="v">{{v}} mm / {{v/10}}°</option>
      </select>
    </div>
    <template v-if="!positionActive">
    <small>点击一次执行一步。仅当前点生效，不写回保存方案。保持轴从入点锁定值增减，双轴保持时水平增量沿入点母机朝向。</small>
    <div class="axis" v-for="([k,title],i) in dimensions" :key="k">
      <b>{{title}}</b>
      <span>{{((run.offsets?.[i]??0)*(i===3?1:1000)).toFixed(i===3?1:0)}} {{i===3?'°':'mm'}}</span>
      <template v-if="k!=='yaw'||run.phase!=='VISUAL_YAW'">
        <button v-for="d in [-1,1]" :key="d" class="secondary" :disabled="!enabled"
          @keydown="$event.repeat && $event.preventDefault()"
          @click="$emit('trim',k,d*(k==='yaw'?step/10:step/1000))">
          {{(d===1?['前','左','上','逆时针']:['后','右','下','顺时针'])[i]}} {{i===3?step/10+'°':step+' mm'}}
        </button>
      </template>
      <small v-else>视觉闭环控制中</small>
    </div>
    </template>
    <template v-if="run.visual_axes&&['VISUAL_YAW','VISUAL_COMBINED','VISUAL_POSITION'].includes(run.phase)">
      <h3>视觉目标读数微调</h3>
      <small>目标 / 实测 / 原始偏差（mm、°）。加减只改变本次期望读数，实际运动方向取决于极性与安装角。</small>
      <template v-for="(axis,i) in boardAxes" :key="axis">
        <div v-if="run.visual_axes[i]" class="axis visual">
          <b>{{['X','Y','Z','Yaw'][i]}}</b>
          <span>{{values(i)}}</span>
          <button v-for="d in [-1,1]" :key="d" class="secondary" :disabled="!enabled"
            :aria-label="'视觉 '+axis.slice(4).toUpperCase()+(d===1?' 增加':' 减少')"
            @keydown="$event.repeat && $event.preventDefault()"
            @click="$emit('trim',axis,d*(i===3?step/10:step))">
            {{d===1?'+':'−'}} {{i===3?step/10+'°':step+' mm'}}
          </button>
        </div>
      </template>
    </template>
    <p aria-live="polite">{{run.trim.pending?'等待控制循环确认…':run.trim.result||'仅本次任务生效，不写回方案'}}</p>
  </section>
</template>
<style scoped>
.trim{padding:18px;display:grid;gap:10px}
.axis{display:grid;grid-template-columns:48px minmax(52px,1fr) repeat(2,minmax(70px,1.4fr));gap:5px;align-items:center}
.axis button{padding:4px;font-size:13px;white-space:normal}
.visual{grid-template-columns:36px minmax(80px,2fr) repeat(2,minmax(64px,1fr));font-size:13px;font-variant-numeric:tabular-nums}
.axis small{grid-column:3/-1}
small{color:var(--soft)}
.group{flex-wrap:wrap;justify-content:space-between}
select{border:1px solid #cfd9e6;background:white;border-radius:6px;padding:6px}
p{color:#166b66}
</style>
