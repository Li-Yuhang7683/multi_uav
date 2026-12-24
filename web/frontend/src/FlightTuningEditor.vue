<script setup lang="ts">
import {computed} from 'vue'
import {minimumPrestreamNs,tuningGroups,type FlightTuning,type TuningItem,type TuningPage} from './flightTuning'

const props=defineProps<{page:TuningPage,values:FlightTuning,defaults:FlightTuning}>()
const sections=computed(()=>tuningGroups.filter(g=>g.page===props.page)
  .map(g=>({title:g.title,items:g.items as readonly TuningItem[]})))
const minSeconds=computed(()=>minimumPrestreamNs(props.values)/1e9)
function reset(items:readonly TuningItem[]){
  for(const {key} of items)props.values[key]=props.defaults[key]
}
</script>
<template>
  <div class="limits">
    <p v-if="page==='timing'" class="intro">所有飞机共用全程位置、航向门限，单位为毫秒。末点判稳使用的航向帧龄和采样间隔在最后一个航点中设置。连接地面遥测后锁定。</p>
    <p v-else-if="page==='final'" class="intro">两机共用这两个门限，分别检查。首次启用视觉和丢标恢复前，两机的位置与航向都须连续更新，稳定时间沿用本点设置。此处超限只重判，全程航向超时 {{values.yaw_age_ms}} ms 仍会中止任务。</p>
    <p v-else-if="page==='control'" class="intro">参数只用于实机末点闭环。目标读数、极性、安装角和最大位置补偿在「末点视觉与极性」设置。</p>
    <p v-else-if="page==='link'" class="intro">两机共用门限，按各自最后一次反馈独立判断。放宽时限会延长使用旧数据的时间。重置通过时仍记录事件。</p>
    <p v-else-if="page==='capture'" class="intro">两种母机模式共用，空中须单独授权。推力检查在开始卸力前完成，夹持后不自动恢复定点。</p>
    <p v-else class="intro">控制频率只改变子机指令的发送节奏，PX4 遥测请求频率保持不变。
      <template v-if="values.setpoint_hz>0&&Number.isFinite(minSeconds)">
        当前 {{values.setpoint_hz}} Hz，每周期约 {{(1000/values.setpoint_hz).toFixed(2)}} ms。
        预发送理论最短 {{+minSeconds.toFixed(6)}} s，超时需留出调度余量。
      </template>
    </p>
    <p class="warn" v-if="(page==='control'||page==='motion')&&values.setpoint_hz>0&&Math.round(1e9/values.setpoint_hz)>=values.integration_gap_ms*1e6">
      发送周期已经达到或超过视觉积分间隔上限 {{values.integration_gap_ms}} ms。即使两者相等，调度抖动也可能让闭环跳过积分。
    </p>
    <p class="warn" v-if="page==='motion'&&values.send_gap_ms>=500">
      放宽本机发送间隔不会改变 PX4 的 Offboard 失联保护。飞控可能在本机超时前退出 Offboard。
    </p>
    <p class="warn" v-if="page==='link'&&values.reset_yaw_deg>=180||page==='motion'&&values.entry_yaw_deg>=180">
      最短航向差不会超过 180°，当前航向门限不会因角度偏差而触发。
    </p>
    <p class="warn" v-if="page==='control'&&values.deadband_deg>=180">当前死区覆盖所有航向误差，视觉 Yaw 不会累加修正。</p>
    <p class="warn" v-if="page==='control'&&(values.gain_per_s>defaults.gain_per_s||values.max_yaw_rate_deg_s>defaults.max_yaw_rate_deg_s||values.xyz_max_rate_mm_s>defaults.xyz_max_rate_mm_s||values.xyz_gain_per_s>defaults.xyz_gain_per_s)">
      视觉增益或修正速率高于默认值。请在连接前核对修正方向、累计补偿和跟踪偏差门限。
    </p>
    <section v-for="(group,i) in sections" :key="group.title">
      <div class="group-title">
        <h3>{{group.title}}</h3>
        <button type="button" class="plain" :aria-label="'恢复'+group.title+'默认值'" @click="reset(group.items)">恢复本组默认值</button>
      </div>
      <div class="grid">
        <label v-for="f in group.items" :key="f.key" :class="{modified:values[f.key]!==defaults[f.key]}">
          <b>{{f.label}}</b>
          <span class="entry">
            <input type="number" :step="f.key==='prestream_count'?1:'any'" :min="f.min??0" :aria-label="f.label"
              :aria-describedby="'tip-'+f.key" v-model.number="values[f.key]">
            <span>{{f.unit}}</span>
          </span>
          <small>默认 {{defaults[f.key]}}<template v-if="f.min!=null"> · 最小 {{f.min}}</template><template v-else> · 正数</template></small>
          <span class="help" :id="'tip-'+f.key">{{f.help}}</span>
        </label>
      </div>
      <template v-if="page==='timing'&&i===0">
        <p class="warn" v-if="values.position_age_ms>defaults.position_age_ms||values.yaw_age_ms>defaults.yaw_age_ms">
          已放宽飞控反馈门限。数据中断时可能继续使用较早的位姿，独立的失联保护仍会生效。
        </p>
      </template>
      <template v-if="page==='timing'&&i===1">
        <p>原协议按本机等待和相对积压之和判断，无法测出固定传输延迟。三个检查分别生效，等于上限时通过。闭环中任一超限都将冻结最后有效补偿，继续跟随补偿后的相对末点。末点和视觉重新判稳后自动恢复闭环。</p>
        <p v-if="values.vision_age_ms<=values.vision_rx_ms">等待加积压的门限不高于本机等待，单独增大本机等待不会放宽合计门限。</p>
        <p class="warn" v-if="values.vision_rx_ms>defaults.vision_rx_ms||values.vision_age_ms>defaults.vision_age_ms||values.vision_gap_ms>defaults.vision_gap_ms">
          已放宽视觉时限，较旧的观测可能参与闭环。丢标、错标和断连保护仍生效。
        </p>
      </template>
    </section>
  </div>
</template>
<style scoped>
.group-title{display:flex;align-items:center;justify-content:space-between;gap:8px;margin-bottom:9px}
.group-title button{font-size:12px}
section+section{border-top:1px solid var(--line);padding-top:14px;margin-top:18px}
.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:15px 18px}
label{display:flex;flex-direction:column;gap:4px;min-width:0;font-size:13px;color:var(--ink)}
.entry{display:flex;align-items:center;border:1px solid #cdd8e9;border-radius:8px;background:#fff;overflow:hidden}
.entry input{width:100%;min-width:0;border:0;outline:0;padding:9px 10px;font-size:14px;font-variant-numeric:tabular-nums}
.entry span{padding:0 10px;color:var(--soft);font-size:12px}
.entry:focus-within{outline:2px solid #bfd4ff;border-color:#5086ff}
.modified .entry{border-color:#5888df}
small,.help,p{font-size:12px;color:var(--soft);line-height:1.55;overflow-wrap:anywhere}
small{font-variant-numeric:tabular-nums}
.modified small{color:#205bd5}
p{margin:10px 0 0}
.intro,.warn{border-radius:8px;padding:9px 11px;background:#f1f6ff;color:#304f84}
.intro{margin:0 0 12px}
.warn{color:#8a4b00;background:#fff4e5}
@media(max-width:510px){.grid{grid-template-columns:1fr}}
</style>
